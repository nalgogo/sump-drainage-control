"""Windows 콘솔에서 Mega 한 포트로 시나리오 명령과 수위 기록을 함께 처리한다."""
import argparse
import getpass
import os
import re
import sys
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

from dashboard_check import DashboardCloud
from blynk_pump import PumpPoller, RemotePump
from sump_telemetry import Cloud, UploadWorker, choose_port, parse_sample


R3_FIELDS = (
    'time_s,pwm_A,pwm_B,adc_raw,adc_burst,adc_filtered,level_est_cm,sensor_quality,'
    'adc_rate_per_s,sensor_rate_cm_s,sensor_net_ml_s,phase,adc_median,filter_mode,'
    'trial_id,method,scenario,trend10_cm_s,predicted_cm,prediction_status,pred_horizon_s,'
    'pred_mode,drain_policy,drain_stage'
).split(',')
HELP = ('명령을 입력하고 Enter를 누르세요. run M S = 제어 방식 M·시나리오 S 시작 (각 1~3), '
        'a = 배수 A, b = 급수 B. 예: b 30 255 (30초, PWM 255). '
        '운전 시간은 1~30초(생략하면 5초), PWM은 1~255(생략하면 255)입니다. '
        'r = 수위 출력 재개, j = 실험 요약, quit = 종료. x 키는 즉시 두 펌프를 정지합니다.')
EVENTS = ('# TRIAL_PREPARE:', '# SCENARIO_START:', '# TRIAL_END:', '# STOP:', '# ERROR:',
          '# START_REJECTED:', '# BUSY:', '# SUMMARY:', '# DATA_RESUMED:', '# MONITOR:',
          '# MANUAL_ON:', '# DRAIN_ON:', '# DRAIN_OFF:', '# PRED_CONFIG:', '# OUTPUT_CONFIG:', '# BOTH_PUMPS_OFF')


def is_manual_command(cmd):
    args = re.fullmatch(r'[ab](?: ?([0-9]{1,2})(?: ([0-9]{1,3}))?)?', cmd)
    if args is None:
        return False
    seconds = int(args[1] or 5)
    pwm = int(args[2] or 255)
    return 1 <= seconds <= 30 and 1 <= pwm <= 255


class DemoSession:
    def __init__(self, port, folder, files, uploader=None):
        self.port = port
        self.folder = folder
        self.files = files
        self.uploader = uploader
        self.events = files.enter_context((folder / 'events.log').open('x', encoding='utf-8', buffering=1))
        self.csv_files = {}
        self.headers = {}
        self.partial = b''
        self.last_report = 0.0
        self.last_sample = None
        self.phase = None
        self.r3 = False
        self.owns_trial = False
        self.stop_seen = False
        self.ending = False
        self.remote = None

    def note(self, text):
        self.events.write(datetime.now().isoformat(timespec='milliseconds') + ' ' + text + '\n')

    def send(self, cmd):
        wire = ('x' if cmd == 'x' else cmd + '\n').encode('ascii')
        if self.port.write(wire) != len(wire):
            raise OSError('보드에 명령을 끝까지 보내지 못했습니다.')
        self.note('PC > ' + cmd)

    def command(self, cmd):
        cmd = ' '.join(cmd.lower().strip().split())
        if not cmd:
            return
        if cmd == 'quit':
            self.ending = True
        elif cmd == 'x':
            if self.remote:
                self.remote.cancel_local()
            self.stop_seen = False
            self.send('x')
            print('[PC] 두 펌프 정지 요청을 보냈습니다. 보드 응답을 기다립니다.')
        elif cmd in ('r', 'j', 'h', 'o', 'p'):
            self.send(cmd)
        elif re.fullmatch(r'h (?:0|20|40)|o [01]', cmd):
            if self.owns_trial or self.phase != 'MONITOR':
                print('예측 시간·출력 설정은 시나리오를 마치고 MONITOR에서 바꿀 수 있습니다.')
            else:
                self.send(cmd)
        elif is_manual_command(cmd) or re.fullmatch(r'run [1-3] [1-3]', cmd):
            if self.owns_trial:
                print('직전 실행의 종료 응답을 기다리고 있습니다. 정지하려면 x 키를 누르세요.')
            elif not self.r3 or self.last_sample is None or time.monotonic() - self.last_sample > 3:
                print('최근 R3 수위 행이 필요합니다. 출력이 멈췄으면 r과 Enter를 누른 뒤 다시 입력하세요.')
            elif self.phase != 'MONITOR':
                print('현재 장치 상태는 ' + str(self.phase) + '입니다. MONITOR에서 시작할 수 있습니다.')
            else:
                if self.remote:
                    self.remote.cancel_local()
                self.owns_trial = True  # 쓰기 중 예외가 나도 정지를 시도한다.
                self.stop_seen = False
                self.send(cmd)
                print('[PC] ' + cmd + ' 전송. 보드 응답을 기다립니다.')
        else:
            print(HELP)

    def receive(self, line, upload=True):
        if line.startswith('time_s,pwm_A,pwm_B,'):
            self.headers[len(line.split(','))] = line
            return
        at = time.time()
        sample = parse_sample(line, at)
        if sample is None:
            if line:
                self.note(line)
            if line.startswith(EVENTS):
                print(line)
            if line.startswith(('# TRIAL_END:', '# STOP:')):
                self.stop_seen = True
                self.owns_trial = False
            elif line.startswith('# BOTH_PUMPS_OFF; CSV_PAUSED') and not self.ending:
                # R3 pauses its stream after a trial. Resume readings to show the idle level on the dashboard.
                self.send('r')
            elif line.startswith(('# START_REJECTED:', '# BUSY: wait, or x to stop', '# ERROR: PWM',
                                  '# PUMP_CONTROL_METHODS123_R3_STAGED')):
                self.owns_trial = False
            return
        fields = line.split(',')
        count = len(fields)
        if count not in self.csv_files:
            log = self.files.enter_context((self.folder / f'measurements_{count}.csv').open(
                'x', encoding='utf-8-sig', buffering=1))
            fallback = R3_FIELDS[:count]
            if count == 20:
                fallback[18] = 'predicted40_cm'
            log.write(self.headers.get(count, ','.join(fallback)) + '\n')
            self.csv_files[count] = log
        self.csv_files[count].write(line + '\n')
        self.r3 = count == 24
        self.phase = fields[11]
        self.last_sample = time.monotonic()
        if self.uploader and upload:
            self.uploader.offer(sample)
        if self.last_sample - self.last_report >= 2:
            self.last_report = self.last_sample
            h = sample['level']
            value = '측정 대기' if h is None else f'{h:.2f} cm'
            a, b = sample['pwm']
            print(f'[USB] {value} | {self.phase} | 배수 PWM {a} | 급수 PWM {b}')

    def read(self, upload=True):
        chunk = self.port.read(max(1, min(self.port.in_waiting, 8192)))
        if not chunk:
            return
        lines = (self.partial + chunk).split(b'\n')
        self.partial = lines.pop()
        for raw in lines:
            self.receive(raw.rstrip(b'\r').decode('ascii', errors='replace'), upload)
        if len(self.partial) > 8192:
            self.note('수신 오류: 줄바꿈 없는 데이터 8192바이트 초과')
            self.partial = b''

    def finish(self):
        self.ending = True
        if self.owns_trial:
            self.stop_seen = False
            try:
                self.send('x')
                deadline = time.monotonic() + 2
                while not self.stop_seen and time.monotonic() < deadline:
                    self.read(upload=False)
            except (OSError, ValueError):
                pass
            print('[종료] 보드 정지 확인.' if self.stop_seen else
                  '[종료] 보드 정지 응답을 받지 못했습니다. 장치에서 펌프 정지를 확인하세요.')


def keyboard_commands(buffer):
    import msvcrt
    commands = []
    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        if ch in ('\x00', '\xe0'):
            msvcrt.getwch()
        elif ch == '\x03':
            raise KeyboardInterrupt
        elif ch.lower() == 'x':
            print('x')
            return '', ['x']  # 대기 중인 시작 명령보다 정지가 우선이다.
        elif ch in ('\r', '\n'):
            print()
            commands.append(buffer)
            buffer = ''
        elif ch == '\b':
            if buffer:
                print('\b \b', end='', flush=True)
                buffer = buffer[:-1]
        elif ch.isascii() and ch.isprintable() and len(buffer) < 40:
            buffer += ch
            print(ch, end='', flush=True)
    return buffer, commands


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='Mega의 시리얼 포트. 생략하면 연결된 포트 중에서 고릅니다.')
    parser.add_argument('--usb-only', action='store_true', help='Blynk 연결 없이 USB와 CSV만 사용합니다.')
    args = parser.parse_args()
    if os.name != 'nt':
        parser.exit(2, '시연 콘솔은 Windows CMD에서 실행하세요. 수신 전용은 sump_telemetry.py를 사용하세요.\n')
    import serial
    from serial.tools import list_ports
    print('집수정 시나리오 시연 및 수위 기록')
    print('펌프를 멈추고 시리얼 모니터·플로터·이전 수집기를 닫으세요. USB 연결 시 보드가 재시작될 수 있습니다.')
    port_name = args.port or choose_port(sorted(list_ports.comports()))
    token = ''
    if not args.usb_only:
        token = os.getenv('BLYNK_AUTH', '').strip() or getpass.getpass(
            'Blynk Device Auth Token (USB 수집만 하려면 Enter): ').strip()
    state_url = os.getenv('DASHBOARD_STATE_URL', '').strip()
    if token and state_url:
        cloud = DashboardCloud(token, state_url)
    else:
        cloud = Cloud(token) if token else None
    worker = UploadWorker(cloud) if cloud else None
    if not cloud:
        print('[USB 전용] 이 창과 CSV에만 기록합니다. 웹에도 표시하려면 다시 실행하고 Blynk 토큰을 입력하세요.')
    folder = Path(__file__).resolve().parent / 'logs' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    with ExitStack() as files:
        port = serial.Serial(port=None, baudrate=115200, timeout=.05, write_timeout=.5)
        port.dtr = False
        port.rts = False
        port.port = port_name
        port.open()
        files.callback(port.close)
        session = DemoSession(port, folder, files, worker)
        pump_input = None
        if worker:
            if isinstance(cloud, DashboardCloud):
                cloud.start_check()
                files.callback(cloud.stop_check)
            worker.start()
            files.callback(worker.stop_event.set)
            pump_input = PumpPoller(cloud)
            session.remote = RemotePump(session)
            pump_input.start()
            files.callback(pump_input.stop_event.set)
            if isinstance(cloud, DashboardCloud):
                print('[웹] Blynk로 전송한 뒤 라즈베리파이 대시보드의 실제 수신값을 대조합니다.')
            print('[Blynk 펌프] V2=배수 A, V3=급수 B (PWM 0~255). 0은 정지, 연속 운전은 최대 30초입니다.')
        print('기록 폴더:', folder)
        print(HELP)
        print('R3 시작 수위는 2.3 cm입니다. 방식과 시나리오는 실험자가 직접 선택하세요.')
        buf = ''
        last_poll = time.monotonic()
        recovering = False
        try:
            while not session.ending:
                now = time.monotonic()
                if now - last_poll > 2 or port.in_waiting > 8192:
                    recovering = True
                last_poll = now
                buf, commands = keyboard_commands(buf)
                for command in commands:
                    session.command(command)
                    if session.ending:
                        break
                if session.ending:
                    break
                session.read(upload=not recovering)
                if session.remote:
                    if recovering:
                        session.remote.halt(time.monotonic())
                    else:
                        session.remote.tick(time.monotonic(), pump_input.take())
                if recovering and port.in_waiting == 0:
                    recovering = False
        except KeyboardInterrupt:
            print('\n시연 창을 닫습니다.')
        finally:
            session.finish()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n종료했습니다.')
    except (EOFError, OSError, ValueError) as error:
        sys.exit('시연 콘솔 오류: ' + str(error))
