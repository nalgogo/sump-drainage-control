"""집수정 Mega의 USB 측정값을 읽어 Blynk와 라즈베리파이에 표시한다."""
import getpass
import json
import math
import os
import re
import sys
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urljoin, urlsplit
from urllib.request import build_opener, HTTPRedirectHandler, Request


def finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def parse_sample(line, received_at):
    fields = line.strip().split(',')
    if len(fields) not in (12, 17, 20, 22, 24) or finite(received_at) is None:
        return None
    pwms = [finite(v) for v in fields[1:3]]
    if finite(fields[0]) is None or any(v is None or not v.is_integer() or not 0 <= v <= 255 for v in pwms):
        return None
    # R2/R3의 가변 예측 수위를 구형 화면의 '40초 예측'으로 표시하지 않는다.
    compatible = fields[:17] if len(fields) > 20 else fields
    frame = json.dumps([1, round(received_at, 3), ','.join(compatible)], separators=(',', ':'))
    if len(frame.encode('utf-8')) > 900:
        return None
    values = {'v4': frame}
    level = finite(fields[6])
    if level is not None:
        values['v0'] = str(round(level, 3))
    flow = finite(fields[10])
    if flow is not None and fields[7] not in ('LOW_SENS', 'EDGE_EST', 'WARMUP'):
        values['v1'] = str(round(flow, 3))
    return {'values': values, 'level': level, 'quality': fields[7], 'pwm': tuple(map(int, pwms))}


def trusted_url(url, path):
    parts = urlsplit(url)
    return (parts.scheme == 'https' and parts.port in (None, 443) and not parts.username
            and not parts.password and re.fullmatch(r'(?:[a-z0-9-]+\.)*blynk\.cloud', parts.hostname or '')
            and parts.path.rstrip('/') == path and not parts.fragment)


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class Cloud:
    def __init__(self, token):
        self.token = token
        base = os.getenv('BLYNK_URL', 'https://blynk.cloud/external/api').strip().rstrip('/')
        if not trusted_url(base, '/external/api') or urlsplit(base).query:
            raise ValueError('BLYNK_URL에는 Blynk의 HTTPS external/api 주소를 입력하세요.')
        self.endpoint = base + '/batch/update'
        self.opener = build_opener(NoRedirect())

    def send(self, values):
        params = urlencode({'token': self.token, **values})
        target = self.endpoint
        for _ in range(4):
            try:
                with self.opener.open(Request(target + '?' + params), timeout=4) as response:
                    if response.status != 200:
                        raise ValueError('Blynk HTTP ' + str(response.status))
                    self.endpoint = target
                    return
            except HTTPError as error:
                with error:
                    if error.code not in (301, 302, 303, 307, 308):
                        raise ValueError('Blynk HTTP ' + str(error.code)) from None
                    location = error.headers.get('Location', '')
                if not location:
                    break
                candidate = urljoin(target, location)
                if not trusted_url(candidate, '/external/api/batch/update'):
                    break
                # 리디렉션 응답의 쿼리를 쓰지 않고 원래 측정값으로 다시 요청한다.
                target = candidate.split('?', 1)[0]
        raise ValueError('Blynk 지역 서버 주소를 확인하세요.')


class UploadWorker(threading.Thread):
    def __init__(self, cloud):
        super().__init__(daemon=True)
        self.cloud = cloud
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.latest = None

    def offer(self, sample):
        with self.lock:
            self.latest = (time.monotonic(), sample)

    def run(self):
        while not self.stop_event.wait(2):
            with self.lock:
                pending, self.latest = self.latest, None
            if pending is None or time.monotonic() - pending[0] > 2:
                continue
            try:
                self.cloud.send(pending[1]['values'])
                print('[Blynk] 측정값 전송 성공 (V4)', flush=True)
            except ValueError as error:
                # 우리 쪽에서 만든 진단만 출력. URL이나 토큰을 포함하는 라이브러리 예외는 숨긴다.
                msg = str(error)
                if not (re.fullmatch(r'Blynk HTTP \d{3}', msg) or msg == 'Blynk 지역 서버 주소를 확인하세요.'):
                    msg = 'Blynk 주소 또는 응답을 확인하세요.'
                if msg in ('Blynk HTTP 400', 'Blynk HTTP 401', 'Blynk HTTP 403'):
                    msg += ' — 이 장치의 Device Auth Token과 V4 String 설정을 확인하세요.'
                print('[Blynk] ' + msg + ' (USB 수집 중)', flush=True)
            except (OSError, URLError):
                print('[Blynk] 연결 실패. 인터넷 연결을 확인하세요. (USB 수집 중)', flush=True)
            except Exception:
                print('[Blynk] 응답을 읽지 못했습니다. (USB 수집 중)', flush=True)


def choose_port(ports):
    if not ports:
        raise ValueError('사용 가능한 COM 포트가 없습니다. Mega의 USB 연결을 확인하세요.')
    for port in ports:
        print(' ', port.device, ' ', port.description)
    default = None
    if len(ports) == 1 and 'mega' in ports[0].description.lower():
        default = ports[0].device
    hint = ' [Enter = ' + default + ']' if default else ' (목록에서 선택)'
    by_name = {port.device.upper(): port.device for port in ports}
    while True:
        selected = input('Mega의 COM 포트' + hint + ': ').strip().upper() or default
        if selected and selected.upper() in by_name:
            return by_name[selected.upper()]
        print('Arduino IDE의 도구 → 포트에 표시되는 COM 번호를 입력하세요.')


def read_samples(port, worker):
    print('[USB] 수신 대기 중 (115200 baud). 종료하려면 Ctrl+C를 누르세요.')
    last_report = last_data = last_poll = time.monotonic()
    partial = b''
    synced = True
    while True:
        now = time.monotonic()
        if now - last_poll > 2 or port.in_waiting > 8192:
            # 터미널이 멈췄던 동안 쌓인 데이터를 현재 측정값으로 전송하지 않는다.
            port.reset_input_buffer()
            partial = b''
            synced = False
        last_poll = now
        chunk = port.read(max(1, port.in_waiting))
        lines = (partial + chunk).split(b'\n')
        partial = lines.pop()
        if len(partial) > 4096:
            partial, synced = b'', False
        if not synced and lines:
            lines.pop(0)
            synced = True
        for raw in reversed(lines):
            try:
                sample = parse_sample(raw.decode('ascii'), time.time())
            except UnicodeDecodeError:
                continue
            if sample is None:
                continue
            last_data = now
            if worker:
                worker.offer(sample)
            if now - last_report >= 2:
                value = '측정 대기' if sample['level'] is None else f"{sample['level']:.2f} cm"
                a, b = sample['pwm']
                print(f"[USB] 수위 {value} ({sample['quality']}) | 배수 PWM {a} | 급수 PWM {b}", flush=True)
                last_report = now
            break
        if now - last_data >= 5 and now - last_report >= 5:
            print('[USB] 아직 수위 데이터가 없습니다. 포트 번호와 보드의 CSV 출력을 확인하세요.', flush=True)
            last_report = now


def main():
    import serial
    from serial.tools import list_ports
    print('집수정 수위 수집기')
    print('펌프를 멈춘 뒤 Arduino IDE의 시리얼 모니터와 플로터를 닫아 주세요.')
    print('USB 포트를 열 때 보드가 재시작될 수 있습니다.')
    port_name = choose_port(sorted(list_ports.comports()))
    token = os.getenv('BLYNK_AUTH', '').strip()
    if not token:
        token = getpass.getpass('Blynk Device Auth Token (입력값은 숨겨집니다. USB만 확인하려면 Enter): ').strip()
    worker = UploadWorker(Cloud(token)) if token else None
    if worker is None:
        print('[USB 전용] 수위와 PWM이 이 창에 표시됩니다.')
    port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
    port.dtr = False
    port.rts = False
    port.port = port_name
    try:
        port.open()
        port.reset_input_buffer()
        if worker:
            worker.start()
        read_samples(port, worker)
    finally:
        if worker:
            worker.stop_event.set()
        if port.is_open:
            port.close()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n수집을 종료했습니다.')
    except ImportError:
        sys.exit('pyserial을 설치한 뒤 다시 실행하세요: py -m pip install pyserial')
    except (OSError, ValueError, EOFError) as error:
        sys.exit('수집기를 시작하거나 유지할 수 없습니다. ' + str(error))
