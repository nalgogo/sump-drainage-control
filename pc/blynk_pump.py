"""Blynk V2/V3의 수동 펌프 입력을 R3 시리얼 명령으로 전달한다."""
import json
import queue
import re
import threading
import time
from urllib.parse import urlencode
from urllib.request import Request, build_opener

from sump_telemetry import NoRedirect, trusted_url


RUN_SECONDS = 30
CLOUD_MAX_AGE = 4
USB_MAX_AGE = 2


def pump_values(data):
    if not isinstance(data, dict):
        raise ValueError('V2/V3 응답 형식 오류')
    pins = {key.lower(): value for key, value in data.items()}
    values = []
    for key in ('v2', 'v3'):
        value = pins.get(key)
        if isinstance(value, list) and len(value) == 1:
            value = value[0]
        if not re.fullmatch(r'[0-9]{1,3}', str(value)) or int(value) > 255:
            raise ValueError('V2/V3은 0~255 사이의 정수여야 합니다.')
        values.append(int(value))
    return tuple(values)


class PumpPoller(threading.Thread):
    """통신 지연이 USB 수집이나 키보드 정지를 막지 않도록 별도로 조회한다."""
    def __init__(self, cloud):
        super().__init__(daemon=True)
        self.cloud = cloud
        self.opener = build_opener(NoRedirect())
        self.results = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()

    def fetch(self):
        # 전송에 성공한 HTTPS 지역 호스트를 재사용한다. 토큰을 다른 호스트로 넘기지 않는다.
        endpoint = self.cloud.endpoint.rsplit('/batch/update', 1)[0] + '/get'
        if not trusted_url(endpoint, '/external/api/get'):
            raise ValueError('Blynk 조회 주소 오류')
        url = endpoint + '?' + urlencode({'token': self.cloud.token}) + '&v2&v3'
        request = Request(url, headers={'Accept': 'application/json', 'Cache-Control': 'no-cache'})
        with self.opener.open(request, timeout=2) as response:
            if response.status != 200:
                raise ValueError('Blynk 조회 응답 오류')
            return pump_values(json.loads(response.read(8192)))

    def run(self):
        previous_ok = None
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                pair = self.fetch()
            except Exception:
                # HTTP 예외의 URL에는 토큰이 있을 수 있다.
                pair = None
            if previous_ok != (pair is not None):
                message = ('V2 배수·V3 급수 입력 연결. 두 값을 0으로 맞춘 뒤 하나를 올리세요.'
                           if pair is not None else 'V2/V3 조회 대기. 장치와 정수 입력 핀 설정을 확인하세요.')
                print('[Blynk 펌프] ' + message, flush=True)
                previous_ok = pair is not None
            try:
                self.results.put_nowait((started, pair))
            except queue.Full:
                # 수집 루프가 밀린 동안 중간 정지·오류를 놓쳤을 수 있다. 새 입력을 다시 받는다.
                try:
                    self.results.get_nowait()
                except queue.Empty:
                    pass
                self.results.put_nowait((started, None))
            self.stop_event.wait(1)

    def take(self):
        try:
            return self.results.get_nowait()
        except queue.Empty:
            return None


class RemotePump:
    def __init__(self, session):
        self.session = session
        self.blocked_until = float('-inf')
        self.last_poll = None
        self.pair = None
        self.armed = False
        self.channel = None
        self.pwm = 0
        self.deadline = 0
        self.adjust_at = None

    def cancel_local(self, now=None):
        """로컬 명령 전에 수집된 클라우드 값을 폐기한다."""
        self.blocked_until = time.monotonic() if now is None else now
        self.armed = False
        self.channel = None
        self.adjust_at = None
        self.pair = None

    def halt(self, now):
        if self.channel is not None and self.session.owns_trial and self.adjust_at is None:
            self.session.stop_seen = False
            self.session.send('x')
        self.cancel_local(now)

    def start(self, pwm, seconds):
        self.session.owns_trial = True
        self.session.stop_seen = False
        self.pwm = pwm
        self.adjust_at = None
        command = f'{self.channel} {seconds} {pwm}'
        self.session.send(command)
        print('[Blynk 펌프] 보드에 전송: ' + command, flush=True)

    def tick(self, now, observation=None):
        session = self.session
        if self.last_poll is not None and now - self.last_poll > CLOUD_MAX_AGE:
            self.halt(now)
            self.last_poll = None
        if observation is not None:
            requested, pair = observation
            if requested > self.blocked_until:
                if pair is None or not 0 <= now - requested <= CLOUD_MAX_AGE:
                    self.halt(now)
                    self.last_poll = None
                    return
                self.last_poll, self.pair = requested, pair
        if self.pair is None:
            return

        fresh = session.r3 and session.last_sample is not None and now - session.last_sample <= USB_MAX_AGE
        idle = fresh and session.phase == 'MONITOR' and not session.owns_trial
        drain, fill = self.pair

        if self.channel is None:
            if not idle or (drain and fill):
                self.cancel_local(now)
            elif drain == fill == 0:
                self.armed = True
            elif self.armed:
                self.armed = False
                self.channel = 'a' if drain else 'b'
                self.deadline = now + RUN_SECONDS
                self.start(drain or fill, RUN_SECONDS)
            return

        target = drain if self.channel == 'a' else fill
        other = fill if self.channel == 'a' else drain
        if not fresh or not target or other or now >= self.deadline:
            self.halt(now)
        elif self.adjust_at is not None:
            # R3는 x 뒤의 버퍼를 비운다. 정지 응답과 새 MONITOR 행이 온 뒤에만 같은 펌프를 조절한다.
            if idle and session.stop_seen and session.last_sample > self.adjust_at:
                seconds = int(self.deadline - now)
                if seconds >= 1:
                    self.start(target, seconds)
                else:
                    self.cancel_local(now)
            elif now - self.adjust_at > USB_MAX_AGE:
                self.cancel_local(now)
        elif not session.owns_trial:
            # 보드의 30초 만료·거절·리셋 이후 저장된 값을 재실행하지 않는다.
            self.cancel_local(now)
        elif target != self.pwm:
            session.stop_seen = False
            session.send('x')
            self.adjust_at = now
