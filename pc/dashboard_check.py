"""Blynk에 전송한 행을 라즈베리파이 대시보드가 실제로 받았는지 확인한다."""
import json
import threading
import time
from collections import deque
from urllib.request import Request, urlopen

from sump_telemetry import Cloud


class DashboardCloud(Cloud):
    def __init__(self, token, state_url):
        super().__init__(token)
        self.state_url = state_url
        self.sent = deque(maxlen=64)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.checker = threading.Thread(target=self._check, daemon=True)

    def start_check(self):
        self.checker.start()

    def stop_check(self):
        self.stop_event.set()

    def send(self, values):
        super().send(values)
        _, received_at, csv = json.loads(values['v4'])
        device_time, pwm_a, pwm_b = map(float, csv.split(',', 3)[:3])
        with self.lock:
            self.sent.append((received_at, device_time, pwm_a, pwm_b))

    def _check(self):
        previous = None
        while not self.stop_event.wait(6):
            now = time.time()
            with self.lock:
                recent = {key for key in self.sent if now - 90 <= key[0] <= now + 1}
            if not recent:
                if previous is not None:
                    print('[웹] 최근에 전송한 측정값이 없어 수신 확인을 기다립니다.', flush=True)
                previous = None
                continue
            try:
                request = Request(self.state_url, headers={'Accept': 'application/json', 'Cache-Control': 'no-cache'})
                with urlopen(request, timeout=3) as response:
                    state = json.loads(response.read(1024 * 1024))
                status = dashboard_status(state, recent, time.time())
            except (OSError, ValueError, TypeError):
                status = '대시보드 응답을 읽지 못했습니다. 다음 조회 때 다시 확인합니다.'
            if status != previous and not self.stop_event.is_set():
                print('[웹] ' + status, flush=True)
            previous = status


def dashboard_status(state, sent, now):
    if not isinstance(state, dict):
        raise ValueError('invalid state')
    if state.get('sensor_fresh') and state.get('source') == 'blynk':
        rows = [state.get('latest')] + (state.get('history') or [])
        for row in rows:
            if not isinstance(row, dict):
                continue
            key = tuple(row.get(field) for field in ('received_at', 'time_s', 'pwm_A', 'pwm_B'))
            if all(isinstance(value, (float, int)) for value in key) and now - 8 <= key[0] <= now + 1 and key in sent:
                return '실시간 수신 확인. 이 PC에서 보낸 측정값이 라즈베리파이 대시보드에 도착했습니다.'
    return '대시보드에서 이 PC가 보낸 최신 측정값을 기다리고 있습니다.'
