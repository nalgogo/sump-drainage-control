# 라즈베리파이 수위 모니터

공모전에서 사용한 조회용 웹 대시보드다. 라즈베리파이가 Blynk에서 측정값과 펌프 PWM을 받아 SQLite에 기록한다. 브라우저에서 수위 추세, 펌프별 PWM, 수신 시각과 상태를 확인하고 최근 기록을 CSV로 내려받을 수 있다. 펌프의 자동 기동은 Arduino Mega가 판단한다.

## 실행

Python 3.10 이상에서 저장소의 `monitor` 폴더로 이동한다. 웹 서버와 Blynk 조회에는 Python 표준 라이브러리만 사용한다.

```bash
cd monitor
python3 monitor_server.py
```

같은 기기의 브라우저에서 [http://127.0.0.1:8765](http://127.0.0.1:8765)를 연다. 입력을 연결하기 전에는 대기 화면이 나온다. 서버는 `data/telemetry.sqlite3`에 운전 기록을 남긴다. 기본 보존 기간은 7일이다.

PC 수집기가 같은 Blynk 기기의 **V4 문자열**에 시각을 포함한 측정 프레임을 올리는 경우에는 다음처럼 시작한다. 라즈베리파이의 Bash 터미널에서 실제 장치 토큰을 입력한다.

```bash
read -rsp 'Blynk device token: ' BLYNK_AUTH
echo
export BLYNK_AUTH
python3 monitor_server.py --blynk
```

V4에 수신 시각이 있는 프레임이 들어와야 실시간 추세가 갱신된다. V0·V1에 마지막 값만 남아 있으면 출처 시각을 확인할 수 없으므로 새로운 측정 기록으로 추가하지 않는다. PC와 라즈베리파이의 시스템 시각은 일치해야 한다. 기본 조회 주기는 2초다. 화면 갱신 주기와 Mega의 0.1초 계측 주기는 서로 다르다.

## 실험 버전

화면의 위험수위 4.0cm와 눈금 상한 5.0cm는 11월 5일 실험에 해당한다. 11월 29일 실험의 위험수위는 4.7cm다. PC 수집기는 R2·R3의 확장 CSV(22·24열)를 V4용 17열로 줄여 기존 화면에 수위와 PWM을 전달한다. 가변 예측시간과 단계출력 세부값은 PC가 기록한 원본 CSV에서 확인한다. 11월 29일 위험수위 초과시간을 비교할 때에도 해당 날짜의 원본 로그와 평가 기준을 사용한다.

기존 형식의 Mega를 라즈베리파이에 직접 연결하는 경우, `python3 -m pip install -r requirements.txt`로 pyserial을 설치하고 `python3 monitor_server.py --port /dev/ttyACM0`을 실행한다. 포트 이름은 실제 장치에 맞춘다. 이 직접 연결 모드는 12·17·20열 CSV를 지원하며, PC 수집기와 같은 시리얼 포트를 동시에 열지 않는다.

## 파일과 테스트

| 파일 | 기능 |
|---|---|
| `monitor_server.py` | Blynk·시리얼 수집, SQLite 기록, 상태 조회와 CSV 내보내기 |
| `blynk_telemetry.py` | V4 측정 프레임 인코딩·디코딩 |
| `web/` | 한국어 대시보드, 시계열 그래프와 로컬 웹 자산 |
| `tests/test_monitor.py` | 수신값 처리, 데이터 지연, 조회 API와 CSV 테스트 |

```bash
python3 -m unittest discover -s tests -v
```

D3와 Paperlogy의 배포 문서는 `D3-LICENSE.txt`와 `Paperlogy-LICENSE.txt`에 포함했다.
