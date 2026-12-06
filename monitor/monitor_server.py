#!/usr/bin/env python3
"""Read-only web monitoring for the project's real 12/17/20-column serial CSV.

No sample generator. Web and ingest servers use separate ports. The web server
has no device-command endpoint. Ingest listens on loopback only.
"""
from __future__ import annotations

import argparse
import base64
import csv
import hmac
import io
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit
from urllib.parse import urlencode
from urllib.request import Request, urlopen
from blynk_telemetry import decode_frame

BASE = Path(__file__).resolve().parent
FIELDS = ('time_s,pwm_A,pwm_B,adc_raw,adc_burst,adc_filtered,level_est_cm,'
          'sensor_quality,adc_rate_per_s,sensor_rate_cm_s,sensor_net_ml_s,phase,'
          'adc_median,filter_mode,trial_id,method,scenario,trend10_cm_s,'
          'predicted40_cm,prediction_status').split(',')
TEXT_FIELDS = {'sensor_quality', 'phase', 'filter_mode', 'prediction_status'}
SETTINGS = dict(upper_cm=5.0, danger_cm=4.0, basic_on_cm=3.5,
                early_on_cm=2.5, drain_off_cm=1.5, drain_pwm=173,
                prediction_window_s=10, prediction_horizon_s=40,
                prediction_confirm_s=0.5, calibration_min_cm=1.4,
                calibration_max_cm=5.0, sample_ms=100, area_cm2=540,
                sensor_stale_s=1.0)
INVALID_QUALITY = {'WARMUP', 'UNCALIBRATED', 'ADC_SATURATED',
                   'BELOW_CAL_RANGE', 'ABOVE_CAL_RANGE', 'ABOVE_USABLE_RANGE'}
EVENT_TYPES = ('DRAIN_ON', 'TRIAL_END', 'SCENARIO_START', 'TRIAL_PREPARE',
               'REMOTE_STOP', 'STOP', 'TIMED_STEP', 'PUMP_ON', 'END',
               'DATA_PAUSED', 'DATA_RESUMED', 'MONITOR', 'ERROR', 'BUSY',
               'REMOTE_ERROR', 'START_REJECTED', 'WARNING')


def number(value):
    try:
        v = float(value)
        return v if math.isfinite(v) else None
    except (ValueError, TypeError):
        return None


def parse_sample(line):
    if line.startswith('#'):
        return None
    cells = next(csv.reader([line]))
    if len(cells) not in (12, 17, 20) or number(cells[0]) is None:
        return None
    result = {name: None for name in FIELDS}
    for name, value in zip(FIELDS, cells):
        result[name] = value[:80] if name in TEXT_FIELDS else number(value)
    for key in ('pwm_A', 'pwm_B'):
        v = result[key]
        if v is None or not v.is_integer() or not 0 <= v <= 255:
            return None
        result[key] = int(v)
    for key in ('trial_id', 'method', 'scenario'):
        v = result[key]
        result[key] = int(v) if v is not None and v.is_integer() else None
    result['protocol_columns'] = len(cells)
    if result['sensor_quality'] in ('LOW_SENS', 'EDGE_EST'):
        for key in ('sensor_rate_cm_s', 'sensor_net_ml_s',
                    'trend10_cm_s', 'predicted40_cm'):
            result[key] = None
    if result['pwm_A'] > 0:
        result['trend10_cm_s'] = result['predicted40_cm'] = None
    return result


class Store:
    def __init__(self, database, retention_days=7):
        self.lock = threading.RLock()
        self.db = sqlite3.connect(database, check_same_thread=False)
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.execute('CREATE TABLE IF NOT EXISTS samples '
                        '(id INTEGER PRIMARY KEY, received REAL NOT NULL, body TEXT NOT NULL)')
        self.db.execute('CREATE INDEX IF NOT EXISTS samples_received ON samples(received)')
        self.db.execute('CREATE TABLE IF NOT EXISTS events '
                        '(id INTEGER PRIMARY KEY, received REAL NOT NULL, body TEXT NOT NULL)')
        self.db.commit()
        old = self.db.execute('SELECT body FROM samples ORDER BY id DESC LIMIT 18000').fetchall()
        self.history = deque((json.loads(r[0]) for r in reversed(old)), maxlen=18000)
        old_events = self.db.execute('SELECT body FROM events ORDER BY id DESC LIMIT 100').fetchall()
        self.events = deque((json.loads(r[0]) for r in reversed(old_events)), maxlen=100)
        self.latest = self.history[-1] if self.history else None
        self.last_valid = next((r for r in reversed(self.history)
                                if r.get('level_est_cm') is not None), None)
        self.source = 'none'
        self.connected = False
        self.last_ingest = 0.0
        self.last_line = 0.0
        self.connection_error = None
        self.logging_paused = False
        self.board_output = None
        self.device = None
        self.last_summary = None
        self.summary_fields = None
        self.step = None
        self.operation = None
        self.retention_days = retention_days
        self.last_cleanup = 0.0
        self.sequence = (self.latest or {}).get('sequence', 0)
        self.freshness_known = True
        self.cloud_stored = None

    def set_connection(self, connected, source='serial', error=None):
        with self.lock:
            self.connected, self.source = bool(connected), source
            self.connection_error = error

    def add_event(self, at, kind, message):
        event = dict(received_at=at, kind=kind, message=message[:600])
        self.events.append(event)
        self.db.execute('INSERT INTO events(received,body) VALUES (?,?)',
                        (at, json.dumps(event, ensure_ascii=False)))

    def ingest(self, records, source='bridge'):
        now = time.time()
        accepted = 0
        with self.lock:
            if self.source in ('serial', 'blynk') and source == 'bridge':
                raise ValueError('another collector is active; bridge ingestion disabled')
            for record in records:
                line = str(record.get('line', '')).strip()
                at = number(record.get('received_at', now))
                if not line or len(line) > 8192 or at is None or at > now + 5 or at < now - 86400:
                    continue
                if source == 'bridge':
                    self.source = 'bridge'
                self.last_ingest = now
                self.last_line = max(self.last_line, at)
                sample = parse_sample(line)
                if sample is not None:
                    # A delayed publisher batch is history, never a fresh reading.
                    if self.latest and at <= self.latest['received_at']:
                        continue
                    self.sequence += 1
                    sample.update(received_at=at, sequence=self.sequence, source=source)
                    self.freshness_known = True
                    self.cloud_stored = None
                    self.latest = sample
                    self.operation = dict(phase=sample['phase'], method=sample['method'],
                                          scenario=sample['scenario'], reason=None)
                    self.history.append(sample)
                    if sample['level_est_cm'] is not None and sample['sensor_quality'] not in INVALID_QUALITY:
                        self.last_valid = sample
                    self.board_output = dict(a=sample['pwm_A'], b=sample['pwm_B'],
                                             received_at=at, basis='CSV')
                    self.logging_paused = False
                    body = json.dumps(sample, ensure_ascii=False, allow_nan=False)
                    self.db.execute('INSERT INTO samples(received,body) VALUES (?,?)', (at, body))
                    accepted += 1
                    continue
                if not line.startswith('#'):
                    continue
                msg = line[1:].strip()
                if msg.startswith('DEVICE:'):
                    self.device = msg[7:].strip()[:120]
                if msg.startswith('SUMMARY_HEADER:'):
                    self.summary_fields = next(csv.reader([msg.split(':', 1)[1].strip()]))
                elif msg.startswith('SUMMARY:') and self.summary_fields:
                    cells = next(csv.reader([msg.split(':', 1)[1].strip()]))
                    self.last_summary = dict(zip(self.summary_fields, cells))
                if msg.startswith(('DATA_PAUSED', 'BOTH_PUMPS_OFF')):
                    self.logging_paused = True
                if msg.startswith(('DATA_RESUMED', 'MONITOR', 'SCENARIO_START', 'TRIAL_PREPARE', 'TIMED_STEP')):
                    self.logging_paused = False
                if msg.startswith('TIMED_STEP:'):
                    self.step = dict(re.findall(r'(channel|seconds|pwm)=([^;\s]+)', msg))
                if msg.startswith(('TRIAL_END:', 'REMOTE_STOP:', 'STOP:')):
                    self.operation = dict(phase='MONITOR', method=None, scenario=None,
                                          reason=msg.split(':', 1)[1].strip())
                elif msg.startswith('MONITOR:'):
                    self.operation = dict(phase='MONITOR', method=None, scenario=None, reason=None)
                ack = re.match(r'REMOTE_OK A=(\d+) B=(\d+)', msg)
                if ack:
                    a, b = map(int, ack.groups())
                    if 0 <= a <= 255 and 0 <= b <= 255:
                        self.board_output = dict(a=a, b=b, received_at=at, basis='REMOTE_OK')
                if msg.startswith(('TRIAL_END:', 'REMOTE_STOP:', 'STOP:', 'BOTH_PUMPS_OFF', 'MONITOR:')):
                    self.board_output = dict(a=0, b=0, received_at=at, basis=msg.split(':')[0])
                kind = msg.split(':', 1)[0]
                if kind in EVENT_TYPES:
                    self.add_event(at, kind, msg)
                    accepted += 1
            self.db.commit()
            if now - self.last_cleanup > 60:
                cutoff = now - self.retention_days * 86400
                self.db.execute('DELETE FROM samples WHERE received < ?', (cutoff,))
                self.db.execute('DELETE FROM events WHERE received < ?', (cutoff,))
                self.db.commit()
                self.last_cleanup = now
        return accepted

    @staticmethod
    def downsample(rows, maximum):
        if len(rows) <= maximum:
            return rows
        width = max(1, math.ceil(len(rows) / max(1, maximum // 9)))
        result = []
        for i in range(0, len(rows), width):
            group = rows[i:i + width]
            valid = [r for r in group if r['level_est_cm'] is not None]
            chosen = [group[0], group[-1]]
            if valid:
                chosen += [min(valid, key=lambda r: r['level_est_cm']),
                           max(valid, key=lambda r: r['level_est_cm'])]
            invalid = next((r for r in group if r['level_est_cm'] is None), None)
            if invalid:
                chosen.append(invalid)
            for key in ('pwm_A', 'pwm_B'):
                chosen += [min(group, key=lambda r: r[key]), max(group, key=lambda r: r[key])]
            seen = set()
            for row in sorted(chosen, key=lambda r: r['sequence']):
                if row['sequence'] not in seen:
                    result.append(row)
                    seen.add(row['sequence'])
        return result

    def state(self, minutes=5):
        now = time.time()
        with self.lock:
            connected = (self.connected if self.source in ('serial', 'blynk') else
                         self.last_ingest > 0 and now - self.last_ingest < 5)
            age = None if self.latest is None else max(0, now - self.latest['received_at'])
            settings = dict(SETTINGS)
            if self.source == 'blynk':
                settings.update(sensor_stale_s=6.0, chart_gap_s=8.0)
            sensor_fresh = bool(connected and self.freshness_known and age is not None
                                and age <= settings['sensor_stale_s'])
            output = dict(self.board_output) if self.board_output else None
            if output:
                output['age_s'] = max(0, now - output['received_at'])
                output['fresh'] = bool(connected and self.freshness_known and
                                       output['age_s'] <= (6.0 if self.source == 'blynk' else 2.0))
            rows = [r for r in self.history if r['received_at'] >= now - minutes * 60]
            last_valid = self.cloud_stored or self.last_valid
            return dict(server_time=now, settings=settings, source=self.source,
                        connected=connected, sample_age_s=age, sensor_fresh=sensor_fresh,
                        latest=self.latest, last_valid=last_valid,
                        freshness_known=self.freshness_known,
                        cloud_stored=self.cloud_stored,
                        board_output=output, logging_paused=self.logging_paused,
                        connection_error=self.connection_error, device=self.device,
                        step=self.step, operation=self.operation, last_summary=self.last_summary,
                        history=self.downsample(rows, 1600), events=list(reversed(self.events)))

    def export_csv(self, hours=24):
        out = io.StringIO(newline='')
        writer = csv.writer(out)
        writer.writerow(['received_utc', 'received_unix'] + FIELDS)
        with self.lock:
            cursor = self.db.execute('SELECT received,body FROM samples WHERE received >= ? ORDER BY id',
                                     (time.time() - hours * 3600,))
            for at, body in cursor:
                row = json.loads(body)
                writer.writerow([time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime(at)) + 'Z',
                                 at] + [row.get(f) for f in FIELDS])
        return ('\ufeff' + out.getvalue()).encode('utf-8')


class BlynkCollector(threading.Thread):
    """Read Blynk stored values; never send commands or update a datastream."""
    def __init__(self, store, token, base_url, pin='v4', interval=2.0):
        super().__init__(daemon=True)
        parsed = urlsplit(base_url)
        if parsed.scheme != 'https' or not parsed.hostname or parsed.query or parsed.fragment or parsed.username:
            raise ValueError('BLYNK_URL must be an HTTPS API base URL without credentials/query')
        self.store, self.token = store, token
        self.url, self.pin, self.interval = base_url.rstrip('/') + '/getAll', pin.lower(), interval
        self.closed = threading.Event()

    def consume(self, data):
        if not isinstance(data, dict):
            raise ValueError('invalid Blynk response')
        data = {key.lower(): value for key, value in data.items()}
        frame = data.get(self.pin)
        if frame not in (None, '', ['']):
            row = decode_frame(frame)
            if parse_sample(row['line']) is None:
                raise ValueError('invalid telemetry CSV')
            now = time.time()
            if not now - 86400 <= row['received_at'] <= now + 5:
                raise ValueError('PC source clock or telemetry timestamp is invalid')
            with self.store.lock:
                self.store.freshness_known = True
                self.store.cloud_stored = None
            self.store.ingest([row], 'blynk')
        else:
            # getAll has no per-value source timestamp. Do not create graph points
            # or infer fresh sensor/PWM status from the time of this HTTP fetch.
            def scalar(value):
                if isinstance(value, list):
                    value = value[0] if len(value) == 1 else None
                return number(value)
            with self.store.lock:
                self.store.freshness_known = False
                level = scalar(data.get('v0'))
                self.store.cloud_stored = dict(level_est_cm=level,
                    sensor_net_ml_s=scalar(data.get('v1')), received_at=None,
                    sensor_quality='SOURCE_TIME_UNKNOWN') if level is not None else None
        self.store.set_connection(True, 'blynk')

    def run(self):
        while not self.closed.is_set():
            try:
                request = Request(self.url + '?' + urlencode({'token': self.token}),
                                  headers={'Accept': 'application/json'})
                with urlopen(request, timeout=4) as response:
                    body = response.read(65537)
                    if len(body) > 65536:
                        raise ValueError('Blynk response too large')
                    self.consume(json.loads(body))
            except Exception as exc:
                # Network exceptions can contain the token-bearing URL.
                self.store.set_connection(False, 'blynk', type(exc).__name__)
            self.closed.wait(self.interval)

    def close(self):
        self.closed.set()
        self.join(timeout=5)


class SerialCollector(threading.Thread):
    def __init__(self, store, port):
        super().__init__(daemon=True)
        self.store, self.port = store, port
        self.closed = threading.Event()
        self.ser = None
        self.write_lock = threading.Lock()

    def run(self):
        import serial
        while not self.closed.is_set():
            try:
                ser = serial.Serial(port=None, baudrate=115200, timeout=.2, write_timeout=1)
                ser.dtr = False
                ser.rts = False
                if os.name != 'nt':
                    ser.exclusive = True
                ser.port = self.port
                ser.open()
                self.ser = ser
                self.store.set_connection(True, 'serial')
                buffer = bytearray()
                while not self.closed.is_set():
                    buffer.extend(ser.read(min(ser.in_waiting or 1, 8192)))
                    while b'\n' in buffer:
                        raw, _, remainder = buffer.partition(b'\n')
                        buffer = bytearray(remainder)
                        line = raw.decode('utf-8', errors='replace').strip()
                        self.store.ingest([dict(line=line, received_at=time.time())], 'serial')
                    if len(buffer) > 8192:
                        buffer.clear()
            except Exception as exc:
                self.store.set_connection(False, 'serial', type(exc).__name__)
            finally:
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                self.ser = None
            self.closed.wait(2)

    def send_from_local_console(self, command):
        # Called only by explicit --console stdin; never exposed as HTTP.
        if not self.ser or not self.ser.is_open:
            raise RuntimeError('serial is not connected')
        command = command.strip()
        if not command or len(command) > 79 or '\n' in command or '\r' in command:
            raise ValueError('one firmware command, up to 79 characters')
        with self.write_lock:
            self.ser.write((command + '\n').encode('ascii'))

    def close(self):
        self.closed.set()
        self.join(timeout=1)


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handlers(store, username, password):
    assets = {'/': ('index.html', 'text/html; charset=utf-8'),
              '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
              '/live.js': ('live.js', 'text/javascript; charset=utf-8'),
              '/style.css': ('style.css', 'text/css; charset=utf-8'),
              '/Paperlogy-Regular.woff2': ('Paperlogy-Regular.woff2', 'font/woff2'),
              '/Paperlogy-Medium.woff2': ('Paperlogy-Medium.woff2', 'font/woff2'),
              '/d3.min.js': ('d3.min.js', 'text/javascript; charset=utf-8')}

    class Web(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def respond(self, code, body, content_type='application/json; charset=utf-8', extra=None):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            if extra:
                for key, value in extra.items():
                    self.send_header(key, value)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def authorized(self):
            if not password:
                return True
            supplied = self.headers.get('Authorization', '')
            expected = 'Basic ' + base64.b64encode((username + ':' + password).encode()).decode()
            return hmac.compare_digest(supplied, expected)

        def do_GET(self):
            if not self.authorized():
                self.respond(401, b'Authentication required', 'text/plain',
                             {'WWW-Authenticate': 'Basic realm="Drainage Monitor", charset="UTF-8"'})
                return
            path = urlsplit(self.path)
            query = parse_qs(path.query)
            if path.path == '/api/state':
                try:
                    minutes = min(30, max(1, int(query.get('minutes', ['5'])[0])))
                except ValueError:
                    minutes = 5
                self.respond(200, json.dumps(store.state(minutes), ensure_ascii=False,
                                              allow_nan=False).encode())
            elif path.path == '/api/export.csv':
                try:
                    hours = min(168, max(1, int(query.get('hours', ['24'])[0])))
                except ValueError:
                    hours = 24
                self.respond(200, store.export_csv(hours), 'text/csv; charset=utf-8',
                             {'Content-Disposition': 'attachment; filename="drainage_telemetry.csv"'})
            elif path.path in assets:
                filename, kind = assets[path.path]
                self.respond(200, (BASE / 'web' / filename).read_bytes(), kind)
            else:
                self.respond(404, b'Not found', 'text/plain')

        def do_POST(self):
            self.respond(405, b'Web interface is read-only', 'text/plain')

    class Ingest(Web):
        def do_GET(self):
            self.respond(405, b'Ingest only', 'text/plain')

        def do_POST(self):
            if self.path != '/ingest':
                self.respond(404, b'Not found', 'text/plain')
                return
            # Prevent browser forms/fetches from using a loopback ingest service.
            if self.headers.get('Origin'):
                self.respond(403, b'Browser ingestion is disabled', 'text/plain')
                return
            try:
                if not self.headers.get('Content-Type', '').startswith('application/json'):
                    raise ValueError('JSON required')
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 262144:
                    raise ValueError('invalid size')
                payload = json.loads(self.rfile.read(length))
                rows = payload['records']
                if not isinstance(rows, list) or len(rows) > 500:
                    raise ValueError('invalid records')
                if any(not isinstance(row, dict) for row in rows):
                    raise ValueError('invalid record')
                accepted = store.ingest(rows)
                self.respond(200, json.dumps({'accepted': accepted}).encode())
            except (ValueError, TypeError, KeyError, csv.Error):
                self.respond(400, b'{"error":"invalid telemetry batch"}')

    return Web, Ingest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--web-port', type=int, default=8765)
    parser.add_argument('--ingest-port', type=int, default=8766)
    parser.add_argument('--port', help='optional exclusive USB serial input; do not also run another bridge')
    parser.add_argument('--blynk', action='store_true', help='read Blynk HTTPS values; no USB needed')
    parser.add_argument('--telemetry-pin', default=os.getenv('BLYNK_TELEMETRY_PIN', 'v4'))
    parser.add_argument('--console', action='store_true', help='enable local terminal firmware commands only')
    parser.add_argument('--database', default=str(BASE / 'data' / 'telemetry.sqlite3'))
    parser.add_argument('--retention-days', type=int, default=7)
    args = parser.parse_args()
    if args.blynk and args.port:
        parser.error('choose either --blynk or --port')
    if args.blynk and not os.getenv('BLYNK_AUTH'):
        parser.error('--blynk requires BLYNK_AUTH in server environment')
    if args.console and not args.port:
        parser.error('--console requires --port')
    if args.port:
        try:
            import serial  # noqa: F401
        except ImportError:
            parser.error('USB input requires: python -m pip install pyserial')
    Path(args.database).expanduser().resolve().parent.mkdir(parents=True, exist_ok=True)
    store = Store(args.database, max(1, args.retention_days))
    web_handler, ingest_handler = make_handlers(store, os.getenv('MONITOR_USERNAME', 'viewer'),
                                                os.getenv('MONITOR_PASSWORD', ''))
    web = Server((args.host, args.web_port), web_handler)
    ingest = Server(('127.0.0.1', args.ingest_port), ingest_handler)
    collector = (BlynkCollector(store, os.environ['BLYNK_AUTH'],
                 os.getenv('BLYNK_URL', 'https://blynk.cloud/external/api'), args.telemetry_pin)
                 if args.blynk else SerialCollector(store, args.port) if args.port else None)
    if collector:
        store.set_connection(False, 'blynk' if args.blynk else 'serial')
        collector.start()
    threading.Thread(target=ingest.serve_forever, daemon=True).start()
    if args.console:
        def console():
            print('Local console enabled. Type firmware commands such as run 3 1, s 30 173, x.')
            while True:
                try:
                    command = input('firmware> ')
                    collector.send_from_local_console(command)
                except EOFError:
                    return
                except Exception as exc:
                    print('Console:', type(exc).__name__)
        threading.Thread(target=console, daemon=True).start()
    print(f'Monitor: http://{args.host}:{args.web_port}')
    print('Waiting for real device data. No simulated samples are generated.')
    try:
        web.serve_forever()
    except KeyboardInterrupt:
        print('\nStopping monitor.')
    finally:
        if args.console and collector:
            try:
                collector.send_from_local_console('x')
            except Exception:
                pass
        if collector:
            collector.close()
        ingest.shutdown()
        ingest.server_close()
        web.server_close()


if __name__ == '__main__':
    main()
