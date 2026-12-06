import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from blynk_telemetry import encode_frame, decode_frame
from monitor_server import BlynkCollector, Store, parse_sample, make_handlers, Server


def csv_line(level='3.2', quality='PIECEWISE_EST', a=0, b=102):
    return ','.join(map(str, [12, a, b, 650, 650, 650, level, quality,
                     1, .01, 5.4, 'SCENARIO', 650, 'SMOOTH', 1, 3, 1,
                     .01, 3.6, 'READY']))


class MonitoringTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.store = Store(str(Path(self.directory.name) / 'test.sqlite3'))

    def tearDown(self):
        self.store.db.close()
        self.directory.cleanup()

    def test_missing_quality_and_drain_prediction(self):
        self.assertIsNone(parse_sample(csv_line(level='nan'))['level_est_cm'])
        sample = parse_sample(csv_line(quality='LOW_SENS'))
        self.assertEqual(sample['level_est_cm'], 3.2)
        self.assertIsNone(sample['sensor_net_ml_s'])
        self.assertIsNone(sample['predicted40_cm'])
        self.assertIsNone(parse_sample(csv_line(a=173))['predicted40_cm'])
        self.assertIsNone(parse_sample(csv_line(a=256)))

    def test_delayed_retry_is_not_fresh_and_deduplicates(self):
        row = {'line': csv_line(), 'received_at': time.time() - 20}
        self.store.ingest([row, row])
        state = self.store.state()
        self.assertTrue(state['connected'])
        self.assertFalse(state['sensor_fresh'])
        self.assertEqual(len(state['history']), 1)
        self.assertEqual(self.store.db.execute('SELECT count(*) FROM samples').fetchone()[0], 1)

    def test_board_stop_separate_from_paused_sensor(self):
        at = time.time()
        self.store.ingest([{'line': csv_line(a=173), 'received_at': at - 3},
                           {'line': '# DATA_PAUSED: CSV paused', 'received_at': at - 1}])
        state = self.store.state()
        self.assertTrue(state['logging_paused'])
        self.assertEqual(state['board_output']['a'], 173)
        self.assertFalse(state['board_output']['fresh'])
        self.store.ingest([{'line': '# TRIAL_END: MAX_LEVEL', 'received_at': at}])
        state = self.store.state()
        self.assertFalse(state['sensor_fresh'])
        self.assertTrue(state['board_output']['fresh'])
        self.assertEqual(state['board_output']['a'], 0)
        self.assertEqual(state['operation']['phase'], 'MONITOR')

    def test_blynk_stored_only_never_fabricates_timestamp_or_pwm(self):
        collector = BlynkCollector(self.store, 'test-token', 'https://blynk.cloud/external/api')
        collector.consume({'v0': ['3.1'], 'v1': ['2.3'], 'v2': ['255'], 'v3': ['0']})
        state = self.store.state()
        self.assertTrue(state['connected'])
        self.assertFalse(state['freshness_known'])
        self.assertFalse(state['sensor_fresh'])
        self.assertEqual(state['last_valid']['level_est_cm'], 3.1)
        self.assertIsNone(state['last_valid']['received_at'])
        self.assertIsNone(state['board_output'])
        self.assertEqual(state['history'], [])

    def test_blynk_atomic_frame_stale_same_value_and_clock(self):
        collector = BlynkCollector(self.store, 'test-token', 'https://blynk.cloud/external/api')
        old = encode_frame(csv_line(a=173), time.time() - 10)
        self.assertEqual(decode_frame([old])['line'], csv_line(a=173))
        collector.consume({'v4': old})
        collector.consume({'v4': old})
        state = self.store.state()
        self.assertFalse(state['sensor_fresh'])
        self.assertFalse(state['board_output']['fresh'])
        self.assertEqual(len(state['history']), 1)
        collector.consume({'v4': encode_frame(csv_line(), time.time() - 3)})
        self.assertTrue(self.store.state()['sensor_fresh'])
        self.assertEqual(self.store.state()['board_output']['a'], 0)
        self.assertEqual(self.store.state()['settings']['sensor_stale_s'], 6)
        with self.assertRaises(ValueError):
            collector.consume({'v4': encode_frame(csv_line(), time.time() + 60)})

    def test_reload_history_is_not_current(self):
        self.store.ingest([{'line': csv_line(), 'received_at': time.time()}])
        other = Store(str(Path(self.directory.name) / 'test.sqlite3'))
        try:
            state = other.state()
            self.assertEqual(len(state['history']), 1)
            self.assertFalse(state['connected'])
            self.assertFalse(state['sensor_fresh'])
            self.assertIsNone(state['board_output'])
        finally:
            other.db.close()

    def test_http_auth_read_only_ingest_and_export(self):
        web, ingest = make_handlers(self.store, 'viewer', 'test-password')
        servers = [Server(('127.0.0.1', 0), handler) for handler in (web, ingest)]
        for server in servers:
            threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            import base64
            base = f'http://127.0.0.1:{servers[0].server_port}'
            incoming = f'http://127.0.0.1:{servers[1].server_port}/ingest'
            with self.assertRaises(HTTPError) as denied:
                urlopen(base + '/api/state')
            self.assertEqual(denied.exception.code, 401)
            body = json.dumps({'records': [{'line': csv_line(), 'received_at': time.time()}]}).encode()
            request = Request(incoming, data=body, headers={'Content-Type': 'application/json'})
            with urlopen(request) as response:
                self.assertEqual(json.load(response)['accepted'], 1)
            request.add_header('Origin', 'https://example.invalid')
            with self.assertRaises(HTTPError) as denied:
                urlopen(request)
            self.assertEqual(denied.exception.code, 403)
            auth = 'Basic ' + base64.b64encode(b'viewer:test-password').decode()
            with urlopen(Request(base + '/api/state', headers={'Authorization': auth})) as response:
                state = json.load(response)
                self.assertEqual(state['latest']['pwm_B'], 102)
            with urlopen(Request(base + '/api/export.csv', headers={'Authorization': auth})) as response:
                self.assertIn('3.2', response.read().decode('utf-8-sig'))
            with self.assertRaises(HTTPError) as denied:
                urlopen(Request(base + '/pump', data=b'{}', headers={'Authorization': auth}))
            self.assertEqual(denied.exception.code, 405)
        finally:
            for server in servers:
                server.shutdown()
                server.server_close()


if __name__ == '__main__':
    unittest.main()
