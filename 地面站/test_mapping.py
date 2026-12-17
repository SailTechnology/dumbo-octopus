"""Read-only live-mapping endpoint checks with a fake board response."""
import copy
import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

import app


class FakeSession:
    def __init__(self, monitor, data, on_request=None):
        self.monitor, self.data, self.on_request = monitor, data, on_request
        self.calls = 0

    def request(self, path):
        assert path == '/api/motion'
        self.calls += 1
        if self.on_request:
            self.on_request()
        return copy.deepcopy(self.data)


class MappingEndpointTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.server = app.create_server(0, Path(self.temp.name))
        self.application = self.server.app
        self.application.source = 'live'
        self.application.device_id = 'mapping-test'
        self.application.board = {'device_id': 'mapping-test', 'boot_id': 71}
        self.application.board_at = time.monotonic()
        self.application.motion.observed = {
            'device_id': 'mapping-test', 'boot_id': 71, 'session_id': 8,
            'parameter_revision': 3, 'active': True, 'pwm_enabled': True,
            'server_ms': 1099
        }
        self.application.motion.received = time.monotonic()
        self.data = {
            'protocol': 'dumbo_motion_v1', 'device_id': 'mapping-test',
            'boot_id': 71, 'session_id': 8, 'parameter_revision': 3,
            'active': True, 'pwm_enabled': True, 'server_ms': 1100,
            'ticks': 20, 'pulse_us': [1500] * 5
        }
        self.session = FakeSession(self.server.monitor, self.data)
        self.application.board_session = self.session
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.application.stop.set()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        self.temp.cleanup()

    def get(self, *, origin=None):
        conn = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=2)
        headers = {}
        if origin is not None:
            headers['Origin'] = origin
        conn.request('GET', '/gcs/api/mapping', headers=headers)
        response = conn.getresponse()
        data = response.read()
        conn.close()
        return response.status, data

    def test_same_origin_returns_one_full_board_response_read_only(self):
        status, body = self.get(origin=f'http://127.0.0.1:{self.server.server_port}')
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body), self.data)
        self.assertEqual(self.session.calls, 1)

    def test_cross_origin_is_rejected_before_board_io(self):
        status, _ = self.get(origin='http://attacker.invalid')
        self.assertEqual(status, 403)
        self.assertEqual(self.session.calls, 0)

    def test_session_change_during_read_is_rejected(self):
        def change_session():
            self.application.motion.observed['session_id'] = 9
        self.session.on_request = change_session
        status, _ = self.get(origin=f'http://127.0.0.1:{self.server.server_port}')
        self.assertEqual(status, 409)

    def test_stale_or_offline_controller_never_uses_cached_pwm(self):
        self.application.source = 'offline'
        status, _ = self.get(origin=f'http://127.0.0.1:{self.server.server_port}')
        self.assertEqual(status, 409)
        self.assertEqual(self.session.calls, 0)


if __name__ == '__main__':
    unittest.main()
