"""真实HTTP路由的按需维护快照与身份切换检查；无实物访问。"""
import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

import app


class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.server = app.create_server(0, Path(self.temp.name))
        self.a = self.server.app
        self.a.source, self.a.device_id = 'live', 'fixture'
        self.server.monitor.url, self.server.monitor.device_id = 'http://fixture.invalid', 'fixture'
        self.a.board = {'device_id': 'fixture', 'boot_id': 7}
        self.a.board_at = time.monotonic()
        self.calls = []
        self.reply = {'device_id': 'fixture', 'boot_id': 7, 'wifi_disconnects': 3,
                      'psram_bytes': 8388608, 'psram_free_bytes': 5000000}
        def transport(url, path, payload=None, timeout=3):
            self.calls.append((url, path, payload))
            return self.reply
        self.a.transport = transport
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()

    def tearDown(self):
        self.a.stop.set()
        self.server.shutdown()
        self.worker.join(3)
        self.a.retire_monitor()
        self.server.server_close()
        self.temp.cleanup()

    def request(self):
        connection = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=3)
        try:
            connection.request('GET', '/gcs/api/board/diagnostics')
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def test_explicit_read_only_request_and_unknown_legacy_fields(self):
        self.assertEqual(self.calls, [])
        status, result = self.request()
        self.assertEqual(status, 200)
        self.assertEqual(result['wifi_disconnects'], 3)
        self.assertEqual(result['psram_free_bytes'], 5000000)
        self.assertEqual(self.calls, [('http://fixture.invalid', '/api/status', None)])
        del self.reply['boot_id']
        del self.reply['psram_free_bytes']
        status, result = self.request()
        self.assertEqual(status, 200)
        self.assertIsNone(result['boot_id'])
        self.assertIsNone(result['psram_free_bytes'])

    def test_wrong_device_and_reboot_are_not_shown_as_current_diagnostics(self):
        for changes in ({'device_id': 'other'}, {'device_id': 'fixture', 'boot_id': 8}):
            self.reply.update(changes)
            status, result = self.request()
            self.assertEqual(status, 409)
            self.assertIn('error', result)

    def test_connection_switch_during_read_discards_response(self):
        def switched(*args, **kwargs):
            self.a.source = 'offline'
            return self.reply
        self.a.transport = switched
        self.assertEqual(self.request()[0], 409)


if __name__ == '__main__':
    unittest.main()
