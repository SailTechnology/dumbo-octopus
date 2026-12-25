"""Attitude telemetry regression through a loopback device; no hardware I/O."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time
import unittest
from unittest.mock import patch

from app import Monitor
from core import live_state


class AttitudeTests(unittest.TestCase):
    def setUp(self):
        self.payload = {
            'seq': 42, 'updated_ms': 12345, 'age_ms': 40, 'fresh': True,
            'rpy': [-12.5, 23.75, -179.25], 'q': [1, 0, 0, 0],
            'gyro_rps': [.1, -.2, .3], 'accel_mps2': [0, 0, 9.81],
        }
        payload = self.payload

        class Device(BaseHTTPRequestHandler):
            def do_GET(self):
                body = json.dumps(payload if self.path == '/api/imu' else {}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        self.device = ThreadingHTTPServer(('127.0.0.1', 0), Device)
        self.device_thread = threading.Thread(target=self.device.serve_forever, daemon=True)
        self.device_thread.start()
        self.monitor = Monitor(f'http://127.0.0.1:{self.device.server_port}', '')
        self.worker = None

    def tearDown(self):
        self.monitor.stop.set()
        if self.worker:
            self.worker.join(2)
        self.device.shutdown()
        self.device_thread.join(2)
        self.device.server_close()

    def receive(self):
        self.worker = threading.Thread(target=self.monitor.run_aux, daemon=True)
        self.worker.start()
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            with self.monitor.lock:
                received = self.monitor.imu_received > 0
            if received:
                self.monitor.stop.set()
                self.worker.join(2)
                return
            self.monitor.stop.wait(.01)
        self.fail('Loopback IMU sample was not received')

    def state(self, *, received_age_ms=25, board_age_ms=0):
        self.monitor.imu_received = 100 - received_age_ms / 1000
        with patch('core.time.monotonic', return_value=100):
            return live_state(self.monitor, {}, board_age_ms)

    def test_device_angles_reach_overview_in_degrees(self):
        self.receive()
        telemetry = self.state()['telemetry']
        self.assertTrue(telemetry['imu_valid'])
        self.assertEqual(telemetry['rpy'], [-12.5, 23.75, -179.25])
        self.assertEqual(telemetry['accel'], [0, 0, 9.81])
        self.assertEqual(telemetry['gyro'], [.1, -.2, .3])
        self.assertAlmostEqual(telemetry['imu_age_ms'], 65)

    def test_device_age_and_transport_age_both_expire_angles(self):
        self.payload['age_ms'] = 900
        self.receive()
        telemetry = self.state(received_age_ms=150)['telemetry']
        self.assertAlmostEqual(telemetry['imu_age_ms'], 1050)
        self.assertFalse(telemetry['imu_valid'])
        self.assertIsNone(telemetry['rpy'])

    def test_device_reports_no_fresh_sample(self):
        self.payload['fresh'] = False
        self.receive()
        telemetry = self.state()['telemetry']
        self.assertFalse(telemetry['imu_valid'])
        self.assertIsNone(telemetry['rpy'])

    def test_link_timeout_clears_angles(self):
        self.receive()
        telemetry = self.state(board_age_ms=3000)['telemetry']
        self.assertFalse(telemetry['imu_valid'])
        self.assertIsNone(telemetry['rpy'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
