"""Exercise the viewer boundary, not only the decoder/filter in isolation."""
import http.client
import json
import threading
import time
import unittest

from test_optical_codes_generalized import frames
from viewer import Handler, Monitor, ViewerServer


class ViewerFusionIntegration(unittest.TestCase):
    def test_two_eye_global_sequence_reaches_decoder(self):
        monitor = Monitor('http://172.20.10.11', 'offline-test')
        monitor.code_config.update(valid=True, frequencies_hz=[3, 7, 11], window_s=4.0)
        for frame in frames():
            frame['t_us'] = frame['read_us_ch'][-1]
            monitor.frames.append(frame)
        monitor.last_frame_by_eye = [time.monotonic()] * 2
        monitor.update_codes()
        for result in monitor.codes:
            self.assertTrue(result['valid'], result)
            self.assertEqual([x['id'] for x in result['ids'] if x['present']], [1, 2, 3])

    def test_http_pages_and_configuration_guards(self):
        monitor = Monitor('http://172.20.10.11', 'offline-test')
        server = ViewerServer(('127.0.0.1', 0), Handler)
        server.monitor = monitor
        server.control_lock = threading.Lock()
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        def request(path, data=None, origin=None):
            # Recording intentionally allows up to 3 s for a real stream to warm up.
            connection = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=5)
            headers = {'Content-Type': 'application/json'}
            if origin:
                headers['Origin'] = origin
            connection.request('GET' if data is None else 'POST', path,
                               None if data is None else json.dumps(data), headers)
            response = connection.getresponse()
            status, content = response.status, response.read()
            connection.close()
            return status, content
        try:
            for path in ('/fusion', '/fusion.js', '/fusion.css', '/api/fusion/status'):
                self.assertEqual(request(path)[0], 200, path)
            status, content = request('/api/fusion/example')
            self.assertEqual(status, 200)
            template = json.loads(content)
            status, content = request('/api/fusion/config', template)
            self.assertEqual(status, 200, content)
            self.assertFalse(json.loads(content)['config_ready'])
            self.assertEqual(request('/api/fusion/start', {'confirm_initial_pose': True})[0], 400)
            self.assertEqual(request('/api/fusion/config', template, 'https://unrelated.example')[0], 403)
            self.assertEqual(request('/api/fusion/export')[0], 409)
            self.assertEqual(request('/api/fusion/record/start', {'duration_s': 30})[0], 409)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=3)


if __name__ == '__main__':
    unittest.main()
