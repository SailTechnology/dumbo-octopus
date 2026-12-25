"""Discovery and connection tests use fake transports, never physical devices."""
import copy
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import app
from discovery import lan_targets, probe_controller, select_controller


OLD = 'ac276ed30abc'
NEW = 'ac276ed2adf8'


def controller(device):
    return {'board': 'Waveshare ESP32-S3-Zero-N8R8 / dumbo mainboard',
            'device_id': device, 'version': '0.8.3-n8r8', 'navigation': {}, 'servo_test': {}}


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.server = app.create_server(0, Path(self.temp.name))
        self.a = self.server.app
        self.calls, self.devices = [], {}
        self.a.transport = self.transport
        self.a.discovery.targets = lambda: (['172.20.10.0/28'], [f'http://172.20.10.{i}' for i in (2, 4, 11)])
        self.a.discovery.udp = lambda: []
        self.patches = [patch.object(app.Monitor, name, lambda self: None)
                        for name in ('run', 'run_aux', 'run_codes')]
        self.patches.append(patch.object(type(self.server.monitor.fusion), 'run', lambda self: None))
        for p in self.patches:
            p.start()

    def tearDown(self):
        self.a.stop.set()
        self.a.retire_monitor()
        self.server.server_close()
        for p in reversed(self.patches):
            p.stop()
        self.temp.cleanup()

    def transport(self, url, path, payload=None, timeout=3):
        self.calls.append((url, path, payload))
        self.assertIsNone(payload, 'Discovery/connection must not issue device commands')
        status = self.devices.get(url)
        if status is None:
            raise OSError('offline')
        if path == '/api/status':
            return copy.deepcopy(status)
        if path == '/api/hello':
            raise RuntimeError('HTTP 404')
        if path == '/api/ota':
            return {'device_id': status['device_id'], 'version': status['version'], 'rollback_enabled': True,
                    'running_partition': 'ota_0', 'max_image_bytes': 3145728}
        if path == '/api/ptk':
            return {'device_id': status['device_id'], 'servo': 4, 'read_only': True}
        raise ValueError(path)

    def remember(self, device=OLD, url='http://172.20.10.11'):
        self.a.workspace.store.save('robot_connection', {'url': url, 'device_id': device})

    def test_new_single_board_replaces_obsolete_ip_and_identity(self):
        self.remember()
        self.devices['http://172.20.10.2'] = controller(NEW)
        self.a.discovery.search()
        self.assertEqual(self.a.source, 'live')
        self.assertEqual(self.a.device_id, NEW)
        saved = self.a.workspace.store.load('robot_connection', {})
        self.assertEqual(saved, {'url': 'http://172.20.10.2', 'device_id': NEW, 'auto_connect': True})

    def test_remembered_board_connects_without_full_scan(self):
        self.remember(NEW, 'http://172.20.10.2')
        self.devices['http://172.20.10.2'] = controller(NEW)
        self.a.discovery.targets = lambda: self.fail('Saved identity should connect directly')
        self.a.discovery.search()
        self.assertEqual(self.a.device_id, NEW)

    def test_changed_ip_finds_same_board_among_multiple(self):
        self.remember()
        self.devices.update({'http://172.20.10.2': controller(NEW), 'http://172.20.10.4': controller(OLD)})
        self.a.discovery.search()
        self.assertEqual(self.a.device_id, OLD)
        self.assertEqual(self.server.monitor.url, 'http://172.20.10.4')

    def test_unknown_multiple_boards_require_selection(self):
        self.devices.update({'http://172.20.10.2': controller(NEW), 'http://172.20.10.4': controller(OLD)})
        self.a.discovery.search()
        self.assertEqual(self.a.source, 'offline')
        self.assertEqual(self.a.discovery.snapshot()['phase'], 'choose')

    def test_live_disconnect_switches_to_unique_online_board(self):
        self.a.source, self.a.device_id, self.a.board_at = 'live', OLD, time.monotonic() - 30
        self.devices['http://172.20.10.2'] = controller(NEW)
        self.a.discovery.search()
        self.assertEqual(self.a.device_id, NEW)
        self.assertEqual(self.a.discovery.snapshot()['phase'], 'connected')

    def test_live_board_reconnects_at_changed_address(self):
        self.a.source, self.a.device_id, self.a.board_at = 'live', OLD, time.monotonic() - 30
        self.devices['http://172.20.10.4'] = controller(OLD)
        self.a.discovery.search()
        self.assertEqual(self.server.monitor.url, 'http://172.20.10.4')
        self.assertGreater(self.a.board_at, time.monotonic() - 2)

    def test_cancel_during_probe_cannot_reconnect(self):
        self.devices['http://172.20.10.2'] = controller(NEW)
        def cancel(url, path, payload=None, timeout=3):
            self.a.discovery.cancel()
            return self.transport(url, path, payload, timeout)
        self.a.transport = cancel
        self.a.discovery.search()
        self.assertEqual(self.a.source, 'offline')
        self.assertFalse(self.a.discovery.snapshot()['enabled'])

    def test_explicit_disconnect_stays_paused_until_search(self):
        self.a.connect({'source': 'offline'})
        self.devices['http://172.20.10.2'] = controller(NEW)
        self.a.discovery.search()
        self.assertEqual(self.calls, [])
        self.assertNotEqual(self.a.workspace.store.load('robot_connection', {}).get('auto_connect'), False)
        self.a.discovery.request_scan()
        self.a.discovery.search()
        self.assertEqual(self.a.device_id, NEW)

    def test_replay_is_not_replaced_by_discovery(self):
        self.a.source = 'replay'
        self.a.discovery.search()
        self.assertEqual(self.calls, [])

    def test_discovery_does_not_interrupt_active_control(self):
        self.devices['http://172.20.10.2'] = controller(NEW)
        self.a.servo_live.session = {'active': True}
        self.a.discovery.search()
        self.assertEqual(self.a.source, 'offline')
        self.assertIn('请先停止', self.a.discovery.snapshot()['message'])

    def test_beacon_and_mismatched_ota_are_rejected(self):
        def beacon(url, path, payload=None, timeout=3):
            return {'device_id': NEW, 'version': 'beacon', 'protocol': 'dumbo_beacons_v1'}
        self.assertIsNone(probe_controller(beacon, 'http://172.20.10.2'))
        def legacy_beacon(url, path, payload=None, timeout=3):
            if path == '/api/hello':raise RuntimeError('HTTP 404')
            return dict(device_id=NEW, version='1.0.1-n8r8', project='dumbo_beacon',
                        rollback_enabled=True, max_image_bytes=1000, running_partition='ota_0')
        self.assertIsNone(probe_controller(legacy_beacon, 'http://172.20.10.2'))
        def mismatch(url, path, payload=None, timeout=3):
            return controller(NEW) if path == '/api/status' else {'device_id': OLD, 'version': '0.8.3-n8r8'}
        self.assertIsNone(probe_controller(mismatch, 'http://172.20.10.2'))

    def test_lan_scope_uses_actual_hotspot_prefix_and_bounded_large_network(self):
        networks, urls = lan_targets([{'address': '172.20.10.3', 'prefix': 28}])
        self.assertEqual(networks, ['172.20.10.0/28'])
        self.assertEqual(len(urls), 13)
        self.assertNotIn('http://172.20.10.3', urls)
        self.assertNotIn('http://172.20.10.15', urls)
        networks, urls = lan_targets([{'address': '10.2.3.4', 'prefix': 8}, {'address': '100.79.98.42', 'prefix': 10}])
        self.assertEqual(networks, ['10.2.3.0/24'])
        self.assertLessEqual(len(urls), 254)


if __name__ == '__main__':
    unittest.main()
