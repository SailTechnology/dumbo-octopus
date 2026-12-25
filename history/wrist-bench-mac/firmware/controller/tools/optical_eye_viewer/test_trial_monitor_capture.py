"""The UI trial reuses raw monitor sweeps; all hardware access is faked."""
import copy
import threading
import time
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import bench_handheld_position as handheld
from bench_led_codes import validate_frame


class DirectClient:
    def __init__(self, url):
        self.calls = []
        self.closes = 0
        self.fail = False

    def request(self, path, payload=None, text=False):
        self.calls.append((path, payload))
        if self.fail:
            raise OSError('response lost after POST')
        return {'short_control': True}

    def close(self):
        self.closes += 1


class MonitorCaptureTests(unittest.TestCase):
    def setUp(self):
        self.patch = patch.object(handheld, 'Client', DirectClient)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        now = time.monotonic()
        frame = {'seq': 101, 'eye': 0, 'raw': [1, 2, 3, 4],
                 'read_us_ch': [100, 200, 300, 400], 'counter_ch': [1, 2, 3, 4],
                 't_us': 400, 'boot_id': 7, 'board_boot_id': 123}
        self.monitor = SimpleNamespace(
            lock=threading.Lock(), url='http://192.0.2.1', generation=3,
            board={'device_id': 'ac276ed30abc'}, boot_id=7, eyes={'board_boot_id': 123},
            last_ok=now, lost=0, frames=[frame], cursor=101,
            led={'server_time_us': 1_000_000, 'command_id': 1},
            board_time_anchor=1.1, board_time_received=now,
            fusion=SimpleNamespace(lock=threading.RLock(), record_file=object(), record_path='joint.jsonl',
                stream={'diagnostics': {'lost': 0, 'gaps': 0, 'resets': 1}}, last_received=now))
        self.client = handheld.MonitorCaptureClient(self.monitor.url, self.monitor,
            'ac276ed30abc', 3, 'joint.jsonl')

    def test_raw_frames_keep_eye_boot_id_and_per_channel_timing_without_http(self):
        batch = self.client.request('/api/eyes/frames?after=100&limit=64')
        self.assertEqual(batch['boot_id'], 7)
        self.assertEqual(batch['board_boot_id'], 123)
        self.assertEqual(batch['latest_seq'], 101)
        self.assertEqual(batch['frames'][0]['raw_ch'], [1, 2, 3, 4])
        self.assertEqual(validate_frame(batch['frames'][0], 7, None)['read_us_ch'], [100, 200, 300, 400])
        self.assertEqual(self.client.client.calls, [])
        batch['frames'][0]['raw_ch'][0] = 50
        self.assertEqual(self.monitor.frames[0]['raw'][0], 1)

    def test_initial_cursor_returns_no_old_raw_history(self):
        batch = self.client.request('/api/eyes/frames?limit=1')
        self.assertEqual(batch['frames'], [])
        self.assertEqual(batch['latest_seq'], 101)

    def test_missing_cached_frames_report_loss_instead_of_silent_rejoin(self):
        batch = self.client.request('/api/eyes/frames?after=98&limit=64')
        self.assertEqual(batch['lost'], 2)
        self.monitor.lost = 1
        with self.assertRaisesRegex(RuntimeError, '丢帧'):
            self.client.request('/api/eyes/frames?after=100&limit=64')

    def test_generation_device_and_joint_owner_changes_reject_capture(self):
        for attribute, value in (('generation', 4), ('url', 'http://192.0.2.2')):
            previous = getattr(self.monitor, attribute)
            setattr(self.monitor, attribute, value)
            with self.assertRaisesRegex(RuntimeError, '身份'):
                self.client.request('/api/eyes/frames?after=100')
            setattr(self.monitor, attribute, previous)
        self.monitor.fusion.record_path = 'someone-elses.jsonl'
        with self.assertRaisesRegex(RuntimeError, '联合记录'):
            self.client.request('/api/eyes/frames?after=100')
        self.assertEqual(self.client.client.calls, [])

    def test_imu_gap_or_stale_stream_rejects_continuous_trial(self):
        self.monitor.fusion.stream['diagnostics']['gaps'] = 1
        with self.assertRaisesRegex(RuntimeError, 'IMU发生丢样'):
            self.client.request('/api/eyes/frames?after=100')
        self.monitor.fusion.stream['diagnostics']['gaps'] = 0
        self.monitor.fusion.last_received -= 3
        with self.assertRaisesRegex(RuntimeError, 'IMU数据流已过期'):
            self.client.request('/api/eyes/frames?after=100')

    def test_capture_led_uses_fresh_cache_then_rejects_stale_metadata(self):
        self.client.capturing = True
        self.assertEqual(self.client.request('/api/led-test')['command_id'], 1)
        self.assertEqual(self.client.client.calls, [])
        self.monitor.board_time_anchor = 5
        with self.assertRaisesRegex(RuntimeError, '状态已过期'):
            self.client.request('/api/led-test')

    def test_start_confirmation_bridges_only_older_cached_metadata(self):
        self.client.capturing = True
        self.client.confirmed_led = {'server_time_us': 1_050_000, 'command_id': 2}
        self.client.confirmed_led_at = time.monotonic()
        self.assertEqual(self.client.request('/api/led-test')['command_id'], 2)
        self.monitor.led = {'server_time_us': 1_080_000, 'command_id': 3}
        self.assertEqual(self.client.request('/api/led-test')['command_id'], 3)

    def test_control_and_restore_use_short_direct_connections_and_no_post_retry(self):
        self.client.request('/api/led-test')
        self.assertEqual(len(self.client.client.calls), 1)
        self.assertEqual(self.client.client.closes, 1)
        self.client.client.fail = True
        with self.assertRaises(OSError):
            self.client.request('/api/led-test', {'mode': 'restore'})
        self.assertEqual(len(self.client.client.calls), 2)
        self.assertEqual(self.client.client.closes, 2)

    def test_actual_runtime_returns_created_path_then_final_file_hash(self):
        from pathlib import Path
        from fusion_runtime import FusionRuntime
        import hashlib
        with TemporaryDirectory() as folder:
            self.monitor.device_id = 'ac276ed30abc'
            runtime = FusionRuntime(self.monitor, record_root=folder)
            runtime.stream = {'supported': True}
            runtime.last_received = time.monotonic()
            opened = runtime.start_recording(5)
            self.assertEqual(opened['record_path'], str(runtime.record_path))
            self.assertTrue(Path(opened['record_path']).is_absolute())
            finished = runtime.stop_recording()
            self.assertIsNone(finished['record_path'])
            self.assertEqual(finished['last_record']['path'], opened['record_path'])
            self.assertEqual(finished['last_record']['sha256'],
                             hashlib.sha256(Path(opened['record_path']).read_bytes()).hexdigest())


if __name__ == '__main__':
    unittest.main()
