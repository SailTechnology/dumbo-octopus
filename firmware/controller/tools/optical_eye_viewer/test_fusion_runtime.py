"""Runtime integration against the actual ESKF and bearing adapter.

All coordinates and samples are synthetic fixtures, including the one marked
``measured`` to exercise the guarded live path; none is a hardware calibration.
"""
import copy
import hashlib
import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from fusion_observations import example_config, synthetic_decoded
from fusion_runtime import FusionRuntime
from inertial_fusion import FusionConfig, InertialFusion


class RuntimeTests(unittest.TestCase):
    def test_idle_worker_does_not_open_raw_stream_until_configured(self):
        self.runtime.clear_configuration()
        polled = threading.Event()
        def poll():
            polled.set()
            self.monitor.stop.wait(.02)
            return self.batch([self.sample()])
        with patch('joint_capture.JointCaptureClient') as client:
            client.return_value.poll.side_effect = poll
            worker = threading.Thread(target=self.runtime.run, daemon=True)
            worker.start()
            try:
                self.monitor.stop.wait(.15)
                client.assert_not_called()
                self.runtime.configure(self.cfg)
                self.assertTrue(polled.wait(1))
            finally:
                self.monitor.stop.set()
                worker.join(2)
            self.assertFalse(worker.is_alive())
            client.return_value.close.assert_called_once()

    def test_raw_record_request_warms_idle_stream_before_opening_file(self):
        self.runtime.clear_configuration()
        self.runtime.last_received = 0
        self.runtime.stream = {'supported': False}
        def poll():
            self.monitor.stop.wait(.02)
            return self.batch([self.sample()])
        with patch('joint_capture.JointCaptureClient') as client:
            client.return_value.poll.side_effect = poll
            worker = threading.Thread(target=self.runtime.run, daemon=True)
            worker.start()
            try:
                self.runtime.start_recording()
                self.assertIsNotNone(self.runtime.record_file)
                self.assertTrue(self.runtime.stream['supported'])
                client.assert_called_once()
                self.runtime.stop_recording()
            finally:
                self.monitor.stop.set()
                worker.join(2)
            self.assertFalse(worker.is_alive())

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.monitor = SimpleNamespace(device_id='unit-test-fixture', stop=threading.Event(),
                                       lock=threading.RLock(), url='http://unused', generation=0)
        self.runtime = FusionRuntime(self.monitor, record_root=self.folder.name)
        self.cfg = example_config('moving_beacons', synthetic=True)
        self.cfg['provenance'] = 'measured'
        self.cfg['description'] = 'Synthetic unit test of the measured-configuration guard only.'
        self.runtime.configure(self.cfg)
        self.sequence, self.t = 100, 10.0
        self.runtime.ingest(self.batch([self.sample()]))
        self.addCleanup(self.runtime.stop_recording)

    def sample(self, **updates):
        item = {'time_s': self.t, 'sequence': self.sequence, 'epoch': '123:1:0',
                'accel_mps2': [0, 0, 9.80665], 'gyro_rps': [0, 0, 0],
                'valid': True, 'saturated': False, 'timebase_ready': True}
        item.update(updates)
        return item

    def batch(self, samples, **updates):
        item = {'samples': samples, 'supported': True, 'status': 'ok', 'boot_id': 123,
                'epoch': '123:1:0', 'reset': False,
                'diagnostics': {'fusion_ready': True, 'timing_uncertainty_s': .0025}}
        item.update(updates)
        return item

    def advance(self, count=1, **sample_changes):
        samples = []
        for _ in range(count):
            self.sequence += 1
            self.t = round(self.t+.005, 9)
            samples.append(self.sample(**sample_changes))
        self.runtime.ingest(self.batch(samples))
        return samples

    def start(self):
        self.runtime.start(confirm_initial_pose=True)
        self.advance()

    def decoded(self, eye=0, start=10.01):
        result = synthetic_decoded(start_s=start)
        x_eye = -.03 if eye == 0 else .03
        for index, x_beacon in enumerate((-.1, .1)):
            u, v = -(x_beacon-x_eye)/2/.8, -.05/2/.8
            result['ids'][index] = synthetic_decoded(u, v, start)['ids'][index]
        return result

    def test_no_synthetic_or_unconfigured_formal_start(self):
        for cfg in (example_config(synthetic=True), example_config()):
            self.runtime.configure(cfg)
            with self.assertRaises(ValueError):
                self.runtime.start(confirm_initial_pose=True)
            self.assertFalse(self.runtime.snapshot()['active'])

    def test_pose_confirmation_and_ready_stream_required(self):
        with self.assertRaisesRegex(ValueError, '初始状态'):
            self.runtime.start()
        self.runtime.stream['diagnostics']['fusion_ready'] = False
        with self.assertRaisesRegex(RuntimeError, '尚未就绪'):
            self.runtime.start(confirm_initial_pose=True)

    def test_actual_first_sample_is_anchor_then_full_imu_propagates(self):
        self.start()
        state = self.runtime.snapshot()['estimate']
        self.assertTrue(self.runtime.armed)
        self.assertEqual(state['accepted_imu_count'], 0)
        self.assertEqual(state['time_s'], 10.005)
        self.assertEqual(state['epoch'], '123:1:0')
        self.advance(20, accel_mps2=[1, 0, 9.80665], gyro_rps=[0, 0, .2])
        state = self.runtime.snapshot()['estimate']
        self.assertEqual(state['accepted_imu_count'], 20)
        self.assertGreater(state['p_m'][0], .0049)
        self.assertGreater(state['q_wxyz'][3], .0099)

    def test_start_cannot_silently_restart_an_active_filter(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError, '已启动'):
            self.runtime.start(confirm_initial_pose=True)

    def test_complete_window_waits_for_latest_imu_and_two_eye_mapping(self):
        self.start()
        self.runtime.decoded(self.decoded(0), 0, 123)
        self.runtime.decoded(self.decoded(1), 1, 123)
        self.advance(100)  # Center arrived, but end of window has not.
        self.assertEqual(len(self.runtime.pending), 2)
        self.assertEqual(self.runtime.last_engine['accepted_bearing_count'], 0)
        self.advance(52)
        self.assertEqual(len(self.runtime.pending), 0)
        self.assertEqual(self.runtime.last_engine['accepted_bearing_count'], 4)
        self.assertEqual(self.runtime.last_engine['mode'], 'multiple_eyes_multiple_beacons')
        self.assertNotIn('bearing_future', self.runtime.last_engine['rejection_counts'])

    def test_saturated_batch_reaches_core_without_discarding_healthy_peer(self):
        self.start()
        for eye in (0, 1):
            self.runtime.decoded(self.decoded(eye), eye, 123)
        self.advance(153)
        clipped = self.decoded(0, 10.8)
        clipped.update(valid=False, reason='saturated', near_rail_fraction_abcd=[1, 0, 0, 0], ids=[])
        self.runtime.decoded(clipped, 0, 123)
        self.runtime.decoded(self.decoded(1, 10.8), 1, 123)
        self.advance(157)
        state = self.runtime.snapshot()['estimate']
        self.assertEqual(state['accepted_bearing_count'], 6)
        self.assertEqual(state['mode'], 'single_eye_multiple_beacons')
        self.assertFalse(state['prediction_only'])

    def test_optical_boot_mismatch_and_adapter_failure_do_not_kill_imu(self):
        self.start()
        self.runtime.decoded(self.decoded(), 0, 999)
        self.assertEqual(self.runtime.observation_result['reason'], 'optical_imu_boot_mismatch')
        with patch.object(self.runtime.adapter, 'from_decoded', side_effect=RuntimeError('bad optical input')):
            self.runtime.decoded(self.decoded(), 0, 123)
        self.assertEqual(self.runtime.observation_result['reason'], 'optical_adapter_error')
        self.advance(5)
        self.assertTrue(self.runtime.armed)
        self.assertEqual(self.runtime.last_engine['accepted_imu_count'], 5)

    def test_reset_stops_and_new_samples_never_reuse_old_pose(self):
        self.runtime.start_recording()
        self.start()
        self.runtime.ingest(self.batch([], reset=True, reset_reason='board_reboot'))
        self.assertFalse(self.runtime.armed)
        self.advance(5)
        self.assertFalse(self.runtime.armed)
        self.assertFalse(self.runtime.snapshot()['estimate']['valid'])
        self.runtime.stop_recording()
        events = [json.loads(line) for line in self.runtime.export().splitlines()]
        self.assertIn({'reason': 'board_reboot'}, [e['data'] for e in events if e['type'] == 'filter_stop'])
        with self.assertRaises(ValueError):
            self.runtime.start()

    def test_sequence_gap_requires_explicit_new_pose(self):
        self.start()
        self.sequence += 1
        self.advance()
        self.assertFalse(self.runtime.armed)
        self.assertIn('imu_sequence_gap', self.runtime.runtime_error)
        self.advance()
        self.assertFalse(self.runtime.armed)

    def test_time_gap_and_epoch_change_each_halt_filter(self):
        for changed in ({'time_s': 10.2}, {'epoch': '123:2:0'}):
            with self.subTest(changed=changed):
                self.runtime.stop_filter()
                self.runtime.start(confirm_initial_pose=True)
                self.advance()
                self.advance(**changed)
                self.assertFalse(self.runtime.armed)

    def test_healthy_empty_poll_keeps_filter_stale_or_not_ready_stops(self):
        self.start()
        self.runtime.ingest(self.batch([]))
        self.assertTrue(self.runtime.armed)
        self.runtime.last_received -= 1
        self.runtime.ingest(self.batch([]))
        self.assertFalse(self.runtime.armed)
        self.assertEqual(self.runtime.runtime_error, 'imu_stream_stale')
        self.advance()
        self.runtime.start(confirm_initial_pose=True)
        self.runtime.ingest(self.batch([], diagnostics={'fusion_ready': False}))
        self.assertFalse(self.runtime.armed)

    def test_invalid_or_saturated_sample_stops(self):
        for changes in ({'saturated': True}, {'valid': False}):
            with self.subTest(changes=changes):
                self.runtime.stop_filter()
                self.runtime.start(confirm_initial_pose=True)
                self.advance(**changes)
                self.assertFalse(self.runtime.armed)

    def test_record_requires_full_history_and_records_actual_anchor_before_samples(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError, '完整可重放历史'):
            self.runtime.start_recording()
        self.runtime.stop_filter()
        self.runtime.start_recording(5)
        self.runtime.start(confirm_initial_pose=True)
        self.advance(12, gyro_rps=[0, 0, .1])
        actual = copy.deepcopy(self.runtime.last_engine)
        self.runtime.stop_recording()
        payload = self.runtime.export()
        events = [json.loads(line) for line in payload.splitlines()]
        self.assertEqual(events[0]['data']['schema_version'], 2)
        anchor_index = next(i for i, e in enumerate(events) if e['type'] == 'filter_initialize')
        samples_index = next(i for i, e in enumerate(events) if e['type'] == 'imu_samples')
        self.assertLess(anchor_index, samples_index)
        anchor = events[anchor_index]['data']
        self.assertNotEqual(anchor['initial_state']['time_s'], self.cfg['initial_state']['time_s'])
        self.assertEqual(anchor['anchor_sequence'], events[samples_index]['data'][0]['sequence'])
        replay = InertialFusion(FusionConfig.from_dict(events[0]['data']['config']['fusion']))
        initial = anchor['initial_state']
        replay.initialize(**{key: initial[key] for key in
            ('time_s', 'epoch', 'p_m', 'v_mps', 'q_wxyz', 'bg_rps', 'ba_mps2', 'covariance_std')})
        for event in events[anchor_index+1:]:
            if event['type'] == 'imu_samples':
                for sample in event['data']:
                    self.assertTrue(replay.push_imu(sample)['accepted'])
        self.assertEqual(replay.snapshot()['q_wxyz'], actual['q_wxyz'])
        self.assertEqual(replay.snapshot()['covariance_std'], actual['covariance_std'])
        self.assertEqual(self.runtime.last_record['sha256'], hashlib.sha256(payload).hexdigest())
        summary = json.loads(Path(self.runtime.last_record['path']).with_name('summary.json').read_text('utf-8'))
        self.assertEqual(summary, self.runtime.last_record)

    def test_footer_disk_error_is_reported_without_none_close(self):
        self.runtime.start_recording()
        original = self.runtime.record_file
        self.addCleanup(original.close)
        self.runtime.record_file = SimpleNamespace(write=lambda text: (_ for _ in ()).throw(OSError('disk full')),
                                                  close=original.close)
        result = self.runtime.stop_recording()
        self.assertFalse(result['recording'])
        self.assertIn('recording_failed', result['error'])
        self.assertIsNone(result['last_record'])

    def test_manual_recording_keeps_writing_past_previous_timeout(self):
        self.runtime.start_recording()
        self.assertEqual(self.runtime.record_deadline, 0)
        with patch('fusion_runtime.time.monotonic', return_value=self.runtime.record_started+3600):
            state = self.runtime.snapshot()
        self.assertTrue(state['recording'])
        self.assertIsNone(state['record_remaining_s'])
        self.assertEqual(state['record_elapsed_s'], 3600)
        self.advance(20)
        with patch.object(Path, 'read_bytes', side_effect=AssertionError('Do not load a continuous recording into memory')):
            saved = self.runtime.stop_recording()
        self.assertFalse(saved['recording'])
        self.assertTrue(saved['last_record']['sha256'])
        self.assertGreater(saved['last_record']['counts'].get('imu_samples', 0), 0)

    def test_record_starts_with_full_led_phase_and_eye_adc_metadata(self):
        self.monitor.led = {'profile': 'two_codes', 'phase_start_us': 1234567,
                            'frequencies_hz': [8, 13], 'command_id': 7, 'active': True}
        self.monitor.eyes = {'board_boot_id': 123, 'nominal_avdd_v': 2.8,
                            'eyes': [{'address': 68, 'adc_config': {'osr': 64},
                                      'gain_generation': 0, 'feedback_resistance_ohm': 22000000}]}
        self.runtime.start_recording()
        self.runtime.stop_recording()
        events = [json.loads(line) for line in self.runtime.export().splitlines()]
        self.assertEqual(events[1]['type'], 'led_metadata')
        self.assertEqual(events[1]['data'], self.monitor.led)
        self.assertEqual(events[2]['type'], 'eye_metadata')
        self.assertEqual(events[2]['data'], self.monitor.eyes)

    def test_metadata_deduplicates_preserves_snapshots_and_records_changes(self):
        led = {'phase_start_us': 10, 'profile': {'frequencies': [8, 13]}}
        self.assertTrue(self.runtime.metadata('led_metadata', led))
        led['profile']['frequencies'][0] = 17
        self.assertEqual(self.runtime.hardware_metadata['led_metadata']['profile']['frequencies'], [8, 13])
        self.runtime.start_recording()
        self.assertTrue(self.runtime.metadata('led_metadata', led))
        self.assertFalse(self.runtime.metadata('led_metadata', copy.deepcopy(led)))
        self.assertTrue(self.runtime.metadata('eye_metadata', {'gain_generation': 1}))
        self.assertFalse(self.runtime.metadata('eye_metadata', {'gain_generation': 1}))
        with self.assertRaises(ValueError):
            self.runtime.metadata('arbitrary_event', {})
        self.runtime.stop_recording()
        events = [json.loads(line) for line in self.runtime.export().splitlines()]
        led_events = [event['data'] for event in events if event['type'] == 'led_metadata']
        self.assertEqual(len(led_events), 2)
        self.assertEqual(led_events[0]['profile']['frequencies'], [8, 13])
        self.assertEqual(led_events[1]['profile']['frequencies'], [17, 13])

    def test_metadata_capture_never_takes_monitor_lock_under_runtime_lock(self):
        runtime, original_lock = self.runtime, self.monitor.lock
        class LockOrderGuard:
            def __enter__(guard):
                if runtime.lock._is_owned():
                    raise AssertionError('inverse fusion -> monitor lock order')
                original_lock.acquire()
            def __exit__(guard, *_):
                original_lock.release()
        self.monitor.lock = LockOrderGuard()
        self.monitor.led, self.monitor.eyes = {'phase_start_us': 100}, {'adc_config': 10}
        self.runtime.start_recording()
        with self.monitor.lock:
            self.runtime.metadata('eye_metadata', {'adc_config': 20})
        self.runtime.stop_recording()

    def test_close_disk_error_is_reported(self):
        self.runtime.start_recording()
        original = self.runtime.record_file
        self.addCleanup(original.close)
        self.runtime.record_file = SimpleNamespace(write=original.write,
            close=lambda: (_ for _ in ()).throw(OSError('flush failed')))
        result = self.runtime.stop_recording()
        self.assertFalse(result['recording'])
        self.assertIn('flush failed', result['error'])
        self.assertIsNone(result['last_record'])


if __name__ == '__main__':
    unittest.main()
