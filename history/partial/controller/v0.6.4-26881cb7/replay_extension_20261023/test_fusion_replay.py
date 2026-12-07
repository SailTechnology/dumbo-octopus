"""Replay contract checks with synthetic fixtures, never physical accuracy."""
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

from fusion_observations import example_config
from fusion_replay import (RecordingError, STATE_FIELDS, config_digest,
                           quality_summary, read_recording, replay)


def fixture():
    config = example_config('moving_beacons', synthetic=True)
    digest = config_digest(config)
    epoch = 'synthetic_epoch'
    events = []

    def emit(kind, data, arrival=0.):
        events.append({'type': kind, 'host_monotonic_s': arrival, 'data': data})

    emit('header', {'schema_version': 2, 'config': config, 'config_hash': digest,
                    'replay_policy': 'record_before_filter_start'})
    emit('filter_start', {'config_hash': digest})
    emit('imu_metadata', {'supported': True, 'epoch': epoch, 'reset': False,
                         'diagnostics': {'fusion_ready': True}})
    emit('filter_initialize', {'config_hash': digest, 'confirmed_initial_pose': True,
        'anchor_sequence': 0, 'initial_state': {key: config['initial_state'][key] for key in STATE_FIELDS}})
    for sequence in range(51):
        timestamp = sequence*.01
        sample = {'time_s': timestamp, 'sequence': sequence, 'epoch': epoch,
                  'accel_mps2': [.02,0,9.80665], 'gyro_rps': [0,0,0],
                  'raw_accel_mps2': [.02,0,9.80665], 'raw_gyro_rps': [0,0,0],
                  'sensor_time_us': sequence*10000, 'dt_us': 10000,
                  'valid': True, 'timebase_ready': True, 'saturated': False}
        emit('imu_samples', [sample], timestamp)
        if sequence in (30, 50):
            observations = []
            for eye_id, eye in config['fusion']['eyes'].items():
                for beacon_id, beacon in config['fusion']['beacons'].items():
                    ray = [a+b-c for a,b,c in zip([0,0,2],beacon['position_body_m'],eye['p_world_m'])]
                    norm = math.sqrt(sum(x*x for x in ray))
                    observations.append({'eye_id':eye_id,'beacon_id':beacon_id,
                        'direction_eye':[x/norm for x in ray],'sigma_rad':.005,
                        'valid':True,'saturated':False,'calibrated':True,'gain_generation':0})
            emit('bearing_batch', {'time_s': timestamp-.1, 'epoch': epoch,
                'window_start_s': timestamp-.14,'window_end_s':timestamp-.06,
                'timing_uncertainty_s':.0025,'observations':observations}, timestamp)
    emit('filter_stop', {'reason':'test_stop'}, .5)
    emit('footer', {}, .5)
    return events


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.events = fixture()
        self.run_number = 0

    def tearDown(self):
        self.temp.cleanup()

    def source(self, events=None):
        path = self.root/f'input_{self.run_number}.jsonl'
        path.write_text(''.join(json.dumps(event)+'\n' for event in (events or self.events)), encoding='utf-8')
        return path

    def run_replay(self, events=None, **kwargs):
        self.run_number += 1
        path = self.source(events)
        output = self.root/f'out{self.run_number}'
        result = replay(path, output, **{'allow_synthetic':True, **kwargs})
        return result, output, path

    def test_runtime_format_variants_source_hash_and_delayed_replay(self):
        report, output, source = self.run_replay()
        self.assertEqual(report['status'], 'replayed')
        self.assertEqual(report['sourceSHA256'], hashlib.sha256(source.read_bytes()).hexdigest())
        variants = report['variants']
        self.assertEqual(variants['imu_only']['counts']['accepted_imu_count'],50)
        self.assertEqual(variants['imu_only']['counts']['accepted_bearing_count'],0)
        self.assertEqual(variants['imu_single_beacon']['counts']['accepted_bearing_count'],4)
        self.assertEqual(variants['imu_all_bearings']['counts']['accepted_bearing_count'],8)
        self.assertEqual(variants['imu_all_bearings']['counts']['delayed_replay_count'],2)
        for name in variants:
            with (output/(name+'.csv')).open(encoding='utf-8-sig') as file:
                rows = list(csv.DictReader(file))
            self.assertTrue(rows)
            self.assertEqual({r['provenance'] for r in rows},{'synthetic'})
            self.assertEqual({r['epoch'] for r in rows},{'synthetic_epoch'})
            self.assertEqual([int(r['event_line']) for r in rows], sorted(int(r['event_line']) for r in rows))
        self.assertIsNone(report['truth_score'])

    def test_legacy_low_rate_snapshot_rejected(self):
        path = self.root/'legacy.jsonl'
        path.write_text(json.dumps({'timestamp':123,'imu':{'yaw':.1}})+'\n',encoding='utf-8')
        with self.assertRaisesRegex(RecordingError,'legacy snapshots'):
            read_recording(path)
        events = copy.deepcopy(self.events)
        for event in events:
            if event['type'] == 'imu_samples':
                sample = event['data'][0]
                sample['time_s'] *= 25
                sample.pop('raw_accel_mps2')
        report, output, _ = self.run_replay(events)
        self.assertEqual(report['status'],'quality_only')
        self.assertTrue(report['quality']['low_rate_snapshot_detected'])
        self.assertFalse(list(output.glob('*.csv')))

    def test_raw_recording_without_calibration_has_no_fabricated_trajectory(self):
        events = copy.deepcopy(self.events)
        events[0]['data']['config'] = None
        events[0]['data']['config_hash'] = None
        events = [e for e in events if e['type'] not in ('filter_initialize','bearing_batch')]
        report, output, _ = self.run_replay(events)
        self.assertEqual(report['status'],'quality_only')
        self.assertIn('missing_measured_calibration',report['issues'])
        self.assertIn('missing_actual_initialization_anchor',report['issues'])
        self.assertEqual(report['quality']['imu_samples'],51)
        self.assertFalse(list(output.glob('*.csv')))

    def test_nominal_initial_state_is_never_used_without_actual_anchor(self):
        events = [e for e in self.events if e['type'] != 'filter_initialize']
        report, _, _ = self.run_replay(events)
        self.assertEqual(report['status'],'quality_only')
        self.assertIn('missing_actual_initialization_anchor',report['issues'])

    def test_synthetic_requires_opt_in_and_config_hash_must_match(self):
        report, _, _ = self.run_replay(allow_synthetic=False)
        self.assertEqual(report['status'],'quality_only')
        self.assertIn('synthetic_requires_explicit_allow_synthetic',report['issues'])
        events = copy.deepcopy(self.events)
        events[0]['data']['config']['description'] = 'Changed without recording hash'
        report, _, _ = self.run_replay(events)
        self.assertIn('config_hash_mismatch',report['issues'])

    def test_saturation_remains_invalid_and_peer_eye_survives(self):
        events = copy.deepcopy(self.events)
        for event in events:
            if event['type'] == 'bearing_batch':
                for obs in event['data']['observations']:
                    if obs['eye_id'] == 'eye0':
                        obs['saturated'] = True
        report, _, _ = self.run_replay(events)
        variant = report['variants']['imu_all_bearings']
        self.assertEqual(variant['counts']['accepted_bearing_count'],4)
        self.assertGreaterEqual(variant['rejection_counts'].get('saturated_or_unspecified',0),4)

    def test_reset_halts_all_variants_until_new_explicit_anchor(self):
        events = copy.deepcopy(self.events)
        position = next(i for i,e in enumerate(events) if e['type']=='imu_samples' and e['data'][0]['sequence']==20)
        events.insert(position, {'type':'imu_metadata','host_monotonic_s':.2,
            'data':{'supported':True,'reset':True,'reset_reason':'power_cycle','epoch':'new',
                    'diagnostics':{'fusion_ready':True}}})
        report, _, _ = self.run_replay(events)
        for variant in report['variants'].values():
            self.assertEqual(len(variant['segments']),1)
            self.assertEqual(variant['counts']['accepted_imu_count'],19)
            self.assertEqual(variant['segments'][0]['end_reason'],'stream_reset: power_cycle')
            self.assertEqual(variant['ignored_counts']['imu_without_anchor'],31)

    def test_sequence_loss_is_never_interpolated_or_auto_restarted(self):
        events = [e for e in self.events if not(e['type']=='imu_samples' and e['data'][0]['sequence']==20)]
        report, _, _ = self.run_replay(events)
        for variant in report['variants'].values():
            self.assertEqual(variant['counts']['accepted_imu_count'],19)
            self.assertEqual(variant['segments'][0]['end_reason'],'imu_sequence_gap')
        self.assertEqual(report['quality']['epochs']['synthetic_epoch']['sequence_gaps'],1)

    def test_anchor_wrong_epoch_or_sequence_cannot_initialize(self):
        events = copy.deepcopy(self.events)
        anchor = next(e['data'] for e in events if e['type']=='filter_initialize')
        anchor['initial_state']['epoch'] = 'wrong'
        report, _, _ = self.run_replay(events)
        self.assertEqual(report['status'],'quality_only')
        self.assertIn('no_valid_initialization_segment',report['issues'])
        self.assertEqual(report['variants']['imu_only']['output_rows'],0)

    def test_truth_only_scores_after_replay_without_changing_estimates(self):
        baseline, base_dir, _ = self.run_replay()
        truth = self.root/'truth.jsonl'
        truth.write_text(json.dumps({'type':'truth_header','data':{'independent':True,
            'frame':'configured_world','units':'m','source':'synthetic independent fixture'}})+'\n'+
            ''.join(json.dumps({'type':'truth','data':{'epoch':'synthetic_epoch','time_s':i*.01,
            'p_m':[999,0,2]}})+'\n' for i in range(51)),encoding='utf-8')
        scored, scored_dir, _ = self.run_replay(truth=truth)
        for name in baseline['variants']:
            self.assertEqual((base_dir/(name+'.csv')).read_bytes(),(scored_dir/(name+'.csv')).read_bytes())
        self.assertFalse(scored['truth_score']['truth_used_for_filter'])
        self.assertFalse(scored['truth_score']['alignment_fitted'])
        self.assertGreater(scored['truth_score']['metrics']['imu_all_bearings']['position_rmse_m'],998)

    def test_backward_arrival_clock_and_overwriting_evidence_refused(self):
        events = copy.deepcopy(self.events)
        events[-1]['host_monotonic_s'] = -1
        report, _, _ = self.run_replay(events)
        self.assertIn('arrival_order_corrupt',report['issues'])
        _, output, source = self.run_replay()
        with self.assertRaisesRegex(RecordingError,'not empty'):
            replay(source, output, allow_synthetic=True)

    def test_raw_decode_is_not_applied_twice(self):
        events = copy.deepcopy(self.events)
        events.insert(5,{'type':'optical_decode','host_monotonic_s':0.,'data':{'eye_id':0,
            'board_boot_id':'synthetic','decoded':{'valid':True,'reason':'ok'}}})
        events.insert(6,{'type':'eye_frame','host_monotonic_s':0.,'data':{'seq':1}})
        report, _, _ = self.run_replay(events)
        self.assertEqual(report['quality']['optical_decode_reasons'],{'ok':1})
        self.assertEqual(report['variants']['imu_all_bearings']['counts']['accepted_bearing_count'],8)

    def test_actual_runtime_recording_reproduces_live_core_estimates(self):
        from fusion_runtime import FusionRuntime
        from inertial_fusion import FusionConfig, InertialFusion
        monitor = SimpleNamespace(device_id='SYNTHETIC_FIXTURE', lock=threading.RLock(), led={}, eyes={})
        runtime = FusionRuntime(monitor, record_root=self.root/'runtime')
        config = self.events[0]['data']['config']
        runtime.configure(config)
        runtime.stream = {'supported':True,'diagnostics':{'fusion_ready':True}}
        runtime.last_received = time.monotonic()
        runtime.start_recording(5)
        # Synthetic config is deliberately blocked by the real start API. This
        # test injects a synthetic core solely to exercise the recorder itself.
        runtime.engine = InertialFusion(FusionConfig.from_dict(config['fusion']))
        runtime.armed = runtime.initializing = True
        runtime._record('filter_start', {'config_hash':runtime.config_hash})
        samples = [e['data'][0] for e in self.events if e['type']=='imu_samples']
        bearings = [e['data'] for e in self.events if e['type']=='bearing_batch']
        runtime.pending.append(bearings[0])
        runtime.ingest({'supported':True,'epoch':'synthetic_epoch','reset':False,
            'diagnostics':{'fusion_ready':True},'samples':samples[:31]})
        runtime.pending.append(bearings[1])
        runtime.ingest({'supported':True,'epoch':'synthetic_epoch','reset':False,
            'diagnostics':{'fusion_ready':True},'samples':samples[31:]})
        runtime.stop_filter()
        runtime.stop_recording()
        report = replay(runtime.record_path, self.root/'runtime_replay', allow_synthetic=True)
        consistency = report['variants']['imu_all_bearings']['recorded_estimate_consistency']
        self.assertEqual(consistency['checked'],2)
        self.assertEqual(consistency['mismatches'],0)
        self.assertLess(consistency['max_state_absolute_difference'],1e-12)


if __name__ == '__main__':
    unittest.main()
