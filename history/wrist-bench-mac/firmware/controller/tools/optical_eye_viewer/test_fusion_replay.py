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

from fusion_observations import example_config, synthetic_decoded
from fusion_replay import (RecordingError, STATE_FIELDS, config_digest,
                           quality_summary, read_recording, replay, availability_metrics, score_truth)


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

    def raw_inputs_and_later_calibration(self):
        config = example_config('moving_beacons',synthetic=True)
        events = [{'type':'header','host_monotonic_s':0.,'data':{'schema_version':2,'config':None,'config_hash':None}},
                  {'type':'imu_metadata','host_monotonic_s':0.,'data':{'supported':True,'epoch':'synthetic_epoch',
                   'boot_id':77,'reset':False,'diagnostics':{'fusion_ready':True,'timing_uncertainty_s':.0025}}}]
        sample_template = next(e['data'][0] for e in self.events if e['type']=='imu_samples')
        for sequence in range(161):
            timestamp = sequence*.01
            sample = {**sample_template,'sequence':sequence,'time_s':timestamp,'sensor_time_us':sequence*10000}
            events.append({'type':'imu_samples','host_monotonic_s':timestamp,'data':[sample]})
            if sequence in (80,160):
                for eye_id,eye in config['fusion']['eyes'].items():
                    decoded = synthetic_decoded(start_s=timestamp-.8)
                    entries = []
                    for index,(beacon_id,beacon) in enumerate(config['fusion']['beacons'].items()):
                        ray = [a+b-c for a,b,c in zip([0,0,2],beacon['position_body_m'],eye['p_world_m'])]
                        entry = synthetic_decoded(-ray[0]/ray[2]/.8,-ray[1]/ray[2]/.8)['ids'][index]
                        entries.append(entry)
                    decoded['ids'] = entries
                    events.append({'type':'optical_decode','host_monotonic_s':timestamp,
                        'data':{'eye_id':config['optical']['eyes'][eye_id]['hardware_eye_index'],
                                'board_boot_id':77,'decoded':decoded}})
        # This recorded factor belongs to an old/absent live calibration and
        # must never be double-applied by the later calibration path.
        events.append({'type':'bearing_batch','host_monotonic_s':1.6,'data':
                       next(e['data'] for e in self.events if e['type']=='bearing_batch')})
        events.append({'type':'footer','host_monotonic_s':1.6,'data':{}})
        source = self.source(events)
        config_file = self.root/'later_calibration.json'
        config_file.write_text(json.dumps(config),encoding='utf-8')
        state = {key:copy.deepcopy(config['initial_state'][key]) for key in STATE_FIELDS}
        state['time_s'] = .1
        anchor = {'schema_version':1,'independent':True,'source':'SYNTHETIC independently declared starting fixture',
                  'confirmed_initial_pose':True,'source_recording_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
                  'anchor_sequence':10,'initial_state':state}
        anchor_file = self.root/'independent_anchor.json'
        anchor_file.write_text(json.dumps(anchor),encoding='utf-8')
        return source,config_file,anchor_file

    def test_raw_record_then_later_calibration_and_explicit_anchor(self):
        source,config,anchor = self.raw_inputs_and_later_calibration()
        measured_later=json.loads(config.read_text())
        measured_later['initial_state']=None  # Its separate anchor supplies the complete state.
        config.write_text(json.dumps(measured_later),encoding='utf-8')
        report = replay(source,self.root/'re_adapted',config_path=config,anchor_path=anchor,allow_synthetic=True)
        self.assertEqual(report['status'],'replayed')
        self.assertEqual(report['variants']['imu_only']['counts']['accepted_imu_count'],150)
        self.assertEqual(report['variants']['imu_all_bearings']['counts']['accepted_bearing_count'],8)
        self.assertEqual(report['derived_input']['conversion_counts']['original_bearing_batch_ignored'],1)
        self.assertEqual(report['derived_input']['conversion_counts']['bearing_batches_applied'],4)
        self.assertTrue((self.root/'re_adapted'/'derived_config.json').exists())
        self.assertTrue((self.root/'re_adapted'/'derived_anchor.json').exists())
        self.assertEqual(report['variants']['imu_all_bearings']['recorded_estimate_consistency']['checked'],0)

    def test_later_calibration_replay_does_not_consume_trajectory_truth(self):
        source,config,anchor=self.raw_inputs_and_later_calibration()
        replay(source,self.root/'raw_without_truth',config_path=config,anchor_path=anchor,allow_synthetic=True)
        truth=self.root/'unrelated_truth.jsonl'
        truth.write_text(json.dumps({'type':'truth_header','data':{'independent':True,'frame':'configured_world',
            'units':'m','source':'SYNTHETIC deliberately different scoring trajectory'}})+'\n'+
            ''.join(json.dumps({'type':'truth','data':{'epoch':'synthetic_epoch','time_s':i*.01,
            'p_m':[1000,0,0],'v_mps':[2000,0,0],'q_wxyz':[0,0,0,1]}})+'\n' for i in range(161)),encoding='utf-8')
        scored=replay(source,self.root/'raw_with_truth',config_path=config,anchor_path=anchor,allow_synthetic=True,truth=truth)
        for name in scored['variants']:
            self.assertEqual((self.root/'raw_with_truth'/(name+'.csv')).read_bytes(),
                             (self.root/'raw_without_truth'/(name+'.csv')).read_bytes())
        self.assertGreater(scored['truth_score']['metrics']['imu_all_bearings']['position_rmse_m'],999)

    def test_raw_path_refuses_implicit_velocity_wrong_record_or_missing_boot(self):
        source,config,anchor_file = self.raw_inputs_and_later_calibration()
        original = json.loads(anchor_file.read_text())
        for index,mutation in enumerate(('missing_velocity','wrong_hash','wrong_epoch','unconfirmed')):
            anchor = copy.deepcopy(original)
            if mutation=='missing_velocity': anchor['initial_state'].pop('v_mps')
            if mutation=='wrong_hash': anchor['source_recording_sha256']='wrong'
            if mutation=='wrong_epoch': anchor['initial_state']['epoch']='wrong'
            if mutation=='unconfirmed': anchor['confirmed_initial_pose']=False
            anchor_file.write_text(json.dumps(anchor),encoding='utf-8')
            with self.assertRaises(RecordingError):
                replay(source,self.root/f'refused{index}',config_path=config,anchor_path=anchor_file,allow_synthetic=True)
        anchor_file.write_text(json.dumps(original),encoding='utf-8')
        events = [json.loads(line) for line in source.read_text().splitlines()]
        for event in events:
            if event['type']=='optical_decode':event['data']['board_boot_id']=88
        source.write_text(''.join(json.dumps(e)+'\n' for e in events),encoding='utf-8')
        original['source_recording_sha256']=hashlib.sha256(source.read_bytes()).hexdigest()
        anchor_file.write_text(json.dumps(original),encoding='utf-8')
        result = replay(source,self.root/'wrong_boot',config_path=config,anchor_path=anchor_file,allow_synthetic=True)
        self.assertEqual(result['variants']['imu_all_bearings']['counts']['accepted_bearing_count'],0)
        self.assertEqual(result['derived_input']['conversion_counts']['optical_imu_boot_mismatch_or_missing'],4)

    def test_two_beacons_is_distinct_from_all_and_eye_subset_is_explicit(self):
        events = copy.deepcopy(self.events)
        config = events[0]['data']['config']
        config['fusion']['beacons']['beacon3']={'position_body_m':[0,.15,.1]}
        config['optical']['decoder']['frequencies_hz'].append(19.)
        for eye in config['optical']['eyes'].values():eye['id_mapping']['3']='beacon3'
        digest = config_digest(config)
        for event in events:
            if event['type'] in ('header','filter_start','filter_initialize'):event['data']['config_hash']=digest
            if event['type']=='bearing_batch':
                for eye_id,eye in config['fusion']['eyes'].items():
                    ray=[a+b-c for a,b,c in zip([0,0,2],[0,.15,.1],eye['p_world_m'])]
                    norm=math.sqrt(sum(v*v for v in ray))
                    event['data']['observations'].append({'eye_id':eye_id,'beacon_id':'beacon3',
                        'direction_eye':[v/norm for v in ray],'sigma_rad':.005,'valid':True,
                        'calibrated':True,'saturated':False,'gain_generation':0})
        result,_,_=self.run_replay(events)
        self.assertEqual(result['variants']['imu_single_beacon']['counts']['accepted_bearing_count'],4)
        self.assertEqual(result['variants']['imu_two_beacons']['counts']['accepted_bearing_count'],8)
        self.assertEqual(result['variants']['imu_all_bearings']['counts']['accepted_bearing_count'],12)
        subset,_,_=self.run_replay(events,eye_ids=['eye1'],beacon_ids=['beacon2','beacon3'])
        self.assertEqual(subset['variants']['imu_all_bearings']['counts']['accepted_bearing_count'],4)
        self.assertEqual(subset['variants']['imu_single_beacon']['selected_beacon_ids'],['beacon2'])
        one,_,_=self.run_replay(events,beacon_ids=['beacon3'])
        self.assertEqual(one['variants']['imu_two_beacons']['status'],'missing')

    def test_full_metrics_and_loss_recovery_use_declared_truth_only(self):
        rows=[]
        truth=self.root/'metric_truth.jsonl'
        entries=[{'type':'truth_header','data':{'independent':True,'frame':'configured_world','units':'m','source':'analytic test truth'}}]
        for i in range(11):
            timestamp=i*.1
            prediction=2 <= i < 5
            rows.append({'segment':1,'epoch':'synthetic_epoch','time_s':timestamp,'p_x_m':timestamp+.1,
                'p_y_m':-.2,'p_z_m':2.3,'v_x_mps':1.4,'v_y_mps':0.,'v_z_mps':0.,
                'sigma_x_m':.05,'sigma_y_m':.2,'sigma_z_m':.1,'prediction_only':prediction,
                'mode':'imu_prediction' if prediction else 'multiple_eyes_same_beacon'})
            entries.append({'type':'truth','data':{'time_s':timestamp,'epoch':'synthetic_epoch','p_m':[timestamp,0.,2.],
                                                  'v_mps':[1.,0.,0.],'q_wxyz':[1.,0.,0.,0.]}})
        truth.write_text(''.join(json.dumps(e)+'\n' for e in entries),encoding='utf-8')
        availability=availability_metrics(rows,[])
        self.assertAlmostEqual(availability['optical_assisted_time_ratio'],.7)
        self.assertAlmostEqual(availability['longest_observed_loss_s'],.3)
        self.assertEqual(availability['reacquisition_count'],1)
        score=score_truth(truth,{'test':rows},config=example_config('moving_beacons',synthetic=True),
            reference_eye_id='eye0',reference_beacon_id='beacon1',recovery_tolerance_m=.5,recovery_hold_s=.2)['metrics']['test']
        for actual,expected in zip(score['position_error_m']['axis_rmse'],[.1,.2,.3]):self.assertAlmostEqual(actual,expected)
        self.assertAlmostEqual(score['velocity_error_mps']['norm_rmse'],.4)
        self.assertEqual(score['position_95pct_interval_coverage']['axis_coverage_fraction'],[0.,1.,0.])
        los=score['line_of_sight_error_m']
        self.assertEqual(los['status'],'available')
        self.assertAlmostEqual(los['along_rmse']**2+los['transverse_rmse']**2,score['position_rmse_m']**2)
        self.assertEqual(score['recovery']['episodes'][0]['stabilization_status'],'demonstrated')
        self.assertAlmostEqual(score['recovery']['episodes'][0]['stabilization_time_s'],.2)
        self.assertEqual(score['first_30s_per_segment']['status'],'partial')

    def test_missing_velocity_attitude_or_losses_are_marked_missing_not_zero(self):
        truth=self.root/'position_only_truth.jsonl'
        truth.write_text(json.dumps({'type':'truth_header','data':{'independent':True,'frame':'configured_world','units':'m','source':'position-only instrument'}})+'\n'+
            ''.join(json.dumps({'type':'truth','data':{'epoch':'synthetic_epoch','time_s':i*.01,'p_m':[0,0,2]}})+'\n' for i in range(51)),encoding='utf-8')
        result,_,_=self.run_replay(truth=truth)
        metrics=result['truth_score']['metrics']['imu_all_bearings']
        self.assertEqual(metrics['velocity_error_mps']['status'],'missing')
        self.assertIsNone(metrics['velocity_error_mps']['norm_rmse'])
        self.assertEqual(metrics['line_of_sight_error_m']['status'],'missing')
        self.assertEqual(metrics['recovery']['status'],'missing')
        self.assertIsNone(result['variants']['imu_all_bearings']['availability']['longest_observed_loss_s'])


if __name__ == '__main__':
    unittest.main()
