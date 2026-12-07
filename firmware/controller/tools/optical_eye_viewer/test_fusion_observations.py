"""Host checks of bearing semantics, partial visibility, calibration and gates.

The numerical fixture is synthetic. These tests do not establish field
calibration, sensor accuracy, analog dynamic range, or hardware timing.
"""
import copy
import math
import unittest
from pathlib import Path

from fusion_observations import (BearingAdapter, ConfigurationError, example_config,
    fit_affine_direction, load_config, merge_batches, synthetic_decoded)


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.config = example_config('moving_beacons', synthetic=True)
        self.adapter = BearingAdapter(self.config)

    def convert(self, decoded=None, eye='eye0', **kwargs):
        return self.adapter.from_decoded(decoded or synthetic_decoded(),eye,'boot-session',**kwargs)

    def test_direct_unit_bearing_no_pseudo_xyz(self):
        decoded = synthetic_decoded(.25,-.1,start_s=123.0)
        decoded['xyz_mm'] = [999,999,999]
        result = self.convert(decoded)
        self.assertTrue(result['valid'])
        self.assertAlmostEqual(result['time_s'],123.375)
        expected = [-.2,.08,1]
        length = math.sqrt(sum(x*x for x in expected))
        for value,target in zip(result['observations'][0]['direction_eye'],expected):
            self.assertAlmostEqual(value,target/length)
        self.assertNotIn('xyz_mm',result)
        self.assertNotIn('position_m',result['observations'][0])
        self.assertGreater(result['observations'][0]['sigma_rad'],.02)

    def test_missing_id_keeps_other_bearing_and_does_not_mutate_input(self):
        decoded = synthetic_decoded()
        decoded['ids'] = decoded['ids'][:1]
        before = copy.deepcopy(decoded)
        result = self.convert(decoded)
        self.assertEqual(decoded,before)
        self.assertEqual([o['valid'] for o in result['observations']],[True,False])
        self.assertEqual(result['observations'][1]['reason'],'not_detected')

    def test_saturated_eye_does_not_discard_other_eye(self):
        good = self.convert()
        clipped = synthetic_decoded()
        clipped.update(valid=False,reason='saturated',near_rail_fraction_abcd=[0,.01,0,0],ids=[])
        bad = self.convert(clipped,eye='eye1')
        combined = merge_batches([good,bad])
        self.assertTrue(combined['valid'])
        self.assertEqual(sum(o['valid'] for o in combined['observations']),2)
        self.assertEqual(sum(o['saturated'] for o in combined['observations']),2)

    def test_saturation_prevents_use_even_if_decoder_claims_valid(self):
        decoded = synthetic_decoded()
        decoded['near_rail_fraction_abcd'][3] = .001
        self.assertEqual(self.convert(decoded)['reason'],'saturated')

    def test_explicit_id_saturation_preserves_other_id(self):
        decoded = synthetic_decoded()
        decoded['ids'][0]['saturated'] = True
        result = self.convert(decoded)
        self.assertFalse(result['observations'][0]['valid'])
        self.assertTrue(result['observations'][0]['saturated'])
        self.assertTrue(result['observations'][1]['valid'])

    def test_unknown_or_duplicate_id_is_never_associated_by_order(self):
        decoded = synthetic_decoded()
        decoded['ids'][0]['id'] = 99
        result = self.convert(decoded)
        self.assertEqual(result['observations'][0]['reason'],'unknown_id')
        self.assertTrue(result['observations'][1]['valid'])
        decoded = synthetic_decoded()
        decoded['ids'].append(copy.deepcopy(decoded['ids'][0]))
        result = self.convert(decoded)
        self.assertEqual([o['reason'] for o in result['observations']],['duplicate_id','ok','duplicate_id'])

    def test_id_frequency_mismatch_and_explicit_occlusion(self):
        decoded = synthetic_decoded()
        decoded['ids'][0]['frequency_hz'] = 13.0
        decoded['ids'][1]['occluded'] = True
        result = self.convert(decoded)
        self.assertEqual([o['reason'] for o in result['observations']],['id_frequency_mismatch','occluded'])

    def test_quadrant_mapping_consistency(self):
        decoded = synthetic_decoded()
        decoded['ids'][0]['u'] *= -1
        result = self.convert(decoded)
        self.assertEqual(result['observations'][0]['reason'],'quadrant_mapping_inconsistent')
        self.assertTrue(result['observations'][1]['valid'])

    def test_dead_zone_and_domain_exclusion(self):
        centered = self.convert(synthetic_decoded(.01,.01))
        self.assertEqual(centered['observations'][0]['reason'],'center_ambiguous')
        outside = self.convert(synthetic_decoded(.81,.01))
        self.assertEqual(outside['observations'][0]['reason'],'outside_calibration_domain')

    def test_oblique_direction_limit(self):
        config = copy.deepcopy(self.config)
        config['optical']['eyes']['eye0']['direction_model']['valid_domain']['max_incidence_deg'] = 5
        result = BearingAdapter(config).from_decoded(synthetic_decoded(),'eye0','epoch')
        self.assertEqual(result['observations'][0]['reason'],'incidence_outside_calibration')

    def test_noise_intensity_and_edge_checks(self):
        decoded = synthetic_decoded()
        decoded['ids'][0]['sum_amplitude_v'] = 1e-6
        decoded['ids'][1]['amplitude_to_uncertainty'] = 2
        self.assertEqual([o['reason'] for o in self.convert(decoded)['observations']],['signal_weak','snr_low'])
        decoded = synthetic_decoded()
        decoded['residual_rms_abcd_v'][2] = .051
        self.assertEqual(self.convert(decoded)['reason'],'noise_high')
        edge = self.convert(synthetic_decoded(.96,.01))
        self.assertEqual(edge['observations'][0]['reason'],'edge_low_signal')

    def test_missing_noise_and_saturation_metadata_are_not_assumed_clean(self):
        decoded = synthetic_decoded()
        del decoded['near_rail_fraction_abcd']
        self.assertEqual(self.convert(decoded)['reason'],'saturation_status_unknown')
        decoded = synthetic_decoded()
        del decoded['residual_rms_abcd_v']
        self.assertEqual(self.convert(decoded)['reason'],'noise_status_unknown')

    def test_gain_generation_mixed_unknown_and_fixed(self):
        fixed = self.convert()
        self.assertEqual(fixed['observations'][0]['gain_generation'],0)
        self.assertEqual(self.convert(gain_generation=1)['reason'],'gain_uncalibrated')
        decoded = synthetic_decoded()
        decoded['gain_generations'] = [0,1]
        self.assertEqual(self.convert(decoded)['reason'],'gain_mixed')
        config = copy.deepcopy(self.config)
        config['optical']['eyes']['eye0']['gain']['mode'] = 'reported'
        result = BearingAdapter(config).from_decoded(synthetic_decoded(),'eye0','epoch')
        self.assertEqual(result['reason'],'gain_unknown')

    def test_explicit_calibration_for_new_gain_can_update(self):
        config = copy.deepcopy(self.config)
        eye = config['optical']['eyes']['eye0']
        eye['gain']['mode'] = 'reported'
        model = copy.deepcopy(eye['direction_model'])
        model.update(gain_generation=1,gain_signature='Rf=220k;Cf=4.7nF',calibration_id='synthetic_gain1')
        eye['direction_models'] = {'1':model}
        adapter = BearingAdapter(config)
        result = adapter.from_decoded(synthetic_decoded(),'eye0','epoch',gain_generation=1)
        self.assertTrue(result['valid'])
        self.assertEqual(result['observations'][0]['calibration_id'],'synthetic_gain1')

    def test_window_time_uses_no_host_fallback(self):
        decoded = synthetic_decoded()
        del decoded['measurement_time_us']
        result = self.convert(decoded)
        self.assertFalse(result['valid'])
        self.assertIsNone(result['time_s'])
        decoded = synthetic_decoded()
        decoded['measurement_time_us'] += 50000
        self.assertEqual(self.convert(decoded)['reason'],'invalid_window_center')
        decoded = synthetic_decoded()
        decoded['epoch'] = 'other-boot'
        self.assertEqual(self.convert(decoded)['reason'],'epoch_mismatch')

    def test_merge_rejects_hidden_delay_or_duplicate(self):
        first = self.convert()
        delayed = self.convert(synthetic_decoded(start_s=.01),eye='eye1')
        with self.assertRaisesRegex(ValueError,'different observation times'):
            merge_batches([first,delayed])
        with self.assertRaisesRegex(ValueError,'duplicate'):
            merge_batches([first,first])

    def test_nominal_model_remains_demo_even_with_bearing(self):
        config = example_config()
        result = BearingAdapter(config).from_decoded(synthetic_decoded(),'eye0','epoch')
        self.assertFalse(result['valid'])
        self.assertTrue(result['observations'][0]['candidate_valid'])
        self.assertEqual(result['observations'][0]['reason'],'uncalibrated_direction')
        self.assertFalse(result['observations'][0]['calibrated'])

    def test_configured_beacons_supports_three_or_more_ids(self):
        config = copy.deepcopy(self.config)
        config['optical']['decoder'].update(source='configured_beacons',frequencies_hz=[8,13,17])
        config['fusion']['beacons']['beacon3'] = {'position_body_m':[0,.1,0]}
        for eye in config['optical']['eyes'].values():
            eye['id_mapping']['3'] = 'beacon3'
        decoded = synthetic_decoded()
        third = copy.deepcopy(decoded['ids'][0])
        third.update(id=3,frequency_hz=17)
        decoded['ids'].append(third)
        result = BearingAdapter(config).from_decoded(decoded,'eye0','epoch')
        self.assertEqual(sum(o['valid'] for o in result['observations']),3)


class ConfigurationTests(unittest.TestCase):
    def test_both_topologies_have_no_invented_field_geometry(self):
        for mode in ('moving_eyes','moving_beacons'):
            config = example_config(mode)
            self.assertIsNone(config['initial_state'])
            self.assertFalse(config['fusion']['eyes']['eye0']['calibrated'])
            with self.assertRaisesRegex(ConfigurationError,'formal fusion'):
                load_config(config,require_calibrated=True)

    def test_explicit_measured_config_can_run(self):
        config = example_config('moving_eyes',synthetic=True)
        config['provenance'] = 'measured'
        config['description'] = 'Unit-test fixture, not a measured field result.'
        checked = load_config(config,require_calibrated=True)
        self.assertEqual(checked['fusion']['mode'],'moving_eyes')

    def test_rejects_nonunit_extrinsics_or_unknown_config_fields(self):
        config = example_config(synthetic=True)
        config['fusion']['eyes']['eye0']['q_world_eye_wxyz'] = [2,0,0,0]
        with self.assertRaisesRegex(ConfigurationError,'unit wxyz'):
            load_config(config)
        config = example_config(synthetic=True)
        config['fusion']['noize'] = {}
        with self.assertRaisesRegex(ConfigurationError,'unknown fields'):
            load_config(config)

    def test_rejects_same_validation_data_unknown_id_and_nan(self):
        config = example_config(synthetic=True)
        validation = config['optical']['eyes']['eye0']['direction_model']['validation']
        validation['validation_dataset_id'] = validation['fit_dataset_id']
        with self.assertRaisesRegex(ConfigurationError,'must differ'):
            load_config(config)
        config = example_config(synthetic=True)
        config['optical']['eyes']['eye0']['id_mapping']['1'] = 'unknown'
        with self.assertRaisesRegex(ConfigurationError,'unknown beacon'):
            load_config(config)
        config = example_config(synthetic=True)
        config['fusion']['gravity_world_mps2'][0] = math.nan
        with self.assertRaises(ConfigurationError):
            load_config(config)

    def test_rejects_wrong_units_gain_and_invalid_acceptance(self):
        config = example_config(synthetic=True)
        config['fusion']['gravity_world_mps2'] = [0,0,-1]
        with self.assertRaisesRegex(ConfigurationError,'wrong units'):
            load_config(config)
        config = example_config(synthetic=True)
        config['optical']['eyes']['eye0']['gain']['generation'] = 1
        with self.assertRaisesRegex(ConfigurationError,'hardware gain disagree'):
            load_config(config)
        config = example_config(synthetic=True)
        config['optical']['eyes']['eye0']['direction_model']['validation']['rms_error_deg'] = 3
        with self.assertRaises(ConfigurationError):
            load_config(config)

    def test_valid_domain_cannot_exceed_independent_validation_coverage(self):
        config = example_config(synthetic=True)
        model = config['optical']['eyes']['eye0']['direction_model']
        model['validation']['coverage_uv_polygon'] = [[-.2,-.2],[.2,-.2],[.2,.2],[-.2,.2]]
        with self.assertRaisesRegex(ConfigurationError,'exceeds independent validation'):
            load_config(config)

    def test_example_file_is_loadable(self):
        path = Path(__file__).with_name('fusion_config.example.json')
        self.assertEqual(load_config(path)['provenance'],'unconfigured')


class CalibrationTests(unittest.TestCase):
    @staticmethod
    def sample(identifier,u,v,error=0):
        ray = [-.7*u+.12*v+.03+error,.08*u-.6*v-.01,1]
        length = math.sqrt(sum(x*x for x in ray))
        return {'sample_id':identifier,'u':u,'v':v,'direction_eye':[x/length for x in ray]}

    def records(self):
        training = [self.sample(f't{i}',u,v) for i,(u,v) in enumerate(
            [(-.7,-.6),(.7,-.6),(.7,.6),(-.7,.6),(.3,.2),(-.3,-.2),(.4,-.3),(-.4,.3)])]
        holdout = [self.sample(f'h{i}',u,v) for i,(u,v) in enumerate(
            [(-.6,-.5),(.6,-.5),(.6,.5),(-.6,.5),(.2,-.2),(-.2,.2)])]
        return training,holdout

    def fit(self,train,hold):
        return fit_affine_direction(train,hold,calibration_id='unit-test-cal',
            fit_dataset_id='training',validation_dataset_id='independent-holdout',
            gain_signature='unit-test-fixed')

    def test_fit_recovers_known_affine_and_independent_holdout(self):
        model = self.fit(*self.records())
        for row,truth in zip(model['coefficients'],[[-.7,.12,.03],[.08,-.6,-.01]]):
            for value,target in zip(row,truth):
                self.assertAlmostEqual(value,target,places=10)
        self.assertLess(model['validation']['rms_error_deg'],1e-5)
        self.assertEqual(max(p[0] for p in model['valid_domain']['uv_polygon']),.6)

    def test_bad_holdout_and_reused_samples_cannot_be_certified(self):
        training,holdout = self.records()
        holdout[0] = self.sample('h0',-.6,-.5,error=.5)
        with self.assertRaisesRegex(ConfigurationError,'holdout'):
            self.fit(training,holdout)
        training,holdout = self.records()
        holdout[0]['sample_id'] = training[0]['sample_id']
        with self.assertRaisesRegex(ConfigurationError,'disjoint'):
            self.fit(training,holdout)

    def test_collinear_training_and_extrapolated_validation_are_rejected(self):
        training,holdout = self.records()
        training = [self.sample(f't{i}',i/10,i/10) for i in range(6)]
        with self.assertRaisesRegex(ConfigurationError,'collinear'):
            self.fit(training,holdout)
        training,holdout = self.records()
        holdout[0] = self.sample('h0',.9,.1)
        with self.assertRaisesRegex(ConfigurationError,'outside'):
            self.fit(training,holdout)


if __name__ == '__main__':
    unittest.main()
