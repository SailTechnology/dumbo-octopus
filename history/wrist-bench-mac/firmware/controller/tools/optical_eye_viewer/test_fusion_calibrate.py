"""Calibration CLI checks; all numeric fixtures here are synthetic."""
import copy
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from contextlib import redirect_stdout, redirect_stderr

from fusion_calibrate import apply_calibration, fit_calibration, main, synthetic_example, template
from fusion_observations import ConfigurationError, example_config, load_config


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.data = synthetic_example()

    def test_independent_fit_reports_residuals_domain_and_coverage(self):
        result = fit_calibration(self.data)
        self.assertEqual(result['provenance'],'synthetic')
        self.assertFalse(result['report']['formal_fusion_ready'])
        self.assertEqual(result['report']['training']['count'],9)
        self.assertEqual(result['report']['holdout']['count'],8)
        self.assertLess(result['report']['holdout']['max_error_deg'],1e-5)
        self.assertAlmostEqual(result['report']['holdout_to_training_uv_area_ratio'],1.44/1.96)
        self.assertEqual(result['direction_model']['valid_domain']['uv_polygon'],[[-.6,-.6],[.6,-.6],[.6,.6],[-.6,.6]])

    def test_missing_holdout_and_reused_measurements_rejected(self):
        del self.data['holdout']
        with self.assertRaisesRegex(ConfigurationError,'holdout'):
            fit_calibration(self.data)
        self.data = synthetic_example()
        self.data['holdout'][0]['recording_id'] = 'synthetic_training'
        with self.assertRaisesRegex(ConfigurationError,'recording_id'):
            fit_calibration(self.data)
        self.data = synthetic_example()
        self.data['holdout'][0]['sample_id'] = self.data['training'][0]['sample_id']
        with self.assertRaisesRegex(ConfigurationError,'unique and disjoint'):
            fit_calibration(self.data)

    def test_degenerate_training_or_holdout_rejected(self):
        for split in ('training','holdout'):
            with self.subTest(split=split):
                data = synthetic_example()
                for i,sample in enumerate(data[split]):
                    sample.update(u=-.6+.1*i,v=0,direction_eye=[.1,0,1])
                with self.assertRaises(ConfigurationError):
                    fit_calibration(data)

    def test_unverified_template_is_not_fittable(self):
        with self.assertRaisesRegex(ConfigurationError,'finite number'):
            fit_calibration(template())

    def test_provenance_cannot_be_implicitly_promoted(self):
        data = copy.deepcopy(self.data)
        data['provenance'] = 'measured'
        with self.assertRaisesRegex(ConfigurationError,'independently measured'):
            fit_calibration(data)
        result = fit_calibration(self.data)
        measured_declared_fixture = example_config(synthetic=True)
        measured_declared_fixture['provenance'] = 'measured'
        with self.assertRaisesRegex(ConfigurationError,'provenance mismatch'):
            apply_calibration(result,measured_declared_fixture)

    def test_eye_gain_and_saturation_checked_per_sample(self):
        for key,value in [('eye_id','eye1'),('gain_generation',9),('gain_signature','other'),('saturated',True),('valid',False)]:
            with self.subTest(key=key):
                data = copy.deepcopy(self.data)
                data['holdout'][0][key] = value
                with self.assertRaises(ConfigurationError):
                    fit_calibration(data)

    def test_measured_position_and_plane_angle_conversions_agree(self):
        bundle = fit_calibration(self.data)
        for split in ('training','holdout'):
            for i,sample in enumerate(self.data[split]):
                ray = sample.pop('direction_eye')
                if i % 2:
                    sample['source_position_eye_m'] = [x*.5 for x in ray]
                else:
                    sample['angles_deg'] = [math.degrees(math.atan2(ray[0],ray[2])),math.degrees(math.atan2(ray[1],ray[2]))]
        converted = fit_calibration(self.data)
        for a,b in zip(bundle['direction_model']['coefficients'],converted['direction_model']['coefficients']):
            for x,y in zip(a,b):
                self.assertAlmostEqual(x,y)

    def test_bad_reference_and_excess_holdout_error_rejected(self):
        self.data['holdout'][0]['direction_eye'] = [.5,.5,1]
        with self.assertRaisesRegex(ConfigurationError,'holdout'):
            fit_calibration(self.data)
        self.data = synthetic_example()
        self.data['reference']['independent_of_optical'] = False
        with self.assertRaisesRegex(ConfigurationError,'independent_of_optical'):
            fit_calibration(self.data)

    def test_dead_zone_cannot_be_silently_disabled(self):
        self.data['settings']['dead_zone_radius_uv'] = 0
        with self.assertRaisesRegex(ConfigurationError,'center_sensitivity_verified'):
            fit_calibration(self.data)
        self.data['center_sensitivity_verified'] = True
        self.assertEqual(fit_calibration(self.data)['direction_model']['valid_domain']['dead_zone_radius_uv'],0)

    def test_reference_uncertainty_is_not_silently_lost_on_install(self):
        self.data['reference']['uncertainty_deg'] = 1.0
        bundle = fit_calibration(self.data)
        updated = apply_calibration(bundle,example_config(synthetic=True))
        self.assertAlmostEqual(updated['optical']['eyes']['eye0']['gates']['sigma_floor_rad'],math.radians(1.0))
        self.data['reference']['uncertainty_deg'] = 3.0
        with self.assertRaisesRegex(ConfigurationError,'reference uncertainty exceeds'):
            fit_calibration(self.data)

    def test_apply_validates_output_and_does_not_change_other_geometry(self):
        bundle = fit_calibration(self.data)
        config = example_config(synthetic=True)
        before = copy.deepcopy(config)
        config['initial_state'] = None  # Still unknown; applying a model must preserve this.
        before['initial_state'] = None
        config['fusion']['eyes']['eye0'].update(calibrated=False,p_world_m=None,q_world_eye_wxyz=None)
        before['fusion']['eyes']['eye0'].update(calibrated=False,p_world_m=None,q_world_eye_wxyz=None)
        updated = apply_calibration(bundle,config)
        self.assertEqual(config,before)
        self.assertEqual(updated['fusion'],before['fusion'])
        self.assertIsNone(updated['initial_state'])
        self.assertIsNone(updated['fusion']['eyes']['eye0']['p_world_m'])
        self.assertEqual(load_config(updated),updated)
        self.assertEqual(updated['optical']['eyes']['eye0']['direction_model'],bundle['direction_model'])
        with self.assertRaises(ConfigurationError):
            load_config(updated,require_calibrated=True)

    def test_unconfigured_geometry_cannot_be_filled_by_direction_fit(self):
        original = example_config()
        before = copy.deepcopy(original)
        with self.assertRaisesRegex(ConfigurationError,'complete measured geometry first'):
            apply_calibration(fit_calibration(self.data),original)
        self.assertEqual(original,before)

    def test_cli_end_to_end_preserves_pending_config_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as directory, redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            root = Path(directory)
            input_path, output_path, base_path = root/'input.json', root/'fit.json', root/'base.json'
            self.assertEqual(main(['demo','--output',str(input_path)]),0)
            base = example_config()
            base_path.write_text(json.dumps(base),encoding='utf-8')
            self.assertEqual(main(['fit',str(input_path),'--output',str(output_path),'--config',str(base_path)]),0)
            result = json.loads(output_path.read_text(encoding='utf-8'))
            self.assertEqual(result['installation']['status'],'pending')
            self.assertEqual(result['base_config'],base)
            self.assertEqual(load_config(result['base_config']),base)
            self.assertEqual(len(result['input_file_sha256']),64)
            saved = output_path.read_bytes()
            self.assertEqual(main(['fit',str(input_path),'--output',str(output_path)]),2)
            self.assertEqual(output_path.read_bytes(),saved)
            base_path.write_text(json.dumps(example_config(synthetic=True)),encoding='utf-8')
            updated_path = root/'updated.json'
            self.assertEqual(main(['apply',str(output_path),'--config',str(base_path),'--output',str(updated_path)]),0)
            self.assertEqual(load_config(updated_path)['provenance'],'synthetic')


if __name__ == '__main__':
    unittest.main()
