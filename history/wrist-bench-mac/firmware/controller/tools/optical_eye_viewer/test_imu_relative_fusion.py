"""Known-start / IMU-relative regression tests; synthetic, no hardware access."""
import copy
import math
import unittest
from types import SimpleNamespace

import numpy as np

from inertial_fusion import FusionConfig, InertialFusion, quaternion_exp
from fusion_observations import BearingAdapter, ConfigurationError, example_config, load_config, synthetic_decoded
from fusion_runtime import FusionRuntime
from test_inertial_fusion import config_dict, make_filter, imu, observation, batch


class ImuRelativeTests(unittest.TestCase):
    def test_optical_position_updates_preserve_imu_attitude_bias_and_uncertainty(self):
        cfg = config_dict(attitude_mode='imu_relative', max_bearing_residual_rad=math.radians(20))
        aided, unaided = [InertialFusion(FusionConfig.from_dict(cfg)) for _ in range(2)]
        initial = dict(time_s=0.,p_m=[.08,-.04,.02],v_mps=[0.,0.,0.],
            q_wxyz=quaternion_exp([0.,0.,.3]),bg_rps=[.002,-.003,.001],ba_mps2=[0.,0.,0.],
            covariance_std=[.2]*3+[.1]*3+[.03]*3+[.01]*3+[.05]*3,epoch='test')
        for engine in (aided,unaided):
            engine.initialize(**initial)
        corrections = 0
        for i in range(1,201):
            t = i/100.
            sample = imu(t,i,gyro=(.002,-.003,.201))
            for engine in (aided,unaided):
                self.assertTrue(engine.push_imu(sample)['accepted'])
            if i % 20 == 0:
                observations = [observation(cfg,'left','1',np.zeros(3),yaw=.3+.2*t),
                                observation(cfg,'right','2',np.zeros(3),yaw=.3+.2*t)]
                corrections += bool(aided.push_bearings(batch(t,observations))['accepted'])
        self.assertGreater(corrections,5)
        self.assertLess(np.linalg.norm(aided.state.p),np.linalg.norm(unaided.state.p))
        np.testing.assert_allclose(aided.state.q,unaided.state.q,atol=1e-13)
        np.testing.assert_array_equal(aided.state.bg,unaided.state.bg)
        # No second independent heading update or optical confidence gain in
        # the attitude / gyro-bias nuisance block; all cross-covariance remains.
        np.testing.assert_allclose(aided.state.P[6:12,6:12],unaided.state.P[6:12,6:12],atol=1e-13)
        self.assertGreater(aided.state.P[8,8],initial['covariance_std'][8]**2)
        self.assertGreater(np.linalg.norm(aided.state.P[:6,6:12]),0.)
        self.assertGreaterEqual(np.linalg.eigvalsh(aided.state.P).min(),-1e-12)
        self.assertEqual(aided.snapshot()['attitude_mode'],'imu_relative')

    def test_mirror_only_direction_rejected_even_with_large_position_uncertainty(self):
        cfg = config_dict(attitude_mode='imu_relative',max_bearing_residual_rad=math.radians(10))
        cfg['eyes']['left']['p_body_m'] = [0.,0.,0.]
        cfg['beacons'] = {'1':{'position_world_m':[1.,0.,1.]}}
        engine = InertialFusion(FusionConfig.from_dict(cfg))
        engine.initialize(time_s=0.,p_m=[0.,0.,0.],v_mps=[0.,0.,0.],q_wxyz=[1.,0.,0.,0.],
            bg_rps=[0.,0.,0.],ba_mps2=[0.,0.,0.],covariance_std=[10.]*6+[.1]*9,epoch='test')
        # Mirror at z=3 for a surface at z=2. Its direction differs by 26.6 deg.
        ray = np.array([1.,0.,3.]);ray /= np.linalg.norm(ray)
        candidate = dict(eye_id='left',beacon_id='1',direction_eye=ray.tolist(),
            sigma_rad=.003,valid=True,calibrated=True,saturated=False,gain_generation=0)
        before = engine.state.clone()
        self.assertFalse(engine.push_bearings(batch(0.,[candidate]))['accepted'])
        self.assertEqual(engine.rejection_counts['bearing_residual_limit'],1)
        np.testing.assert_array_equal(engine.state.p,before.p)
        np.testing.assert_array_equal(engine.state.q,before.q)
        self.assertTrue(engine.push_imu(imu(.01,1,gyro=(0.,0.,.1)))['accepted'])
        self.assertTrue(engine.snapshot()['prediction_only'])

    def test_delayed_replay_with_relative_attitude_matches_chronological_updates(self):
        settings = dict(attitude_mode='imu_relative',max_bearing_residual_rad=math.radians(20))
        chronological, delayed = make_filter(**settings),make_filter(**settings)
        cfg = config_dict(**settings)
        events = [batch(t,[observation(cfg,e,b,np.array([.01*t,-.004*t,0.]),yaw=.1*t)
                    for e,b in [('left','1'),('right','2')]]) for t in [.3,.6,.9]]
        for i in range(1,121):
            sample = imu(i/100.,i,gyro=(0.,0.,.1))
            for engine in (chronological,delayed):engine.push_imu(sample)
            for event in events:
                if abs(event['time_s']-i/100.) < 1e-8:
                    self.assertTrue(chronological.push_bearings(copy.deepcopy(event))['accepted'])
        for index in [2,0,1]:
            self.assertTrue(delayed.push_bearings(copy.deepcopy(events[index]))['accepted'])
        for name in ['p','v','q','bg','ba','P']:
            np.testing.assert_allclose(getattr(chronological.state,name),getattr(delayed.state,name),atol=1e-12)

    def test_configuration_bounds_and_legacy_joint_mode(self):
        self.assertEqual(FusionConfig.from_dict(config_dict()).attitude_mode,'joint')
        for field,value in [('attitude_mode','compass'),('max_bearing_residual_rad',0.),
                            ('max_bearing_residual_rad',True),
                            ('max_bearing_residual_rad',math.pi+.01),('max_bearing_residual_rad',float('nan'))]:
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):
                FusionConfig.from_dict(config_dict(**{field:value}))
        for field,value in [('attitude_mode','bad'),('max_bearing_residual_rad',True),
                            ('max_bearing_residual_rad',math.pi+.01)]:
            cfg=example_config(synthetic=True);cfg['fusion'][field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ConfigurationError):load_config(cfg)

    def test_brightness_and_snr_thresholds_reject_without_claiming_los_detection(self):
        cfg=example_config(synthetic=True)
        cfg['fusion'].update(attitude_mode='imu_relative',max_bearing_residual_rad=math.radians(20))
        cfg['optical']['eyes']['eye0']['gates'].update(minimum_amplitude_v=.025,minimum_amplitude_snr=40.)
        decoded=synthetic_decoded()
        result=BearingAdapter(cfg).from_decoded(decoded,'eye0','test')
        self.assertEqual(result['observations'][0]['reason'],'signal_weak')
        cfg['optical']['eyes']['eye0']['gates']['minimum_amplitude_v']=.001
        result=BearingAdapter(cfg).from_decoded(decoded,'eye0','test')
        self.assertEqual(result['observations'][0]['reason'],'snr_low')

    def test_runtime_exposes_mode_and_applied_thresholds(self):
        runtime=FusionRuntime(SimpleNamespace(),offline=True)
        cfg=example_config(synthetic=True)
        cfg['fusion'].update(attitude_mode='imu_relative',max_bearing_residual_rad=math.radians(12.))
        cfg['optical']['eyes']['eye0']['gates']['minimum_amplitude_v']=.0012
        runtime.initialize_synthetic(cfg)
        status=runtime.snapshot()
        self.assertEqual(status['attitude_mode'],'imu_relative')
        self.assertAlmostEqual(status['max_bearing_residual_deg'],12.)
        self.assertEqual(status['optical_gates']['eye0']['minimum_amplitude_v'],.0012)
        self.assertEqual(runtime.engine.snapshot()['attitude_mode'],'imu_relative')


if __name__ == '__main__':unittest.main()
