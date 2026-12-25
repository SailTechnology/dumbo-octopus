"""Numerical synthetic checks; never imports a hardware transport."""
import copy
import math
import unittest
import numpy as np
from simulation_engine import run, visibility, settings, rotation, quat_matrix, Trajectory, prepare_configuration
from simulation_context import capture_context
from fusion_observations import BearingAdapter
from inertial_fusion import FusionConfig, InertialFusion
from fusion_runtime import FusionRuntime
from simulation_jobs import example_scene
from inertial_fusion import rotation_matrix
from core import validate_mission, Workspace

class SimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        mission,beacons=example_scene()
        cls.input={'settings':{'blackout_start_s':6,'blackout_end_s':9},'mission':mission,'beacons':beacons}
        cls.events=[]
        cls.result=run(cls.input,event_sink=cls.events.append)

    def test_headings_roundtrip_and_limits(self):
        mission,_=example_scene();clean=validate_mission(mission)
        self.assertEqual(clean['points'][2]['heading_deg'],0)
        mission['points'][0]['heading_deg']=float('nan')
        with self.assertRaises(ValueError):validate_mission(mission)

    def test_truth_speed_and_smooth_endpoints(self):
        mission,_=example_scene();trajectory=Trajectory(mission,0)
        for t in np.linspace(0,trajectory.duration,200):
            _,v,_,_,_=trajectory.at(t)
            self.assertLessEqual(np.linalg.norm(v),.150001)
        for start,end,*_ in trajectory.segments:
            for t in (start,end):
                _,v,a,_,_=trajectory.at(t)
                self.assertLess(np.linalg.norm(v),1e-7);self.assertLess(np.linalg.norm(a),1e-7)

    def test_full_3d_fov_and_range(self):
        eyes={'left':{'p':np.zeros(3),'R':np.eye(3)}}
        cfg=settings({'fov_deg':40,'max_range_m':2})
        beacons=[{'channel':1,'position_m':[0,0,1]},{'channel':2,'position_m':[0,1,1]},
                 {'channel':3,'position_m':[0,0,-1]},{'channel':4,'position_m':[0,0,3]}]
        visible,_=visibility(np.zeros(3),np.eye(3),eyes,beacons,cfg,0)
        self.assertEqual(visible['left'],[1])

    def test_declared_blackout_is_exact_and_recovers(self):
        gap=self.result['outages'][0]
        self.assertAlmostEqual(gap['start_s'],6)
        self.assertAlmostEqual(gap['end_s'],9)
        self.assertGreaterEqual(gap['reacquired_s'],9.75-1e-7)
        self.assertTrue(any(f['visible']['left'] or f['visible']['right'] for f in self.result['frames'] if 6<=f['t']<9))
        for f in self.result['frames']:
            if 6<=f['t']<9:
                self.assertEqual(f['signal_visible'],{'left':[],'right':[]})

    def test_gap_covariance_increases_without_fake_updates(self):
        frames=self.result['frames'];before=next(f for f in frames if f['t']==5.8);end=next(f for f in frames if f['t']==8.8)
        self.assertGreater(end['sigma3_m'],before['sigma3_m'])
        # A window delivered after loss may still correct an earlier pose;
        # after a full window has elapsed no fictitious updates are generated.
        middle=next(f for f in frames if f['t']==7.)
        self.assertEqual(end['accepted_batches'],middle['accepted_batches'])
        self.assertGreater(end['error_m'],.01)

    def test_seed_reproducibility_and_synthetic_provenance(self):
        self.assertEqual(self.result['evidence'],'synthetic_not_hardware')
        self.assertIn('SYNTHETIC',self.result['fusion_config']['calibration_id'])
        self.assertNotEqual(self.result['frames'][0]['truth'],self.result['frames'][0]['estimate'])
        self.assertTrue(all(np.isfinite(f['error_m']) for f in self.result['frames']))
        self.assertGreater(self.result['metrics']['accepted_batches'],0)

    def test_current_cad_eyes_and_window_center_are_used(self):
        context=self.result['source_context'];full=self.result['runtime_configuration']
        self.assertEqual(self.result['metrics']['imu_rate_hz'],800)
        self.assertEqual(full['optical']['decoder']['window_s'],context['decoder']['window_s'])
        for eye_id,eye in context['cad']['eyes'].items():
            actual=full['fusion']['eyes'][eye_id]
            np.testing.assert_allclose(actual['p_body_m'],eye['p_body_m'],atol=1e-12)
            np.testing.assert_allclose(rotation_matrix(actual['q_body_eye_wxyz']),eye['R_body_eye'],atol=1e-12)
        axis0=np.array(context['cad']['eyes']['eye0']['R_body_eye'])[:,2]
        axis1=np.array(context['cad']['eyes']['eye1']['R_body_eye'])[:,2]
        self.assertAlmostEqual(math.degrees(math.acos(axis0@axis1)),45)
        for event in self.result['optical_events']:
            self.assertAlmostEqual(event['measurement_time_s'],(event['window_start_s']+event['window_end_s'])/2)
            self.assertLess(event['measurement_time_s'],event['arrival_time_s'])
        self.assertGreater(self.result['metrics']['delayed_replays'],0)
        self.assertIn('overlapping_window',self.result['metrics']['rejection_reasons'])

    def test_recorded_inputs_replay_identically_through_the_official_core(self):
        header=self.events[0];full=header['configuration'];initial=full['initial_state']
        engine=InertialFusion(FusionConfig.from_dict(full['fusion']))
        engine.initialize(**{k:initial[k] for k in ('time_s','epoch','p_m','v_mps','q_wxyz','bg_rps','ba_mps2','covariance_std')})
        adapter=BearingAdapter(full)
        for event in self.events[1:]:
            if event['kind']=='imu':
                for sample in event['samples']:self.assertTrue(engine.push_imu(sample)['accepted'])
            else:
                eye_id=next(k for k,v in full['optical']['eyes'].items() if v['hardware_eye_index']==event['eye_index'])
                batch=adapter.from_decoded(event['decoded'],eye_id,initial['epoch'])
                batch['timing_uncertainty_s']=header['metadata']['diagnostics']['timing_uncertainty_s']
                engine.push_bearings(batch)
        np.testing.assert_allclose(engine.state.p,self.result['frames'][-1]['estimate'],atol=1e-12,rtol=0)
        self.assertEqual(engine.accepted_batch_count,self.result['metrics']['accepted_batches'])

    def test_synthetic_runtime_cannot_start_device_transport_or_bypass_live_start(self):
        full=self.result['runtime_configuration']
        with self.assertRaises(ValueError):FusionRuntime(None).initialize_synthetic(full)
        offline=FusionRuntime(None,offline=True);offline.initialize_synthetic(full)
        with self.assertRaises(RuntimeError):offline.run()
        with self.assertRaises(ValueError):offline.start(confirm_initial_pose=True)

    def test_confirmed_engineering_eye_positions_take_precedence_over_cad(self):
        context=capture_context()
        context['station_eye_geometry']={'eye0':{'p_body_m':[.12,.03,.01],'q_body_eye_wxyz':[1,0,0,0]}}
        context['configuration_source']='TEST confirmed engineering extrinsic fixture'
        data=copy.deepcopy(self.input);data['runtime_context']=context
        cfg=settings(data['settings'])
        full,_,_,source,_=prepare_configuration(data,cfg,Trajectory(data['mission'],cfg['surface_z_m']))
        self.assertEqual(full['fusion']['eyes']['eye0']['p_body_m'],[.12,.03,.01])
        self.assertEqual(set(full['optical']['eyes']),{'eye0'})
        self.assertEqual(source,context['configuration_source'])
        self.assertEqual(full['provenance'],'synthetic')

    def test_quaternion_eye_rotation_is_proper(self):
        basis=np.array([[0,0,1],[1,0,0],[0,1,0.]])
        for angle in (-180,-90,0,30,179):
            R=rotation(math.radians(angle))@basis
            np.testing.assert_allclose(rotation_matrix(quat_matrix(R)),R,atol=1e-12)

    def test_missing_xyz_and_unknown_settings_rejected(self):
        data=copy.deepcopy(self.input);data['beacons'][0]['position_m'][2]=None
        with self.assertRaises(ValueError):run(data)
        with self.assertRaises(ValueError):settings({'fake_precision':1})

    def test_long_trajectory_and_blackout_are_not_capped(self):
        mission,_=example_scene();mission['points'][0]['hold_s']=7200
        self.assertGreater(Trajectory(mission,0).duration,7200)
        self.assertEqual(settings({'blackout_start_s':600,'blackout_end_s':900})['blackout_end_s'],900)

    def test_layout_reference_is_not_calibration(self):
        data={'schema':1,'origin':'测试场地','bounds':{'x_min':-2,'x_max':2,'y_min':-2,'y_max':2},
              'robot_position_m':[0,0,-.5],'robot_yaw_deg':90,'snap_m':.1}
        self.assertEqual(Workspace.validate_layout(data)['robot_position_m'],[0,0,-.5])
        data['robot_position_m'][2]=True
        with self.assertRaises(ValueError):Workspace.validate_layout(data)

if __name__=='__main__':unittest.main(verbosity=2)
