"""统一遥测与控制快回执在真实 MotionLink 调用者上的契约。"""
import copy
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from core import Workspace
from motion import MotionLink, defaults, WATER_CLEARANCE


class FastMotionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.calls = []
        self.app = SimpleNamespace(
            source='live', device_id='test', lock=threading.RLock(),
            board_session=SimpleNamespace(mode='new'), board={'boot_id': 31},
            server=SimpleNamespace(monitor=SimpleNamespace(url='http://fixture.invalid')),
            workspace=Workspace(Path(self.tmp.name)), busy=lambda: None, yield_manual_for_takeover=lambda: False)
        self.link = MotionLink(self.app)
        self.state = dict(
            protocol='dumbo_motion_v1', device_id='test', boot_id=31,
            session_id=2, server_ms=200, active=True, pwm_enabled=True,
            unrestricted_motion_available=True, variable_frequency_available=True,
            internal_imu_mount_available=True, parameter_schema=1,
            pose_valid=True, pose_age_ms=0, config=defaults())
        self.link.accept(self.state, self.app.server.monitor)
        self.reply = dict(accepted=True, device_id='test', boot_id=31,
                          receipt={'phase': 'completed', 'accepted': True},
                          control={'protocol': 'dumbo_control_v1', 'pwm_enabled': False})

        def io(url, path, payload=None, timeout=3):
            self.calls.append((path, copy.deepcopy(payload)))
            return copy.deepcopy(self.reply if payload is not None else self.state)
        self.app.transport = io

    def tearDown(self):
        self.tmp.cleanup()

    def test_frequency_is_one_roundtrip_and_does_not_refresh_old_pose(self):
        received = self.link.received
        result = self.link.command(dict(action='set_frequency', boot_id=31,
                                        session_id=2, frequency_hz=.7))
        self.assertEqual(len(self.calls), 1)
        self.assertIsNotNone(self.calls[0][1])
        self.assertTrue(result['motion_state_pending'])
        self.assertEqual(self.link.received, received)

    def test_start_uses_initial_capabilities_and_waits_for_real_session(self):
        result = self.link.command(dict(action='start', boot_id=31, config=defaults()))
        self.assertEqual(len(self.calls), 1)
        self.assertTrue(result['accepted'])
        self.assertNotIn('session_id', result)

    def test_stale_session_is_refused_before_post(self):
        with self.assertRaisesRegex(RuntimeError, '会话已过期'):
            self.link.command(dict(action='set_frequency', boot_id=30,
                                   session_id=2, frequency_hz=.7))
        self.assertEqual(self.calls, [])

    def test_stop_requires_pwm_off_ack(self):
        self.reply['control']['pwm_enabled'] = True
        with self.assertRaisesRegex(RuntimeError, 'PWM'):
            self.link.command({'action': 'stop'})

    def test_direct_heading_requires_60s_board_but_not_a_pair(self):
        body=dict(action='pool_trial_start',trial_id=15,confirm_water='r66_wrist_k4b',weight_mn=70,
                  wrist=2,w4_extra_mm=.68,clearance_checked=True,clearance_sha256=WATER_CLEARANCE,
                  device_id='test',boot_id=31,parameter_revision=5,prior_session=0)
        self.state.update(active=False,pwm_enabled=False,water_protocol='r66_wrist_k4b',water_rest_ms=0,
                          water_pressure_hz=10,water_pressure_measured_hz=9.95,
                          water_clearance_sha256=WATER_CLEARANCE,water_max_hz=1.5,
                          parameter_revision=5,session_id=0,pool_trial_state='idle',
                          water_battery_ready=True,depth_sensor_valid=True)
        with self.assertRaisesRegex(RuntimeError,'60 秒'):self.link.command(body)
        self.state.update(water_direct_mode='r66_fixed_heading_60s_v1',water_direct_duration_s=18)
        with self.assertRaisesRegex(RuntimeError,'60 秒'):self.link.command(body)
        self.state.update(water_direct_duration_s=60)
        with self.assertRaisesRegex(RuntimeError,'两轮'):self.link.command(dict(body,trial_id=13))
        self.assertFalse(any(data for _,data in self.calls))
        self.link.command(body)
        wire={k:v for k,v in body.items() if k!='w4_extra_mm'}
        self.assertEqual(self.calls[-1][1],dict(wire,w4_extra_um=680))

    def test_water_requires_fresh_paired_positive_result_without_draft_write(self):
        body=dict(action='pool_trial_start',trial_id=13,confirm_water='r66_wrist_k4b',weight_mn=70,
                  wrist=2,w4_extra_mm=.68,clearance_checked=True,clearance_sha256=WATER_CLEARANCE,
                  device_id='test',boot_id=31,parameter_revision=5,prior_session=2)
        self.state.update(active=False,pwm_enabled=False,water_protocol='r66_wrist_k4b',water_rest_ms=0,
                          water_pressure_hz=10,water_pressure_measured_hz=9.95,
                          water_clearance_sha256=WATER_CLEARANCE,water_max_hz=1.5,
                          parameter_revision=5,pool_trial_id=12,pool_trial_state='complete',
                          water_battery_ready=True,depth_sensor_valid=True,water={'weight_mn':70,'wrist':2,'w4_extra_um':680,'pressure_hz':10},
                          yaw_probe=dict(axis='K',current=True,lock_ready=True,stop_revision=5,cycles=10,step=10,
                                         session=2,previous_session=1,paired_response_dps=10,baseline_mask=0,reason=0))
        initial=copy.deepcopy(self.state)
        for key,value in [('water_protocol',None),('boot_id',32),('water_rest_ms',1),('active',True),
                          ('water_protocol','r66_wrist_k3'),('water_protocol','r66_wrist_k4'),
                          ('water_protocol','r66_wrist_k4s'),('water_protocol','r66_wrist_k4r'),
                          ('water_protocol','r66_wrist_k4g'),('water_pressure_hz',5),('water_pressure_hz',20),
                          ('water_pressure_measured_hz',None),('water_pressure_measured_hz',float('nan')),
                          ('water_pressure_measured_hz',7.99),
                          ('water_protocol','r66_water_k1'),('water_max_hz',1.2),('water_clearance_sha256','wrong'),
                          ('pose_valid',False),('water_battery_ready',False),('parameter_revision',6),
                          ('session_id',3),('depth_sensor_valid',False),('pool_trial_state','centering')]:
            self.state[key]=value
            with self.assertRaises(RuntimeError):self.link.command(body)
            self.state=copy.deepcopy(initial)
        for key,value in [('paired_response_dps',-10),('axis','EQ'),('current',False),
                          ('baseline_mask',4),('baseline_mask',None),('baseline_mask',False),('reason',11),
                          ('cycles',8),('step',8),('step',None),
                          ('previous_session',0),('stop_revision',4),('lock_ready',False)]:
            self.state['yaw_probe'][key]=value
            with self.assertRaises(RuntimeError):self.link.command(body)
            self.state=copy.deepcopy(initial)
        with self.assertRaises(RuntimeError):self.link.command(dict(body,weight_mn=71))
        with self.assertRaises(RuntimeError):self.link.command(dict(body,w4_extra_mm=.679))
        with self.assertRaises(ValueError):self.link.command(dict(body,w4_extra_um=680))
        wire={k:v for k,v in body.items() if k!='w4_extra_mm'}
        with self.assertRaises(RuntimeError):self.link.command(dict(wire,wrist=1))
        with self.assertRaises(ValueError):self.link.command(wire)
        with self.assertRaises(ValueError):self.link.command(dict(body,wrist=1))
        for extra in [None,0,-1,True,'0.3',.68001,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):self.link.command(dict(body,w4_extra_mm=extra))
        for key,value in [('wrist',True),('wrist',0),('wrist',3),('clearance_checked',False),
                          ('clearance_checked',1),('confirm_water','r66_water_k1'),
                          ('confirm_water','r66_wrist_k4g'),('confirm_water','r66_wrist_k4s'),('confirm_water','r66_wrist_k4r'),
                          ('confirm_water','r66_wrist_k2'),('confirm_water','r66_wrist_k3'),('clearance_sha256','wrong')]:
            with self.assertRaises(ValueError):self.link.command(dict(body,**{key:value}))
        with self.assertRaises(ValueError):self.link.command(dict(body,gain=1))
        self.assertFalse(any(data for _,data in self.calls))
        self.link.save=lambda _:self.fail('pool trials must not save')
        for trial_id in [10,11,12,13,14]:
            self.link.command(dict(body,trial_id=trial_id))
            self.assertEqual(self.calls[-1][1],dict(wire,trial_id=trial_id,w4_extra_um=680))
        self.link.command(dict(body,trial_id=14,w4_extra_mm=.5201))
        self.assertEqual(self.calls[-1][1],dict(wire,trial_id=14,w4_extra_um=521))
        self.link.command(dict(wire,trial_id=14,wrist=1))
        self.assertEqual(self.calls[-1][1],dict(wire,trial_id=14,wrist=1))
        self.assertEqual(sum(data is not None for _,data in self.calls),7)

    def test_connection_hold_does_not_promote_stale_pose(self):
        self.link.received = time.monotonic() - 1.2
        self.assertTrue(self.link.snapshot()['fresh'])
        self.assertFalse(self.link.snapshot()['pose_valid'])
        self.link.received = time.monotonic() - 2.6
        self.assertFalse(self.link.snapshot()['fresh'])

    def test_changed_boot_cannot_use_old_capabilities(self):
        self.app.board['boot_id'] = self.state['boot_id'] = 32
        with self.assertRaisesRegex(RuntimeError, '主板已重启'):
            self.link.command(dict(action='start', boot_id=31, config=defaults()))
        self.assertEqual(len(self.calls), 1)
        self.assertIsNone(self.calls[0][1])


if __name__ == '__main__':
    unittest.main()
