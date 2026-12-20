import copy
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from core import Workspace
from motion import MotionLink, defaults, validate, motion_wire_config


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.calls=[]
        self.reply={'device_id':'test','protocol':'dumbo_motion_v1','boot_id':31,'session_id':2,
                    'accepted':True,'active':False,'pwm_enabled':False,'unrestricted_motion_available':True,
                    'variable_frequency_available':True,'attitude_targets_available':True,
                    'pose_valid':True,'pose_age_ms':0,'body_rpy_deg':[1,2,3],
                    'body_rate_dps':[0,0,0],'pulse_us':[1500]*5,'config':defaults()}
        def io(url,path,payload=None,timeout=3):
            self.calls.append((path,copy.deepcopy(payload)))
            return copy.deepcopy(self.reply)
        self.app=SimpleNamespace(source='offline',device_id='test',board={'boot_id':31},lock=threading.RLock(),
            server=SimpleNamespace(monitor=SimpleNamespace(url='http://fixture.invalid')),
            workspace=Workspace(Path(self.tmp.name)),transport=io,busy=lambda:None,yield_manual_for_takeover=lambda:False)
        self.link=MotionLink(self.app)

    def tearDown(self):self.tmp.cleanup()

    def test_recovery_requires_signed_response_and_matching_firmware(self):
        current=self.reply
        current['yaw_controller_id']='heading-cycle-20261218'
        c=defaults()
        c.update(controller_id=3,stabilize=True,depth_hold=True,unified_bench_frame=True,
                 unified_heading_gate=True,unified_yaw_response_dps=-12,unified_yaw_disable_dw=True)
        for key in ('unified_yaw_recovery','unified_cruise_refine','unified_yaw_recheck'):
            current['config'].pop(key)
        self.assertNotIn('unified_yaw_recovery',motion_wire_config(validate(c),current))
        with self.assertRaises(ValueError):validate(dict(c,unified_cruise_refine=True))
        c['unified_yaw_recovery']=True
        with self.assertRaises(ValueError):validate(dict(c,unified_yaw_response_dps=0))
        with self.assertRaises(ValueError):validate(dict(c,yaw_rate_dps=2))
        with self.assertRaisesRegex(RuntimeError,'1.2.9'):motion_wire_config(validate(c),current)
        current['config']=defaults()
        with self.assertRaisesRegex(RuntimeError,'1.2.9'):motion_wire_config(validate(c),current)
        current['yaw_controller_id']='heading-recovery-20261218'
        c['unified_cruise_refine']=True
        self.assertTrue(motion_wire_config(validate(c),current)['unified_cruise_refine'])

    def test_probe_requires_same_idle_board_axis_and_no_saved_override(self):
        self.app.source='live'
        self.reply.update(parameter_schema=1,heading_hold_available=True,parameter_revision=11,
                          pool_trial_state='idle',yaw_controller_id='heading-recheck-20261218')
        c=defaults()
        c.update(controller_id=3,gait_mode=1,stabilize=True,autonomous=True,depth_hold=True,
                 inertial_assist=False,unified_yaw_disable_dw=True,unified_yaw_disable_eq=False,
                 unified_yaw_response_dps=0,unified_bench_frame=True,unified_heading_gate=False,
                 unified_adaptation=False,forward_force_n=0,yaw_rate_dps=0,
                 unified_identification_mode=2,unified_depth_kp=.8,unified_frequency_max_hz=1.5,
                 unified_identification_gait=[1,0,0,0,0,0,0,0,45,-30,40,0])
        body=dict(action='pool_trial_start',trial_id=5,device_id='test',parameter_revision=11,boot_id=31,
                  config=c,confirm_yaw_probe='EQ')
        with self.assertRaisesRegex(RuntimeError,'1.2.11'):self.link.command(body)
        self.reply['yaw_probe_protocol']='r66_probe_v1'
        for bad in (dict(action='start'),dict(trial_id=1),dict(trial_id=5.0),dict(confirm_yaw_probe=True),
                    dict(confirm_yaw_probe='DW'),dict(confirm_yaw_recheck=True),dict(parameter_revision=9),
                    dict(device_id='other'),dict(forward_force_demands_n=[.12,.27]),
                    dict(config=dict(c,forward_force_n=.12)),dict(config=dict(c,unified_frequency_max_hz=1.6)),
                    dict(config=dict(c,unified_identification_gait=[1,0,0,0,0,1,0,0,45,-30,40,0]))):
            with self.assertRaises((ValueError,RuntimeError)):self.link.command({**body,**bad})
        self.reply.update(yaw_probe=dict(rest_ms=1))
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.reply.update(yaw_probe=dict(rest_ms=0))
        self.assertTrue(all(payload is None for _,payload in self.calls))
        before=copy.deepcopy(self.link.draft)
        self.link.command(body)
        self.assertEqual(self.calls[-1][1]['confirm_yaw_probe'],'EQ')
        self.assertEqual(self.link.draft,before)
        self.assertEqual(MotionLink(self.app).draft,before)
        self.assertNotIn('confirm_probe_window',self.calls[-1][1])
        for trial,profile in ((6,'short_8'),(7,'neutral_6')):
            self.calls.clear()
            cmd=dict(body,trial_id=trial,confirm_probe_window=profile)
            self.reply.pop('yaw_window_protocol',None)
            with self.assertRaisesRegex(RuntimeError,'1.2.12'):self.link.command(cmd)
            self.reply['yaw_window_protocol']='r66_window_v1'
            for bad in (dict(body,trial_id=trial),dict(cmd,trial_id=5),dict(cmd,trial_id=13-trial),
                        dict(cmd,confirm_probe_window=True),dict(cmd,confirm_yaw_probe='DW')):
                with self.assertRaises(ValueError):self.link.command(bad)
            self.assertTrue(all(payload is None for _,payload in self.calls))
            self.link.command(cmd)
            sent=self.calls[-1][1]
            self.assertEqual((sent['trial_id'],sent['confirm_probe_window']),(trial,profile))
            self.assertEqual(sent['config']['unified_identification_gait'],c['unified_identification_gait'])
            self.assertEqual(MotionLink(self.app).draft,before)

    def test_recheck_is_confirmed_once_and_never_armed_by_legacy_config(self):
        self.app.source='live'
        self.reply.update(parameter_schema=1,heading_hold_available=True,
                          yaw_controller_id='heading-recovery-20261218')
        self.reply['config'].pop('unified_yaw_recheck')
        c=dict(defaults(),controller_id=3,stabilize=True,autonomous=True,depth_hold=True,
               unified_bench_frame=True,unified_heading_gate=True,unified_depth_kp=.8,
               unified_yaw_response_dps=-12,unified_yaw_disable_dw=True,unified_yaw_recovery=True)
        wire=motion_wire_config(validate(c),self.reply)
        self.assertTrue(wire['unified_yaw_recovery'])
        self.assertNotIn('unified_yaw_recheck',wire)
        c.update(unified_yaw_recheck=True)
        body=dict(action='pool_trial_start',trial_id=1,boot_id=31,config=c,confirm_yaw_recheck=True)
        with self.assertRaisesRegex(ValueError,'单次确认'):self.link.save(c)
        for change in (dict(action='start'),dict(trial_id=2),dict(trial_id=4),dict(trial_id=True),
                       dict(confirm_yaw_recheck=1),dict(confirm_yaw_recheck=False),
                       dict(config=dict(c,unified_yaw_response_dps=-5)),
                       dict(config=dict(c,unified_yaw_recovery=False)),
                       dict(config=dict(c,unified_depth_kp=0))):
            with self.assertRaises(ValueError):self.link.command({**body,**change})
        self.assertFalse(self.calls)
        with self.assertRaisesRegex(RuntimeError,'1.2.10'):self.link.command(body)
        self.reply['yaw_controller_id']='heading-recheck-20261218'
        with self.assertRaisesRegex(RuntimeError,'1.2.10'):self.link.command(body)
        for value in (True,0,None):
            self.reply['config']['unified_yaw_recheck']=value
            with self.assertRaisesRegex(RuntimeError,'1.2.10'):self.link.command(body)
        self.assertTrue(all(payload is None for _,payload in self.calls))
        self.reply['config']['unified_yaw_recheck']=False
        for i in (1,3):
            self.link.command(dict(body,trial_id=i,forward_force_demands_n=[.12,.27]))
            wire=self.calls[-1][1]
            self.assertIs(wire['confirm_yaw_recheck'],True)
            self.assertIs(wire['config']['unified_yaw_recheck'],True)
            self.assertIs(MotionLink(self.app).draft['unified_yaw_recheck'],False)
        self.link.command(dict(action='start',boot_id=31,config=self.link.draft))
        self.assertNotIn('confirm_yaw_recheck',self.calls[-1][1])
        self.assertIs(self.calls[-1][1]['config']['unified_yaw_recheck'],False)

    def test_old_board_defaults_omit_only_unsupported_fields(self):
        self.app.source='live';self.reply['parameter_schema']=1
        for key in ('pwm_half_span_us','flap_total_deg'):self.reply['config'].pop(key)
        requested=defaults();original=copy.deepcopy(requested)
        self.link.command({'action':'start','boot_id':31,'config':requested})
        wire=self.calls[-1][1]['config']
        self.assertNotIn('pwm_half_span_us',wire);self.assertNotIn('flap_total_deg',wire)
        self.assertEqual(requested,original);self.assertEqual(self.link.draft,original)
        self.assertEqual(len(self.calls),2)

    def test_old_board_custom_calibration_rejected_before_post(self):
        self.app.source='live';self.reply['parameter_schema']=1
        for key,value in [('pwm_half_span_us',[900]*4),('flap_total_deg',100)]:
            with self.subTest(key=key):
                self.reply['config']=defaults();self.reply['config'].pop(key)
                config=defaults();config[key]=value;self.calls.clear()
                with self.assertRaisesRegex(RuntimeError,'0.8.3-n8r8'):
                    self.link.command({'action':'start','boot_id':31,'config':config})
                self.assertTrue(all(payload is None for _,payload in self.calls))

    def test_capabilities_follow_fresh_readback_per_field(self):
        self.app.source='live';self.reply['parameter_schema']=1
        self.reply['config'].pop('flap_total_deg')
        config=defaults();config['pwm_half_span_us']=[900]*4
        self.link.command({'action':'start','boot_id':31,'config':config})
        self.assertEqual(self.calls[-1][1]['config']['pwm_half_span_us'],[1000]*4)
        self.assertNotIn('flap_total_deg',self.calls[-1][1]['config'])
        self.reply['config']=defaults();config['flap_total_deg']=100
        self.link.command({'action':'start','boot_id':31,'config':config})
        self.assertEqual(self.calls[-1][1]['config']['flap_total_deg'],120)
        self.reply.pop('config');self.calls.clear()
        with self.assertRaisesRegex(RuntimeError,'未回读'):
            self.link.command({'action':'start','boot_id':31,'config':defaults()})
        self.assertTrue(all(payload is None for _,payload in self.calls))

    def test_wider_motion_values_and_old_timers(self):
        c=defaults();c.update(frequency_hz=5,amplitude_us=500,twist_us=200,bias_us=300,
                              target_roll_deg=90,center_us=[500,1000,2500,3000,4096],
                              duration_s=20,ramp_s=2,slew_us_s=150,frequency_slew_hz_s=.25)
        result=validate(c);self.assertEqual(result['frequency_hz'],5);self.assertEqual(result['center_us'],c['center_us'])
        for k in ('duration_s','ramp_s','slew_us_s','frequency_slew_hz_s'):self.assertEqual(result[k],0)
        c['channel']=[4,3,1,0];self.assertEqual(validate(c)['channel'],[4,3,1,0])

    def test_invalid_numbers_mapping_and_hardware_range(self):
        for key,value in [('frequency_hz',0),('frequency_hz',float('nan')),('amplitude_us',float('inf')),
                          ('channel',[0,1,1,3]),('direction',[1,0,1,1]),
                          ('center_us',[1500,1500,1500,1500,4097]),('mount_deg',[0,float('nan'),0])]:
            with self.subTest(key=key):
                c=defaults();c[key]=value
                with self.assertRaises(ValueError):validate(c)

    def test_offline_never_sends(self):
        with self.assertRaises(RuntimeError):self.link.command({'action':'start','boot_id':31,'config':defaults()})
        self.assertEqual(self.calls,[])

    def test_internal_installation_is_not_a_trial_parameter(self):
        c=defaults();c['mount_deg']=[90,0,0]
        with self.assertRaises(ValueError):validate(c)
        self.app.source='live';self.reply['internal_imu_mount_available']=True
        self.link.command({'action':'start','boot_id':31,'config':defaults()})
        self.assertNotIn('mount_deg',self.calls[-1][1]['config'])

    def test_installation_backup_and_independent_readback(self):
        self.app.require_live=lambda:'http://fixture.invalid'
        self.app.source='live'
        self.reply['internal_imu_mount_available']=True
        self.link.accept(self.reply,self.app.server.monitor)
        stored={'device_id':'test','boot_id':31,'angles_deg':[0,0,0],'saved':False,'accepted':True}
        calls=[]
        def io(url,path,payload=None,timeout=2):
            calls.append(copy.deepcopy(payload))
            if payload:
                stored.update(angles_deg=payload['angles_deg'],saved=True)
            return copy.deepcopy(stored)
        self.app.transport=io
        result=self.link.mount({'device_id':'test','boot_id':31,'angles_deg':[90,-10,180]})
        self.assertEqual(result['angles_deg'],[90,-10,180])
        self.assertEqual(calls,[None,{'device_id':'test','boot_id':31,'angles_deg':[90,-10,180]},None])
        backup=self.app.workspace.store.load('imu_mount_backup_test',{})
        self.assertEqual(backup['angles_deg'],[0,0,0])
        self.assertNotIn('mount_deg',self.link.draft)

    def test_installation_rejects_running_motion_and_invalid_angles(self):
        self.app.require_live=lambda:'http://fixture.invalid'
        self.app.source='live';self.reply['internal_imu_mount_available']=True
        self.link.accept(self.reply,self.app.server.monitor)
        self.app.transport=lambda *a,**k:{'device_id':'test','boot_id':31}
        for angles in ([0,0], [0,0,float('nan')], [0,0,361], [True,0,0]):
            with self.assertRaises(ValueError):self.link.mount({'device_id':'test','boot_id':31,'angles_deg':angles})
        def busy():raise RuntimeError('running')
        self.app.busy=busy
        with self.assertRaisesRegex(RuntimeError,'running'):
            self.link.mount({'device_id':'test','boot_id':31,'angles_deg':[0,0,0]})

    def test_legacy_draft_migrates_without_enabling_inertial_control(self):
        old=defaults()
        for k in ('kp_yaw','inertial_assist','kz_position','kz_velocity','kz_accel'):old.pop(k)
        old['channel']=[4,3,1,0]
        old['mount_deg']=[90,0,180]
        self.app.workspace.store.save('motion',old)
        link=MotionLink(self.app)
        self.assertEqual(link.draft['channel'],old['channel'])
        self.assertNotIn('mount_deg',link.draft)
        self.assertEqual(link.draft['kp_yaw'],.8)
        self.assertFalse(link.draft['inertial_assist'])

    def test_installation_rejects_changed_device_or_boot_before_write(self):
        self.app.require_live=lambda:'http://fixture.invalid'
        self.app.source='live';self.reply['internal_imu_mount_available']=True
        self.link.accept(self.reply,self.app.server.monitor)
        writes=[]
        def io(url,path,payload=None,timeout=2):
            if payload:writes.append(payload)
            return {'device_id':'test','boot_id':31}
        self.app.transport=io
        for device,boot in [('other',31),('test',32),('test',True)]:
            with self.assertRaisesRegex(RuntimeError,'启动会话'):
                self.link.mount({'device_id':device,'boot_id':boot,'angles_deg':[0,0,0]})
        self.assertEqual(writes,[])

    def test_stability_capability_checked_before_hardware_post(self):
        self.app.source='live';c=defaults();c['stabilize']=True
        body={'action':'start','boot_id':31,'config':c}
        with self.assertRaisesRegex(RuntimeError,'航向'):self.link.command(body)
        self.assertTrue(all(payload is None for _,payload in self.calls))
        self.reply['heading_hold_available']=True;c['inertial_assist']=True
        with self.assertRaisesRegex(RuntimeError,'窗口'):self.link.command(body)
        self.reply['inertial_assist_available']=True;self.link.command(body)
        self.assertTrue(self.calls[-1][1]['config']['inertial_assist'])

    def test_stale_inertial_and_heading_are_not_reported_valid(self):
        self.app.source='live'
        self.reply.update(heading_valid=True,target_yaw_deg=10,inertial_valid=True,inertial_z_m=.2)
        self.link.accept(self.reply,self.app.server.monitor)
        self.link.received=time.monotonic()-1
        s=self.link.snapshot()
        self.assertFalse(s['heading_valid']);self.assertFalse(s['inertial_valid'])
        self.assertIsNone(s['target_yaw_deg']);self.assertIsNone(s['inertial_z_m'])

    def test_requires_new_firmware_and_uses_current_boot(self):
        self.app.source='live';body={'action':'start','boot_id':31,'config':defaults()}
        self.reply['unrestricted_motion_available']=False
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.assertEqual(len(self.calls),1)
        self.calls.clear();self.reply['unrestricted_motion_available']=True;body['boot_id']=30
        self.link.command(body)
        self.assertEqual(len(self.calls),2)
        self.assertEqual(self.calls[-1][1]['boot_id'],31)

    def test_start_without_confirmations_or_background_renewal(self):
        self.app.source='live';self.link.command({'action':'start','boot_id':31,'config':defaults()})
        self.assertEqual(len(self.calls),2);self.assertEqual(self.calls[-1][1]['config']['duration_s'],0)
        self.link.snapshot();self.link.snapshot();self.assertEqual(len(self.calls),2)

    def test_pool_trial_requires_nonzero_depth_proportional_gain(self):
        self.app.source='live';self.reply.update(parameter_schema=1,heading_hold_available=True,
            autonomous_stabilize_available=True)
        config=defaults();config.update(stabilize=True,depth_hold=True,autonomous=True,controller_id=0,
                                       depth_kp_us_per_m=0,depth_ki_us_per_m_s=0,
                                       depth_kd_us_per_mps=0)
        body={'action':'pool_trial_start','boot_id':31,'trial_id':2,'config':config}
        with self.assertRaisesRegex(ValueError,'非零深度比例增益'):
            self.link.command(body)
        self.assertTrue(all(payload is None for _,payload in self.calls))
        config['depth_kp_us_per_m']=1000
        self.link.command(body)
        self.assertEqual(self.calls[-1][1]['action'],'pool_trial_start')
        self.assertEqual(self.calls[-1][1]['trial_id'],2)
        body['trial_id']=4
        self.link.command(body)
        self.assertEqual(self.calls[-1][1]['trial_id'],4)
        body.update(trial_id=3,forward_force_demands_n=[0.12,0.27])
        self.link.command(body)
        self.assertEqual(self.calls[-1][1]['forward_force_demands_n'],[0.12,0.27])
        self.assertEqual(self.calls[-1][1]['config']['yaw_rate_dps'],0)
        for forces in ([.27,.12],[.12,.27,.4],[-.01,.2]):
            body['forward_force_demands_n']=forces
            with self.assertRaisesRegex(ValueError,'两个有效需求'):
                self.link.command(body)

    def test_frequency_uses_live_session_and_accepts_wider_value(self):
        self.app.source='live';self.reply['active']=True
        self.link.command({'action':'set_frequency','boot_id':31,'session_id':2,'frequency_hz':5})
        self.assertEqual(self.calls[-1][1]['frequency_hz'],5)
        with self.assertRaises(ValueError):self.link.command({'action':'set_frequency','boot_id':31,'session_id':2,'frequency_hz':0})

    def test_display_age_does_not_relax_control_freshness(self):
        self.app.source='live';self.link.accept(self.reply,self.app.server.monitor)
        self.link.received=time.monotonic()-.3;s=self.link.snapshot()
        self.assertFalse(s['pose_valid']);self.assertTrue(s['display_pose_valid'])
        self.link.received=time.monotonic()-1.1;self.assertFalse(self.link.snapshot()['display_pose_valid'])

    def test_old_snapshot_cannot_overwrite_newer(self):
        self.app.source='live';self.link.accept({**self.reply,'server_ms':200,'active':True},self.app.server.monitor)
        self.link.accept({**self.reply,'server_ms':100,'active':False},self.app.server.monitor)
        self.assertTrue(self.link.snapshot()['active'])


if __name__=='__main__':unittest.main()
