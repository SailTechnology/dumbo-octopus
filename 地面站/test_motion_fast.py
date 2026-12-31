"""统一遥测与控制快回执在真实 MotionLink 调用者上的契约。"""
import copy
import struct
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from core import Workspace
from control_client import BoardSessionChanged, ControlClient
from motion import MotionLink, check_task, check_water_plan, defaults, WATER_CLEARANCE, WATER_TASK_SHA256
from motion import C4_ID, C4_SHA, C5_ID, C5_PROOF, C5_SHA

PILOT9 = 'r66-pilot9-adaptive-v1'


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

    def test_new_frequency_command_uses_live_session(self):
        self.link.command(dict(action='set_frequency',boot_id=30,session_id=1,frequency_hz=.7))
        self.assertEqual(self.calls[0][1],dict(action='set_frequency',boot_id=31,session_id=2,frequency_hz=.7))

    def test_stop_requires_pwm_off_ack(self):
        self.reply['control']['pwm_enabled'] = True
        with self.assertRaisesRegex(RuntimeError, 'PWM'):
            self.link.command({'action': 'stop'})

    def test_open_hold_is_independent_of_probe_or_draft(self):
        body=dict(action='pool_trial_start',trial_id=15,confirm_water='r66_wrist_k4b',
                  clearance_sha256=WATER_CLEARANCE,device_id='test',boot_id=31,
                  parameter_revision=5,prior_session=0)
        self.state.update(active=False,pwm_enabled=False,water_protocol='r66_wrist_k4b',water_rest_ms=9950,
                          water_controller=PILOT9,
                          water_direct_id=15,water_pressure_hz=10,water_pressure_measured_hz=9.95,
                          water_direct_mode='r66_fixed_heading_60s_v1',water_direct_duration_s=60,
                          water_clearance_sha256=WATER_CLEARANCE,water_max_hz=1.5,
                          parameter_revision=5,pool_trial_state='idle',session_id=0,
                          water_battery_ready=True,depth_sensor_valid=True)
        self.link.save=lambda _:self.fail('direct hold must not save parameters')
        self.app.server.stop_epoch=1
        with self.assertRaises(RuntimeError):self.link.command(body,request_epoch=0)
        for key,value in [('water_controller',None),('water_direct_id',None),('active',True),('pose_valid',False),
                          ('depth_sensor_valid',False),('pwm_enabled',True),('water_battery_ready',False)]:
            original=self.state[key]
            self.state[key]=value
            with self.assertRaises(RuntimeError):self.link.command(body)
            self.state[key]=original
        for extra in [dict(wrist=1),dict(weight_mn=90),dict(clearance_checked=True),dict(w4_extra_mm=.1)]:
            with self.assertRaises(ValueError):self.link.command(dict(body,**extra))
        self.assertFalse(any(payload for _,payload in self.calls))
        self.link.command(dict(body,device_id='old',boot_id=1,parameter_revision=1),request_epoch=1)
        self.assertEqual(self.calls[-1][1],dict(body,wrist=2,weight_mn=70,w4_extra_um=680))

    def staged_request(self):
        self.app.server.stop_epoch=8
        self.app.require_live=lambda:self.app.server.monitor.url
        self.state.update(active=False,pwm_enabled=False,pool_trial_state='idle',parameter_revision=4,water_controller=PILOT9,
                          water_task_version=3,water_task_sha256=WATER_TASK_SHA256,water_direct_id=15,water_protocol='r66_wrist_k4b',
                          water_clearance_sha256=WATER_CLEARANCE,water_max_hz=1.5,water_pressure_hz=10,
                          water_battery_ready=False,depth_sensor_valid=False)
        task=dict(wait_s=2,run_s=37,min_hz=.8,start_hz=1,max_hz=1.5,a_deg=45,b_deg=40,
                  depth_kp=.68,depth_ki=.13,depth_kd=.95,yaw_kp=.054,yaw_kd=.0233,yaw_pct=80,forward_pct=65,
                  ballast_g=45,log_enabled=False)
        return dict(action='water_upload',trial_id=15,wrist=2,weight_mn=70,water_task=task,
                    device_id='test',boot_id=31,prior_session=2,parameter_revision=4,
                    confirm_water='r66_wrist_k4b',clearance_sha256=WATER_TASK_SHA256)

    def test_all_v3_tasks_require_fresh_pilot9_for_upload_and_launch(self):
        body=self.staged_request()
        self.state.update(water_allocator='r66-coord-v1',water_battery_ready=True,depth_sensor_valid=True)
        self.assertEqual(self.link.trial_readback()['water_controller'],PILOT9)
        self.link.accept(self.state,self.app.server.monitor)
        for trial in (10,11,15,16):
            for low in (.2,.8):
                task=dict(body['water_task'],a_deg=32,min_hz=low,start_hz=.8,max_hz=.8)
                upload=dict(body,trial_id=trial,water_task=task)
                launch=dict(upload,action='water_launch',plan_id=trial)
                self.state.pop('water_plan',None)
                for command in (upload,launch):
                    with self.subTest(trial=trial,min_hz=low,action=command['action']):
                        self.calls.clear()
                        del self.state['water_controller']
                        self.assertIsNone(self.link.trial_readback()['water_controller'])
                        with self.assertRaisesRegex(RuntimeError,'自适应网络'):self.link.command(command)
                        for wrong in ('r66-coord-v1','r66-pilot9-adaptive-v2',True):
                            self.state['water_controller']=wrong
                            with self.assertRaisesRegex(RuntimeError,'自适应网络'):self.link.command(command)
                        self.assertFalse(any(p for _,p in self.calls))
                        self.state['water_controller']=PILOT9
                        self.link.command(command)
                        expected=dict(upload,w4_extra_um=680) if command is upload else dict(action='water_launch',
                                      plan_id=trial,device_id='test',boot_id=31,parameter_revision=4,prior_session=2)
                        self.assertEqual([p for _,p in self.calls if p],[expected])
                    if command is upload:
                        self.state['water_plan']=dict(id=trial,plan_id=trial,wrist=2,weight_mn=70,w4_extra_um=680,task=task)

    def test_pilot9_only_lowers_min_hz_and_is_not_a_task_option(self):
        body=self.staged_request()
        task=dict(body['water_task'],a_deg=32,min_hz=.2)
        for trial in (10,11,15,16):
            check_task(trial,2,dict(task,min_hz=1.5,start_hz=1.5,max_hz=1.5),staged=True)
            for key,value in (('min_hz',.1999),('start_hz',.79),('max_hz',.79),('min_hz',1.51),
                              ('start_hz',1.51),('max_hz',1.51)):
                with self.subTest(trial=trial,key=key,value=value),self.assertRaisesRegex(ValueError,key):
                    check_task(trial,2,dict(task,**{key:value}),staged=True)
            with self.assertRaises(ValueError):
                self.link.command(dict(body,trial_id=trial,water_task=dict(task,water_controller=PILOT9)))
            with self.assertRaises(ValueError):
                self.link.command(dict(body,trial_id=trial,water_task=task,water_controller=PILOT9))
        self.assertFalse(self.calls)

    def test_pilot9_control_binding_leaves_diagnostics_unchanged(self):
        client=ControlClient(None,'test')
        current=dict(device_id='other',boot_id=32)
        body=dict(action='pool_trial_start',device_id='test',boot_id=31)
        for trial in (10,11,15,16):
            for action in ('water_upload','pool_trial_start'):
                with self.assertRaises(BoardSessionChanged):
                    client.arguments(dict(body,action=action,trial_id=trial),current)
        for trial in (5,6,7,12,13,14):
            probe=dict(body,trial_id=trial)
            self.assertEqual(client.arguments(probe,current),dict(probe,**current))

    def test_staged_upload_and_explicit_launch(self):
        from control_catalog import operation
        body=self.staged_request()
        task=body['water_task']
        self.link.save=lambda _:self.fail('plan must not modify saved calibration')
        for patch in (dict(log_enabled=1),dict(ballast_g=True),dict(ballast_g=-1),dict(unexpected=1),dict(b_deg=42),dict(a_deg=46)):
            with self.assertRaises(ValueError):
                self.link.command(dict(body,water_task=dict(task,**patch)))
        self.assertFalse(self.calls)
        self.state['water_task_version']=1
        with self.assertRaises(RuntimeError):self.link.command(body,request_epoch=8)
        self.state['water_task_version']=3
        self.link.command(dict(body,clearance_sha256='outdated',prior_session=1),request_epoch=8)
        wire=self.calls[-1][1]
        self.assertEqual(operation('/api/motion',wire)['operation'],'motion.water_upload')
        self.assertEqual(wire,dict(body,w4_extra_um=680))
        launch=dict(body,action='water_launch',plan_id=7)
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.state['water_plan']=dict(plan_id=7,id=15,wrist=2,weight_mn=70,w4_extra_um=680,prior_session=2,
                                      parameter_revision=4,task=dict(task,yaw_kd=.023299999535))
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.state.update(water_battery_ready=True,depth_sensor_valid=True)
        with self.assertRaises(RuntimeError):self.link.command(launch,request_epoch=7)
        for patch in (dict(plan_id=8),dict(wrist=1,water_task=dict(task,a_deg=42)),dict(weight_mn=71),
                      dict(water_task=dict(task,run_s=60)),dict(water_task=dict(task,log_enabled=True)),
                      dict(water_task=dict(task,ballast_g=30))):
            with self.assertRaises(RuntimeError):self.link.command(dict(launch,**patch))
        self.assertEqual(len([p for _,p in self.calls if p]),1)
        self.link.command(dict(launch,boot_id=30,parameter_revision=1,prior_session=0),request_epoch=8)
        wire=self.calls[-1][1]
        self.assertEqual(operation('/api/motion',wire)['operation'],'motion.water_launch')
        self.assertEqual(wire,dict(action='water_launch',device_id='test',boot_id=31,
                                   parameter_revision=4,prior_session=2,plan_id=7))

        self.calls.clear()
        hover=dict(task,forward_pct=0)
        coord=dict(body,trial_id=16,water_task=hover)
        with self.assertRaises(ValueError):self.link.command(dict(coord,action='pool_trial_start'))
        for patch in (dict(b_deg=39),dict(a_deg=29),dict(yaw_kp=0),dict(forward_pct=.5)):
            with self.assertRaises(ValueError):
                self.link.command(dict(coord,water_task=dict(hover,**patch)))
        with self.assertRaisesRegex(RuntimeError,'协同任务包'):self.link.command(coord)
        self.assertFalse(any(payload for _,payload in self.calls))
        self.state['water_allocator']='r66-coord-v1'
        self.link.command(coord,request_epoch=8)
        self.assertEqual(self.calls[-1][1],dict(coord,w4_extra_um=680))
        start=dict(coord,action='water_launch',plan_id=7)
        with self.assertRaisesRegex(RuntimeError,'板端任务已变化'):self.link.command(start)
        self.state['water_plan'].update(id=16,task=hover)
        self.link.command(start,request_epoch=8)
        self.assertEqual(self.calls[-1][1],wire)

    def test_maneuver_is_strict_optional_and_staged_only(self):
        body=self.staged_request()
        task=body['water_task']
        for value in (0,1,None,'true',[],{}):
            with self.assertRaises(ValueError):
                self.link.command(dict(body,water_task=dict(task,maneuver=value)))
        for trial in (10,11):
            with self.assertRaises(ValueError):
                self.link.command(dict(body,trial_id=trial,water_task=dict(task,maneuver=True)))
        with self.assertRaises(ValueError):self.link.command(dict(body,maneuver=True))
        direct={k:v for k,v in task.items() if k not in ('log_enabled','ballast_g')}
        with self.assertRaises(ValueError):
            self.link.command(dict(body,action='pool_trial_start',water_task=dict(direct,a_deg=32,maneuver=True)))
        self.assertFalse(self.calls)

        off=dict(body,water_task=dict(task,maneuver=False))
        self.link.command(off)
        self.assertEqual([p for _,p in self.calls],[None,dict(body,w4_extra_um=680)])
        self.assertIs(off['water_task']['maneuver'],False)
        self.state.update(water_battery_ready=True,depth_sensor_valid=True,
                          water_plan=dict(id=15,plan_id=7,wrist=2,weight_mn=70,w4_extra_um=680,task=task),
                          water=dict(task=off['water_task']))
        self.link.command(dict(off,action='water_launch',plan_id=7))
        self.assertNotIn('water_task',self.calls[-1][1])
        self.state['water_plan']['task']=off['water_task']
        data=self.link.trial_readback()
        for name in ('water','water_plan'):
            self.assertNotIn('maneuver',data[name]['task'])

    def maneuver_fixture(self):
        body=self.staged_request()
        body['water_task']['maneuver']=True
        self.state.update(water_maneuver='r66-maneuver-v1',water_allocator='r66-coord-v1',
                          water_battery_ready=True,depth_sensor_valid=True)
        self.next_plan=dict(plan_id=9,id=15,wrist=2,weight_mn=70,w4_extra_um=680,prior_session=2,
                            parameter_revision=4,task=dict(body['water_task'],yaw_kd=.023299999535))
        self.mock_upload()
        return body

    def mock_upload(self):
        io=self.app.transport
        def upload(url,path,payload=None,timeout=3):
            result=io(url,path,payload,timeout)
            if payload and payload['action']=='water_upload':
                self.state['water_plan']=copy.deepcopy(self.next_plan)
            return result
        self.app.transport=upload

    def c5_fixture(self):
        body=dict(self.staged_request(),trial_id=16,clearance_sha256=C5_PROOF)
        body['water_task'].update(a_deg=54.9,b_deg=54.9,w480_beta_pct=0,log_enabled=True)
        self.state.update(water_c4=C4_ID,water_c4_sha256=C4_SHA,water_c5=C5_ID,water_c5_proof=C5_PROOF,water_c5_sha256=C5_SHA,
                          protection_enabled=True,overcurrent_stop_supported=True)
        return self.wrist_plan_fixture(body,'1.9.0-n8r8')

    def test_c5_upload_launch_with_current_model_and_fixed_open(self):
        body=self.c5_fixture()
        result=self.link.command(body,request_epoch=8)
        self.assertEqual(result['water_plan']['task']['w480_beta_pct'],0)
        launch=dict(body,action='water_launch',plan_id=9)
        self.state['water_plan']['task']['w480_beta_pct']=1
        with self.assertRaises(RuntimeError):self.link.command(launch,request_epoch=8)
        self.state['water_plan']['task']['w480_beta_pct']=0
        io=self.app.transport
        def start(url,path,payload=None,timeout=3):
            result=io(url,path,payload,timeout)
            if payload and payload['action']=='water_launch':
                water=self.state.pop('water_plan')
                water.update(model_source=C5_ID,model_sha256=C5_SHA)
                self.state.update(pool_trial_state='waiting_placement',parameter_revision=5,water=water,water_s2_us=500)
            return result
        self.app.transport=start
        result=self.link.command(launch,request_epoch=8)
        self.assertEqual(result['water']['model_source'],C5_ID)
        sent=[p for _,p in self.calls if p]
        self.assertEqual([p['action'] for p in sent],['water_upload','water_launch'])
        self.assertEqual(sent[0]['clearance_sha256'],C5_PROOF)
        self.assertNotIn('water_task',sent[1])
        self.state['water_s2_us']=1500
        with self.assertRaisesRegex(RuntimeError,'展腕指令'):
            self.link.read_water_state(dict(launch,w4_extra_um=680),self.app.server.monitor,launched=True)

    def test_c5_refuses_stale_capability_and_legacy_board(self):
        body=self.c5_fixture()
        for bad in (319,481,400.5,True,None):
            b=dict(body,water_task=dict(body['water_task'],c5_up_mn=bad))
            with self.assertRaises(ValueError):self.link.command(b,request_epoch=8)
        for key,value in [('water_c5_proof',WATER_TASK_SHA256),('water_c5_sha256',''),
                          ('water_c5','r66-c5-open-v1'),('water_c5',None),('protection_enabled',None),
                          ('overcurrent_stop_supported',False)]:
            previous=self.state[key]
            self.state[key]=value
            with self.assertRaises(RuntimeError):self.link.command(body,request_epoch=8)
            self.state[key]=previous
        self.app.board['version']='1.8.0-fh4r2'
        with self.assertRaises(RuntimeError):self.link.command(body,request_epoch=8)
        self.assertFalse(any(p for _,p in self.calls))

    def test_route_upload(self):
        body=self.c5_fixture()
        for t in (body['water_task'],self.next_plan['task']):
            t.update(w480_wrist_hz=1,w480_delay_s=1,forward_pct=15,route_kind=1,
                     route_cm=[70,10,80,10],route_yaw=[0,15,-15,0])
        self.state['water_w480_delay']=True
        with self.assertRaisesRegex(RuntimeError,'组合运动'):self.link.command(body,request_epoch=8)
        self.state['water_route']='w480-route-v1'
        for bad in (dict(route_kind=True),dict(route_cm=[70,10,11,10]),dict(route_yaw=[1,2,3,181])):
            with self.assertRaises(ValueError):
                self.link.command(dict(body,water_task={**body['water_task'],**bad}),request_epoch=8)
        result=self.link.command(body,request_epoch=8)
        self.assertEqual(result['water_plan']['task']['route_cm'],[70,10,80,10])

    def test_w480_manual_delay(self):
        body=self.c5_fixture()
        for task in (body['water_task'],self.next_plan['task']):
            task.update(w480_wrist_hz=.9,forward_pct=0,w480_delay_s=8)
        with self.assertRaisesRegex(RuntimeError,'不应期'):
            self.link.command(body,request_epoch=8)
        self.state['water_w480_delay']=True
        for wrong in (0,16,2.5,True,'5',None):
            with self.assertRaises(ValueError):
                self.link.command(dict(body,water_task={**body['water_task'],'w480_delay_s':wrong}),request_epoch=8)
        result=self.link.command(body,request_epoch=8)
        self.assertEqual(result['water_plan']['task']['w480_delay_s'],8)

    def test_full_stroke_frequency_only_and_independent_stop(self):
        body=self.c5_fixture()
        body['water_task'].update(w480_wrist_hz=.9,forward_pct=0,stop_at_end=True)
        self.next_plan['task'].update(w480_wrist_hz=.9,forward_pct=0,stop_at_end=True)
        self.state.update(protection_enabled=False)
        for wrong in (dict(w480_wrist_hz=1.5),dict(w480_wrist_hz=.321),dict(forward_pct=1),
                      dict(wrist_amp_pct=85),dict(stop_at_end=1)):
            with self.assertRaises(ValueError):
                self.link.command(dict(body,water_task={**body['water_task'],**wrong}),request_epoch=8)
        result=self.link.command(body,request_epoch=8)
        self.assertTrue(result['water_plan']['task']['stop_at_end'])
        self.assertEqual(result['water_plan']['task']['w480_wrist_hz'],.9)

    def wrist_fixture(self, **options):
        body=dict(self.staged_request(),trial_id=16)
        task=body['water_task']
        task.update(forward_pct=0,wrist_assist=True,wrist_hz=1.0,wrist_close_pct=20,wrist_hold_pct=9,
                    wrist_amp_pct=85,wrist_reverse=False)
        task.update(options)
        self.state['water_wrist_assist']='r66-wrist-v1'
        return self.wrist_plan_fixture(body,'1.7.0-n8r8')

    def grasp_fixture(self, **options):
        body=dict(self.staged_request(),trial_id=16)
        task=body['water_task']
        task.update(wait_s=20,run_s=60,min_hz=.2,a_deg=42,depth_kp=1,depth_ki=.05,depth_kd=3.8,forward_pct=0,
                    wrist_grasp=True,wrist_reverse=False,grasp_release_cm=20,grasp_close_ms=2000,
                    grasp_travel_cm=80,grasp_auto_release=False,
                    grasp_min_cm=3,
                    grasp_recent_ms=1500,
                    grasp_down_mm_s=12,
                    grasp_stop_mm_s=6,
                    grasp_dwell_ms=800,
                    grasp_band_mm=5,
                    grasp_drift_mm=3,
                    grasp_break_mm_s=20,
                    grasp_margin_cm=3)
        task.update(options)
        self.state['water_wrist_grasp']='r66-wrist-grasp-v3'
        return self.wrist_plan_fixture(body,'1.7.3-n8r8')

    def wrist_plan_fixture(self, body, version):
        self.app.board.update(device_id='test',version=version)
        self.state.update(water_allocator='r66-coord-v1',water_battery_ready=True,depth_sensor_valid=True,water_s2_us=0)
        self.state['config']['channel']=[1,0,4,3]
        self.next_plan=dict(plan_id=9,id=16,wrist=2,weight_mn=70,w4_extra_um=680,prior_session=2,
                            parameter_revision=4,task=dict(body['water_task'],yaw_kd=.023299999535))
        self.mock_upload()
        return body

    def test_grasp_c4_capability_readback_and_closed_lift(self):
        body=self.grasp_fixture(grasp_c4_beta_pct=50,max_hz=1.5,grasp_auto_release=True,log_enabled=True)
        self.state.update(water_c4=C4_ID,water_c4_sha256=C4_SHA,water_c5=C5_ID,water_c5_proof=C5_PROOF,water_c5_sha256=C5_SHA,
                          protection_enabled=True,overcurrent_stop_supported=True)
        with self.assertRaisesRegex(RuntimeError,'C4 抓取'):
            self.link.command(body,request_epoch=8)
        self.assertFalse(any(p for _,p in self.calls))
        self.state['water_grasp_lift']='c4-grasp-v1'
        self.app.board['version']='1.9.2-n8r8'
        self.link.command(body,request_epoch=8)
        self.assertEqual(self.link.trial_readback()['water_grasp_lift'],'c4-grasp-v1')
        wire=dict(body,w4_extra_um=680,action='water_launch',plan_id=9)
        water=dict(self.next_plan,wrist_phase='lift',wrist_pwm_us=2500,network_wrist=1,model_source=C4_ID,model_sha256=C4_SHA)
        self.state.update(water=water,pool_trial_state='running')
        self.link.read_water_state(wire,self.app.server.monitor,launched=True)
        for key,value in (('wrist_phase','seek'),('wrist_pwm_us',500),('model_sha256','invalid')):
            self.state['water']=dict(water,**{key:value})
            with self.assertRaises(RuntimeError):
                self.link.read_water_state(wire,self.app.server.monitor,launched=True)

    def test_grasp_threshold_readback(self):
        body=self.grasp_fixture(grasp_dwell_ms=1200)
        for patch in (dict(grasp_min_cm=80),dict(grasp_down_mm_s=6),dict(grasp_band_mm=2),
                      dict(grasp_stop_mm_s=21),dict(grasp_recent_ms=True),dict(grasp_dwell_ms=99),dict(grasp_dwell_ms=3001)):
            with self.assertRaises(ValueError):
                check_task(16,2,dict(body['water_task'],**patch),staged=True)
        self.link.command(body)
        self.state['water_plan']['task']['grasp_dwell_ms']=800
        with self.assertRaises(RuntimeError):
            self.link.command(dict(body,action='water_launch',plan_id=9))

    def test_grasp_requires_complete_exclusive_staged_task(self):
        body=self.grasp_fixture()
        task=body['water_task']
        for key in ('wrist_grasp','wrist_reverse','grasp_auto_release','grasp_release_cm','grasp_close_ms','grasp_travel_cm'):
            with self.subTest(missing=key),self.assertRaises(ValueError):
                self.link.command(dict(body,water_task={k:v for k,v in task.items() if k!=key}))
            with self.assertRaises(ValueError):
                self.link.command(dict(action='start',config=defaults(),**{key:task[key]}))
        for key,low,high in (('grasp_release_cm',10,100),('grasp_close_ms',1000,6000),('grasp_travel_cm',10,200)):
            for value in (low,high):
                check_task(16,2,dict(task,**{key:value}),staged=True)
            for value in (low-1,high+1,float(low),low+.5,False,None,str(low)):
                with self.subTest(key=key,value=value),self.assertRaises(ValueError):
                    self.link.command(dict(body,water_task=dict(task,**{key:value})))
        for patch in (dict(wrist_grasp=False),dict(wrist_grasp=1),dict(wrist_reverse=True),dict(wrist_reverse=1),
                      dict(grasp_auto_release=0),dict(grasp_auto_release=1),dict(grasp_auto_release=None),
                      dict(grasp_auto_release='false'),dict(forward_pct=1),dict(b_deg=39),dict(maneuver=False),
                      dict(maneuver=True),dict(fast_stroke=True,stroke_ratio=1,lift_ratio=1),dict(wrist_assist=False),
                      dict(wrist_assist=True,wrist_hz=1,wrist_close_pct=20,wrist_hold_pct=9,wrist_amp_pct=85),
                      dict(wrist_variable=True),dict(wrist_aggression=50),dict(wrist_hz=1),dict(wrist_amp_pct=85)):
            with self.subTest(patch=patch),self.assertRaises(ValueError):
                self.link.command(dict(body,water_task=dict(task,**patch)))
        for patch in (dict(trial_id=15),dict(wrist=1),dict(action='pool_trial_start'),dict(wrist_grasp=True)):
            with self.assertRaises(ValueError):self.link.command(dict(body,**patch))
        self.assertFalse(self.calls)

    def test_grasp_upload_launch_and_full_progress_without_assist(self):
        body=self.grasp_fixture(grasp_dwell_ms=100,grasp_close_ms=1200)
        self.state['depth_sensor_m']=.45
        self.assertNotIn('water_wrist_assist',self.state)
        self.assertEqual(self.link.trial_readback()['water_wrist_grasp'],'r66-wrist-grasp-v3')
        upload=self.link.command(body,request_epoch=8)
        self.assertEqual(upload['water_plan'],self.next_plan)
        self.assertIs(upload['water_plan']['task']['grasp_auto_release'],False)
        launch=dict(body,action='water_launch',plan_id=9,water_task=upload['water_plan']['task'])
        io=self.app.transport
        def start(url,path,payload=None,timeout=3):
            result=io(url,path,payload,timeout)
            if payload and payload['action']=='water_launch':
                water=self.state.pop('water_plan')
                del water['parameter_revision'],water['prior_session']
                water.update(wrist_phase='seek',wrist_strokes=0,wrist_pwm_us=500,wrist_trim_mn=0)
                self.state.update(water=water,pool_trial_state='running',session_id=3,parameter_revision=5,active=True)
            return result
        self.app.transport=start
        result=self.link.command(launch,request_epoch=8)
        self.assertFalse(result['motion_state_pending'])
        self.assertEqual(result['water']['task'],self.next_plan['task'])
        self.assertEqual([p for _,p in self.calls if p],[dict(body,w4_extra_um=680),dict(action='water_launch',
                         device_id='test',boot_id=31,parameter_revision=4,prior_session=2,plan_id=9)])
        self.state['water'].update(wrist_phase='arrived',wrist_strokes=1,wrist_pwm_us=2500)
        self.assertEqual(self.link.trial_readback()['water'],self.state['water'])

    def test_grasp_requires_own_capability_and_bound_plan(self):
        body=self.grasp_fixture(grasp_auto_release=True)
        self.state.update(water_wrist_assist='r66-wrist-v1',water_wrist_variable='r66-wrist-variable-v1')
        launch=dict(body,action='water_launch',plan_id=9)
        for command in (body,launch):
            self.state.pop('water_controller')
            with self.assertRaisesRegex(RuntimeError,'自适应网络'):self.link.command(command)
            self.state['water_controller']=PILOT9
            capability=self.state.pop('water_wrist_grasp')
            with self.assertRaisesRegex(RuntimeError,'抓取'):self.link.command(command)
            self.state['water_wrist_grasp']='r66-wrist-v1'
            with self.assertRaisesRegex(RuntimeError,'抓取'):self.link.command(command)
            self.state['water_wrist_grasp']=capability
            self.app.board['version']='1.7.3-s3-tiny'
            with self.assertRaisesRegex(RuntimeError,'V1'):self.link.command(command)
            self.app.board['version']='1.7.3-n8r8'
            self.assertFalse(any(p for _,p in self.calls))
            if command is body:
                self.link.command(body,request_epoch=8)
                self.calls.clear()
        self.state['water_plan']['task']['grasp_auto_release']=False
        changed=dict(body['water_task'],grasp_auto_release=False)
        with self.assertRaisesRegex(RuntimeError,'板端任务已变化'):self.link.command(dict(launch,water_task=changed))
        self.state['water_plan']=self.next_plan
        self.app.server.stop_epoch+=1
        with self.assertRaisesRegex(RuntimeError,'已停止'):self.link.command(launch,request_epoch=9)
        self.assertFalse(any(p for _,p in self.calls))

    def test_grasp_exact_readbacks_and_no_retry(self):
        body=self.grasp_fixture(grasp_auto_release=True)
        good=self.next_plan
        for patch in (dict(wrist_grasp=1),dict(wrist_reverse=True),dict(grasp_release_cm=20.0),
                      dict(grasp_close_ms=2000.0001),dict(grasp_travel_cm=81),dict(grasp_auto_release=1),
                      dict(maneuver=False),dict(wrist_assist=False),dict(b_deg=39.99999),dict(forward_pct=False)):
            self.next_plan=dict(good,task=dict(good['task'],**patch))
            with self.subTest(patch=patch),self.assertRaisesRegex(RuntimeError,'板端任务已变化'):
                self.link.command(body)
            self.state.pop('water_plan')
        self.next_plan=good
        self.link.command(body)
        self.calls.clear()
        water=copy.deepcopy(good)
        del water['task']['grasp_auto_release']
        self.reply=dict(self.state,accepted=True,water=water,water_plan=None,pool_trial_state='waiting_placement')
        launch=dict(body,action='water_launch',plan_id=9)
        with self.assertRaisesRegex(RuntimeError,'抓取启动已受理.*运行任务与上传内容不符.*未重发'):
            self.link.command(launch)
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_launch'])

    def test_wrist_fields_are_exact_staged_and_exclusive(self):
        body=self.wrist_fixture()
        task=body['water_task']
        for key in [k for k in task if k.startswith('wrist_')]:
            with self.subTest(missing=key),self.assertRaises(ValueError):
                self.link.command(dict(body,water_task={k:v for k,v in task.items() if k!=key}))
            with self.assertRaises(ValueError):self.link.command(dict(action='start',config=defaults(),**{key:task[key]}))
        for patch in (dict(wrist_assist=False),dict(wrist_assist=1),dict(wrist_reverse=0),dict(wrist_reverse='false'),
                      dict(wrist_close_pct=9),dict(wrist_close_pct=71),dict(wrist_close_pct=20.5),
                      dict(wrist_hold_pct=-1),dict(wrist_hold_pct=31),dict(wrist_hold_pct=True),
                      dict(wrist_close_pct=70,wrist_hold_pct=21),dict(wrist_amp_pct=0),dict(wrist_amp_pct=101),
                      dict(wrist_amp_pct=85.0),dict(wrist_amp_pct=True),dict(wrist_hz=True),dict(wrist_hz='1'),
                      dict(wrist_hz=.19),dict(wrist_hz=1.51),dict(wrist_hz=.251),dict(wrist_hz=1.00000001),
                      dict(wrist_hz=float('nan')),dict(wrist_hz=float('inf')),dict(forward_pct=1),dict(b_deg=39),
                      dict(maneuver=False),dict(maneuver=True),dict(fast_stroke=True,stroke_ratio=1,lift_ratio=1),
                      dict(wrist_pwm_us=500),dict(depth_target_m=.2)):
            with self.subTest(patch=patch),self.assertRaises(ValueError):
                self.link.command(dict(body,water_task=dict(task,**patch)))
        for patch in (dict(wrist=1),dict(trial_id=15),dict(trial_id=10),dict(trial_id=11),
                      dict(action='pool_trial_start'),dict(wrist_assist=True)):
            with self.assertRaises(ValueError):self.link.command(dict(body,**patch))
        self.assertFalse(self.calls)

    def test_wrist_frequency_grid_survives_float32_board_readback(self):
        body=self.wrist_fixture(wrist_close_pct=60,wrist_hold_pct=30,wrist_amp_pct=1,wrist_reverse=True)
        wire=dict(body,w4_extra_um=680)
        for step in range(20,151):
            hz=step/100
            wire['water_task']['wrist_hz']=hz
            check_task(16,2,wire['water_task'],staged=True)
            self.next_plan['task']['wrist_hz']=struct.unpack('f',struct.pack('f',hz))[0]
            self.assertEqual(check_water_plan(self.next_plan,wire),9)
        for close,hold,amp in ((10,0,100),(70,20,85)):
            check_task(16,2,dict(body['water_task'],wrist_close_pct=close,wrist_hold_pct=hold,wrist_amp_pct=amp),staged=True)

    def test_wrist_v2_current_toggle_keeps_battery_guard(self):
        body=self.wrist_fixture(wrist_delay_s=15,min_hz=.2)
        self.state.update(water_wrist_assist='r66-wrist-v2',protection_enabled=False,
                          water_battery_ready=False,overcurrent_stop_supported=True)
        self.link.command(body)
        launch=dict(body,action='water_launch',plan_id=9)
        with self.assertRaisesRegex(RuntimeError,'电池'):
            self.link.command(launch)
        self.state['water_battery_ready']=True
        self.reply=dict(self.state,accepted=True,pool_trial_state='waiting_placement',water_plan=None,water=self.next_plan)
        self.assertEqual(self.link.command(launch)['water']['task']['wrist_delay_s'],15)

    def test_monitor_only_and_wrist_delay(self):
        body=self.wrist_fixture(wrist_delay_s=15,min_hz=.2)
        for n in (0,True,1.1,16):
            with self.assertRaises(ValueError):
                check_task(16,2,dict(body['water_task'],wrist_delay_s=n),staged=True)
        with self.assertRaisesRegex(RuntimeError,'不应期'):self.link.command(body)
        self.state.update(water_wrist_delay='r66-wrist-delay-v1',protection_enabled=False,
                          external_supply_mode=True,water_battery_ready=False,overcurrent_stop_supported=False)
        self.link.command(body)
        launch=dict(body,action='water_launch',plan_id=9)
        for key in ('depth_sensor_valid','pose_valid'):
            self.state[key]=False
            with self.assertRaises(RuntimeError):self.link.command(launch)
            self.state[key]=True
        self.reply=dict(self.state,accepted=True,pool_trial_state='waiting_placement',water_plan=None,water=self.next_plan)
        self.assertEqual(self.link.command(launch)['water']['task']['wrist_delay_s'],15)

    def test_wrist_aggression_requires_explicit_board_support(self):
        body=self.wrist_fixture(wrist_aggression=0)
        for value in (-1,101,False,None,'75',75.5):
            with self.assertRaises(ValueError):
                check_task(16,2,dict(body['water_task'],wrist_aggression=value),staged=True)
        with self.assertRaisesRegex(RuntimeError,'激进度'):
            self.link.command(body)
        self.state.update(water_wrist_aggression='r66-wrist-aggression-v1')
        self.assertEqual(self.link.trial_readback()['water_wrist_aggression'],'r66-wrist-aggression-v1')
        self.link.command(body)
        self.assertEqual(self.state['water_plan']['task']['wrist_aggression'],0)
        self.state['water_plan']['task']['wrist_aggression']=1
        with self.assertRaises(RuntimeError):
            self.link.command(dict(body,action='water_launch',plan_id=9))

    def test_wrist_variable_is_true_only_and_exclusive_to_assist(self):
        body=self.wrist_fixture(wrist_variable=True)
        task=body['water_task']
        for value in (False,0,1,1.0,None,'true',[],{}):
            with self.subTest(value=value),self.assertRaises(ValueError):
                self.link.command(dict(body,water_task=dict(task,wrist_variable=value)))
        base={k:v for k,v in task.items() if not k.startswith('wrist_')}
        for other in (dict(base,wrist_variable=True),dict(base,maneuver=True,wrist_variable=True),
                      dict(task,wrist_assist=False),dict(task,maneuver=True)):
            with self.assertRaises(ValueError):self.link.command(dict(body,water_task=other))
        for patch in (dict(trial_id=15),dict(wrist=1),dict(action='pool_trial_start'),dict(wrist_variable=True)):
            with self.assertRaises(ValueError):self.link.command(dict(body,**patch))
        with self.assertRaises(ValueError):self.link.command(dict(action='start',config=defaults(),wrist_variable=True))
        self.assertFalse(self.calls)

    def test_wrist_variable_upload_launch_and_full_feedback(self):
        body=self.wrist_fixture(wrist_variable=True)
        self.app.board['version']='1.7.2-n8r8'
        with self.assertRaisesRegex(RuntimeError,'无级收腕'):self.link.command(body)
        self.state['water_wrist_variable']='old'
        with self.assertRaisesRegex(RuntimeError,'无级收腕'):self.link.command(body)
        self.state['water_wrist_variable']='r66-wrist-variable-v1'
        self.assertEqual(self.link.trial_readback()['water_wrist_variable'],'r66-wrist-variable-v1')
        upload=self.link.command(body,request_epoch=8)
        self.assertIs(upload['water_plan']['task']['wrist_variable'],True)
        self.assertNotIn('wrist_aggression',upload['water_plan']['task'])
        launch=dict(body,action='water_launch',plan_id=9)
        del self.state['water_wrist_variable']
        with self.assertRaisesRegex(RuntimeError,'无级收腕'):self.link.command(launch)
        self.state['water_wrist_variable']='r66-wrist-variable-v1'
        water=dict(self.next_plan,wrist_phase='ready',wrist_strokes=0,wrist_pwm_us=500,wrist_trim_mn=0,
                   wrist_close_ms=0,wrist_cycle_ms=0,wrist_stroke_pct=0.0)
        self.reply=dict(self.state,accepted=True,pool_trial_state='waiting_placement',water_plan=None,water=water)
        result=self.link.command(launch,request_epoch=8)
        self.assertEqual(result['water'],water)
        self.assertIn('无级收腕，最快 1.00 Hz',self.app.workspace.events[0]['detail'])
        self.assertEqual([p for _,p in self.calls if p],[dict(body,w4_extra_um=680),dict(action='water_launch',
                         device_id='test',boot_id=31,parameter_revision=4,prior_session=2,plan_id=9)])
        water.update(wrist_phase='close',wrist_close_ms=314,wrist_cycle_ms=1114,wrist_stroke_pct=55.7)
        self.state.update(water=water,water_plan=None,active=True,pool_trial_state='running',session_id=3)
        self.assertEqual(self.link.trial_readback()['water'],water)

    def test_wrist_variable_pilot9_loss_during_readback_never_retries(self):
        body=self.wrist_fixture(wrist_variable=True,min_hz=.2)
        self.state['water_wrist_variable']='r66-wrist-variable-v1'
        receipt=self.reply
        self.reply=dict(self.state,**receipt,water_controller=None,water_plan=self.next_plan)
        with self.assertRaisesRegex(RuntimeError,'自适应网络'):self.link.command(body)
        launch=dict(body,action='water_launch',plan_id=9)
        with self.assertRaisesRegex(RuntimeError,'本站上传回读'):self.link.command(launch)
        self.state.pop('water_plan')
        self.reply=receipt
        self.link.command(body)
        self.reply=dict(self.state,accepted=True,water_controller='old',pool_trial_state='running',water=self.next_plan)
        with self.assertRaisesRegex(RuntimeError,'已受理.*自适应网络.*未重发'):self.link.command(launch)
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_upload','water_upload','water_launch'])

    def test_wrist_variable_cannot_be_downgraded_at_any_readback(self):
        body=self.wrist_fixture(wrist_variable=True,wrist_aggression=0)
        self.state['water_wrist_variable']='r66-wrist-variable-v1'
        with self.assertRaisesRegex(RuntimeError,'激进度'):self.link.command(body)
        self.assertFalse(any(p for _,p in self.calls))
        self.state['water_wrist_aggression']='r66-wrist-aggression-v1'
        good=self.next_plan
        fixed=dict(good['task'])
        del fixed['wrist_variable']
        for task in (fixed,dict(fixed,wrist_variable=False),dict(fixed,wrist_variable=1)):
            self.next_plan=dict(good,task=task)
            with self.assertRaisesRegex(RuntimeError,'板端任务已变化'):self.link.command(body)
            self.state.pop('water_plan')
        self.next_plan=good
        self.link.command(body)
        self.calls.clear()
        launch=dict(body,action='water_launch',plan_id=9)
        self.state['water_plan']['task']=fixed
        for request in (launch,dict(launch,water_task=fixed)):
            with self.assertRaisesRegex(RuntimeError,'板端任务已变化'):self.link.command(request)
        self.state['water_plan']=good
        self.reply=dict(self.state,accepted=True,pool_trial_state='running',water=dict(good,task=fixed))
        with self.assertRaisesRegex(RuntimeError,'已受理.*运行任务与上传内容不符.*未重发'):self.link.command(launch)
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_launch'])

    def test_wrist_upload_launch_and_dynamic_s2_readback(self):
        body=self.wrist_fixture(wrist_hz=.29,ballast_g=None)
        self.next_plan['task']['wrist_hz']=.28999999165534973
        self.link.save=lambda _:self.fail('no calibration or motion draft writes')
        self.state.update(water_battery_ready=False,depth_sensor_valid=False)
        upload=self.link.command(body,request_epoch=8)
        self.assertFalse(upload['motion_state_pending'])
        self.assertEqual(upload['water_plan'],self.next_plan)
        self.assertNotIn('wrist_variable',upload['water_plan']['task'])
        data=self.link.trial_readback()
        self.assertEqual(data['water_wrist_assist'],'r66-wrist-v1')
        self.assertEqual(data['water_plan'],self.next_plan)
        launch=dict(body,action='water_launch',plan_id=9,water_task=dict(body['water_task'],
                    yaw_kd=data['water_plan']['task']['yaw_kd']))
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.state.update(water_battery_ready=True,depth_sensor_valid=True)
        io=self.app.transport
        def start(url,path,payload=None,timeout=3):
            result=io(url,path,payload,timeout)
            if payload and payload['action']=='water_launch':
                water=self.state.pop('water_plan')
                del water['parameter_revision'],water['prior_session']
                water.update(wrist_phase='ready',wrist_strokes=0,wrist_pwm_us=0,wrist_trim_mn=0)
                self.state.update(parameter_revision=5,pool_trial_state='waiting_placement',water=water)
            return result
        self.app.transport=start
        result=self.link.command(launch,request_epoch=8)
        self.assertFalse(result['motion_state_pending'])
        self.assertEqual(result['water']['task'],self.next_plan['task'])
        self.assertIn('手动停止',self.app.workspace.events[0]['detail'])
        self.assertEqual([p for _,p in self.calls if p],[dict(body,w4_extra_um=680),dict(action='water_launch',
                           device_id='test',boot_id=31,parameter_revision=4,prior_session=2,plan_id=9)])
        self.state.update(active=True,pwm_enabled=True,pool_trial_state='running',session_id=3)
        for phase,pwm,count in [('prepare',500,0),('close',1599,0),('hold',2200,0),('open',1320,0),('recover',500,1)]:
            self.state['water'].update(wrist_phase=phase,wrist_pwm_us=pwm,wrist_strokes=count,wrist_trim_mn=3.5)
            self.assertEqual(self.link.trial_readback()['water'],self.state['water'])
        self.assertTrue(all(path=='/api/motion' for path,_ in self.calls))

    def test_wrist_needs_v1_capability_and_same_board_on_upload_and_launch(self):
        body=self.wrist_fixture(log_enabled=True,wrist_reverse=True)
        for command in (body,dict(body,action='water_launch',plan_id=9)):
            if command['action']=='water_launch':
                self.link.command(body)
                self.calls.clear()
            for key,value in [('water_controller',None),('water_wrist_assist',None),('water_wrist_assist','old'),('water_allocator',None),
                              ('water_task_version',2),('water_task_sha256','old'),('device_id','other'),
                              ('boot_id',32),('session_id',3),('parameter_revision',5)]:
                with self.subTest(key=key,action=command['action']):
                    before=self.state[key]
                    self.state[key]=value
                    with self.assertRaises(RuntimeError):self.link.command(command)
                    if key=='device_id':
                        with self.assertRaises(RuntimeError):self.link.trial_readback()
                    self.state[key]=before
            self.app.board['version']='1.7.0-s3-tiny'
            with self.assertRaisesRegex(RuntimeError,'V1'):self.link.command(command)
            self.app.board['version']='1.7.0-n8r8'
            with self.assertRaises(RuntimeError):self.link.command(dict(command,clearance_sha256='other'))
            self.assertFalse(any(p for _,p in self.calls))

    def test_wrist_plan_cannot_be_replaced_or_reused(self):
        body=self.wrist_fixture()
        launch=dict(body,action='water_launch',plan_id=9)
        good=self.next_plan
        self.state['water_plan']=good
        with self.assertRaises(RuntimeError):self.link.command(launch)
        with self.assertRaises(RuntimeError):self.link.command(body)
        for patch in (dict(wrist_hz=1.01),dict(wrist_reverse=0),dict(wrist_assist=1),dict(wrist_amp_pct=85.00001),
                      dict(wrist_close_pct=21),dict(wrist_hold_pct=8),dict(maneuver=False)):
            self.state.pop('water_plan',None)
            self.next_plan=dict(good,task=dict(good['task'],**patch))
            with self.subTest(patch=patch),self.assertRaises(RuntimeError):self.link.command(body)
        self.state.pop('water_plan')
        self.next_plan=good
        self.link.command(body)
        self.state['water_plan']['task']['wrist_reverse']=True
        with self.assertRaises(RuntimeError):self.link.command(launch)
        with self.assertRaises(RuntimeError):self.link.command(dict(launch,water_task=dict(body['water_task'],wrist_reverse=True)))
        self.state['water_plan']=good
        self.link.command(dict(action='stop'))
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.assertFalse(any(p and p['action']=='water_launch' for _,p in self.calls))

    def test_wrist_launch_requires_actual_water_task_and_never_retries(self):
        body=self.wrist_fixture()
        self.link.command(body)
        self.state['water']=dict(self.next_plan,task=dict(self.next_plan['task'],wrist_amp_pct=70))
        io=self.app.transport
        def mismatch(url,path,payload=None,timeout=3):
            result=io(url,path,payload,timeout)
            if payload:self.state.update(pool_trial_state='running',session_id=3,parameter_revision=5)
            return result
        self.app.transport=mismatch
        launch=dict(body,action='water_launch',plan_id=9)
        with self.assertRaisesRegex(RuntimeError,'已受理.*未重发'):self.link.command(launch)
        self.state.update(pool_trial_state='idle',session_id=2,parameter_revision=4)
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_upload','water_launch'])

    def test_wrist_station_stop_invalidates_staged_launch(self):
        body=self.wrist_fixture()
        self.link.command(body,request_epoch=8)
        self.app.server.stop_epoch+=1
        with self.assertRaisesRegex(RuntimeError,'已停止'):
            self.link.command(dict(body,action='water_launch',plan_id=9),request_epoch=9)
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_upload'])

    def test_wrist_control_client_never_retargets_verified_upload(self):
        self.check_wrist_upload_binding(self.wrist_fixture())

    def test_grasp_control_client_never_retargets_verified_upload(self):
        self.check_wrist_upload_binding(self.grasp_fixture())

    def check_wrist_upload_binding(self, body):
        for mismatch in (dict(device_id='other'),dict(boot_id=32)):
            status=dict(protocol='dumbo_control_v1',device_id='test',boot_id=31,ready=True,revision=1)
            status.update(mismatch)
            def raw(path,payload=None,**kwargs):
                self.assertIsNone(payload)
                return status
            client=ControlClient(raw,'test')
            client.set_fast_state(status)
            for send in (client.send,client.send_fast):
                with self.assertRaises(BoardSessionChanged):send('/api/motion',body)
            ordinary=dict(body,water_task=dict(forward_pct=0))
            with self.assertRaises(BoardSessionChanged):client.arguments(ordinary,status)

    def test_wrist_rejects_wrong_device_on_receipt_or_control_readback(self):
        body=self.wrist_fixture()
        self.reply['device_id']='other'
        with self.assertRaisesRegex(RuntimeError,'回执设备'):self.link.command(body)
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_upload'])
        client=ControlClient(lambda *a,**k:dict(self.state,device_id='other'),'test')
        for op in ('motion.water_upload','motion.water_launch'):
            with self.assertRaisesRegex(RuntimeError,'回读设备'):
                client.readback('/api/motion',op,dict(device_id='test',boot_id=31),{})

    def test_fast_stroke_requires_explicit_logging_and_supported_open_wrist(self):
        body=self.maneuver_fixture()
        task=body['water_task']
        task.update(fast_stroke=True,log_enabled=True,stroke_ratio=2,lift_ratio=1.5)
        for bad in (dict(fast_stroke=1),dict(fast_stroke=False),dict(fast_stroke=None),
                    dict(stroke_ratio=True),dict(stroke_ratio=.99),dict(stroke_ratio=2.01),
                    dict(lift_ratio=None),dict(lift_ratio=1.81),dict(lift_ratio='1.2'),
                    dict(maneuver=False),dict(log_enabled=False)):
            with self.assertRaises(ValueError):self.link.command(dict(body,water_task=dict(task,**bad)))
        with self.assertRaises(ValueError):self.link.command(dict(body,wrist=1))
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.assertFalse(any(p for _,p in self.calls))
        self.state['water_fast_stroke']='r66-fast-v1'
        self.next_plan['task'].update(log_enabled=True)
        with self.assertRaises(RuntimeError):self.link.command(body)
        self.next_plan.update(plan_id=10,task=dict(task))
        self.link.command(body)
        self.assertIs(self.link.trial_readback()['water_plan']['task']['fast_stroke'],True)
        launch=dict(body,action='water_launch',plan_id=10)
        self.state.pop('water_fast_stroke')
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.state['water_fast_stroke']='r66-fast-v1'
        self.state['water_plan']['task']['fast_stroke']=1
        with self.assertRaises(RuntimeError):self.link.command(launch)
        self.assertFalse(any(p and p['action']=='water_launch' for _,p in self.calls))
        self.next_plan.update(plan_id=11)
        self.link.command(body)
        self.link.command(dict(launch,plan_id=11))
        self.assertEqual(self.calls[-1][1]['action'],'water_launch')

    def test_maneuver_upload_readback_then_launch_only_verified_plan(self):
        body=self.maneuver_fixture()
        for number,(trial,forward,wrist) in enumerate(((15,65,2),(16,0,1),(16,65,2)),9):
            with self.subTest(trial=trial,forward=forward):
                self.calls.clear()
                body.update(trial_id=trial,wrist=wrist)
                body['water_task'].update(forward_pct=forward,b_deg=30 if trial==16 and forward else 40)
                self.next_plan.update(id=trial,plan_id=number,wrist=wrist,w4_extra_um=680 if wrist==2 else 0,
                                      task=dict(body['water_task'],yaw_kd=.023299999535))
                self.link.command(body,request_epoch=8)
                wire=dict(body,w4_extra_um=680) if wrist==2 else body
                self.assertEqual([p for _,p in self.calls],[None,wire,None])
                data=self.link.trial_readback()
                self.assertEqual(data['water_maneuver'],'r66-maneuver-v1')
                self.assertEqual(data['water_allocator'],'r66-coord-v1')
                self.assertIs(data['water_plan']['task']['maneuver'],True)
                launch=dict(body,action='water_launch',plan_id=number)
                self.link.command(launch,request_epoch=8)
                self.assertEqual([p for _,p in self.calls[-2:]],[None,dict(action='water_launch',
                    device_id='test',boot_id=31,parameter_revision=4,prior_session=2,plan_id=number)])
                with self.assertRaises(RuntimeError):self.link.command(launch)
                self.assertEqual(sum(p is not None for _,p in self.calls),2)

    def test_maneuver_requires_fresh_capability_and_same_session(self):
        body=self.maneuver_fixture()
        body['trial_id']=self.next_plan['id']=16
        launch=dict(body,action='water_launch',plan_id=9)
        for command in (body,launch):
            if command is launch:
                self.link.command(body)
                self.calls.clear()
            for key,value in [('water_controller','old'),('water_maneuver',None),('water_maneuver','r66-maneuver-v2'),
                              ('water_allocator','old'),('water_task_sha256','wrong'),('water_task_version',2),
                              ('device_id','other'),('boot_id',32),('session_id',3),('parameter_revision',5)]:
                with self.subTest(key=key,action=command['action']):
                    before=self.state.pop(key)
                    if value is not None:self.state[key]=value
                    with self.assertRaises(RuntimeError):self.link.command(command)
                    self.state[key]=before
            self.assertFalse(any(p for _,p in self.calls))

    def test_maneuver_rejects_unchanged_or_mismatched_upload_readback(self):
        body=self.maneuver_fixture()
        good=self.next_plan
        task=good['task']
        old={k:v for k,v in task.items() if k!='maneuver'}
        for bad in (None,dict(good,plan_id=True),dict(good,plan_id=0),dict(good,prior_session=3),
                    dict(good,parameter_revision=5),dict(good,weight_mn=80),dict(good,task=old),
                    *(dict(good,task=dict(task,**patch)) for patch in (dict(maneuver=False),dict(maneuver=1),
                        dict(run_s=38),dict(log_enabled=0),dict(extra=1)))):
            self.state.pop('water_plan',None)
            self.next_plan=bad
            self.calls.clear()
            with self.assertRaises(RuntimeError):self.link.command(body)
            self.assertEqual([p for _,p in self.calls],[None,dict(body,w4_extra_um=680),None])
        self.state['water_plan']=self.next_plan=good
        with self.assertRaises(RuntimeError):self.link.command(body)
        with self.assertRaises(RuntimeError):self.link.command(dict(body,action='water_launch',plan_id=9))
        self.assertFalse(any(p and p['action']=='water_launch' for _,p in self.calls))

    def test_maneuver_launch_rejects_replaced_plan_even_if_request_also_changed(self):
        body=self.maneuver_fixture()
        self.link.command(body)
        launch=dict(body,action='water_launch',plan_id=9)
        task=body['water_task']
        old={k:v for k,v in task.items() if k!='maneuver'}
        for replacement in (old,dict(task,maneuver=False),dict(task,depth_kp=.9)):
            self.state['water_plan']['task']=replacement
            with self.assertRaises(RuntimeError):self.link.command(launch)
            with self.assertRaises(RuntimeError):self.link.command(dict(launch,water_task=replacement))
        self.state['water_plan'].update(task=task,plan_id=10)
        with self.assertRaises(RuntimeError):self.link.command(dict(launch,plan_id=10))
        self.state['water_plan'].update(task=old,plan_id=8)
        with self.assertRaises(RuntimeError):self.link.command(dict(launch,water_task=old,plan_id=8))
        self.assertEqual(sum(p is not None for _,p in self.calls),1)

    def test_maneuver_upload_interrupted_by_stop_or_capability_loss(self):
        body=self.maneuver_fixture()
        io=self.app.transport
        def interrupt(url,path,payload=None,timeout=3):
            result=io(url,path,payload,timeout)
            if payload and payload['action']=='water_upload':
                if self.app.server.stop_epoch==8:
                    with self.assertRaises(RuntimeError):self.link.command(body)
                    self.app.server.stop_epoch+=1
                    self.link.command(dict(action='stop'))
                else:
                    self.state.pop('water_maneuver')
            return result
        self.app.transport=interrupt
        with self.assertRaisesRegex(RuntimeError,'停止'):self.link.command(body,request_epoch=8)
        self.next_plan['plan_id']=10
        with self.assertRaisesRegex(RuntimeError,'机动能力'):self.link.command(body,request_epoch=9)
        self.state['water_maneuver']='r66-maneuver-v1'
        with self.assertRaises(RuntimeError):self.link.command(dict(body,action='water_launch',plan_id=10))
        self.assertEqual([p['action'] for _,p in self.calls if p],['water_upload','stop','water_upload'])

    def test_one_click_tasks_no_identification_or_nvs(self):
        task=dict(wait_s=20,run_s=60,min_hz=.8,start_hz=1,max_hz=1.5,a_deg=33.75,b_deg=40,
                  depth_kp=.68,depth_ki=.13,depth_kd=.95,yaw_kp=.054,yaw_kd=.0233,yaw_pct=80,forward_pct=65)
        body=dict(action='pool_trial_start',trial_id=15,confirm_water='r66_wrist_k4b',water_task=task,
                  clearance_sha256=WATER_CLEARANCE,device_id='test',boot_id=31,wrist=2,weight_mn=80,
                  parameter_revision=1,prior_session=0)
        self.state.update(active=False,pwm_enabled=False,water_protocol='r66_wrist_k4b',water_rest_ms=9900,
                          water_task_version=1,water_direct_id=15,water_pressure_hz=10,water_pressure_measured_hz=7.99,
                          water_direct_mode='r66_fixed_heading_60s_v1',water_direct_duration_s=60,
                          water_clearance_sha256=WATER_CLEARANCE,water_max_hz=1.5,parameter_revision=1,
                          pool_trial_state='idle',session_id=0,water_battery_ready=True,depth_sensor_valid=True)
        self.link.save=lambda _:self.fail('task must not write draft')
        self.app.require_live=lambda:self.app.server.monitor.url
        for changes in [dict(wait_s=0),dict(run_s=121),dict(max_hz=1.51),dict(a_deg=34),dict(b_deg=39),
                        dict(yaw_kp=0),dict(extra=2),dict(depth_kp=float('nan')),dict(yaw_pct=True)]:
            with self.assertRaises(ValueError):self.link.command(dict(body,water_task=dict(task,**changes)))
        for changes in [dict(clearance_checked=True),dict(trial_id=13),dict(w4_extra_mm=.1)]:
            with self.assertRaises(ValueError):self.link.command(dict(body,**changes))
        self.assertFalse(self.calls)
        self.app.server.stop_epoch=1
        for trial in (10,11,15):
            with self.assertRaisesRegex(RuntimeError,'自适应网络'):
                self.link.command(dict(body,trial_id=trial))
        self.state['water_controller']=PILOT9
        with self.assertRaises(RuntimeError):self.link.command(body,request_epoch=0)
        self.assertFalse(any(payload for _,payload in self.calls))
        self.link.command(body,request_epoch=1)
        self.assertEqual(self.calls[-1][1],dict(body,w4_extra_um=680))
        for trial in (10,11,15):
            changed=dict(body,trial_id=trial,wrist=1,water_task=dict(task,a_deg=42,max_hz=1.25,run_s=11))
            self.link.command(changed)
            self.assertEqual(self.calls[-1][1],changed)
        self.assertEqual(self.link.trial_readback()['water_task_version'],1)
        self.app.board['boot_id']=32
        with self.assertRaises(RuntimeError):self.link.trial_readback()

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
        for trial_id in [10,11]:
            with self.assertRaisesRegex(RuntimeError,'自适应网络'):self.link.command(dict(body,trial_id=trial_id))
        self.state['water_controller']=PILOT9
        for trial_id in [10,11]:
            self.link.command(dict(body,trial_id=trial_id))
            self.assertEqual(self.calls[-1][1],dict(wire,trial_id=trial_id,w4_extra_um=680))
        del self.state['water_controller']
        for trial_id in [12,13,14]:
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
        self.reply['boot_id']=32
        self.link.command(dict(action='start', boot_id=31, config=defaults()))
        self.assertEqual(len(self.calls), 2)
        self.assertIsNone(self.calls[0][1])
        self.assertEqual(self.calls[1][1]['boot_id'],32)


if __name__ == '__main__':
    unittest.main()
