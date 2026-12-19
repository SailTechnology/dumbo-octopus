"""Meter-frame, controller and supervision tests. No physical devices or sockets."""
import copy
import hashlib
import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import app  # Install the station's production optics import path.
from tools.check_vertical_loop import fixture, light_windows
from tools.score_static_height import score
from pool_hold import PoolHold
from pool_test import profile
from optical_codes import decode
from vertical_hold import VerticalPID, vertical_observation


def frame(t=10., z=.52):
    return dict(active=True,config_ready=True,mode='moving_eyes',initializing=False,run_id='fixture',
        imu_age_s=.01,recording=True,stream=dict(boot_id=9,epoch='9:1:1',
        diagnostics=dict(fusion_ready=True,sample_age_s=.01,device_id='test')),
        estimate=dict(initialized=True,needs_reinitialize=False,epoch='9:1:1',prediction_only=False,
        time_s=t,optical_age_s=.45,last_optical_time_s=t-.45,geometry_measurement_time_span_s=0.,
        vertical_sensitivity_rad_m=.4,eye_quality={'eye0':dict(valid=True,time_s=t-.45,
        beacon_ids=['beacon2','beacon6'])},p_m=[2.,1.,z],v_mps=[0,0,0],
        position_std_m=[.02]*3,velocity_std_mps=[.02]*3))


class PIDTests(unittest.TestCase):
    def test_floor_referenced_ascent_descent_and_velocity_damping(self):
        h=VerticalPID(.55)
        d=VerticalPID(.45)
        for t in range(18):
            a=h.step(t/5,.50,0)
            b=d.step(t/5,.50,0)
            self.assertAlmostEqual(a['hz']-.75,.75-b['hz'])
        self.assertGreater(a['hz'],.75)
        self.assertLess(b['hz'],.75)
        self.assertAlmostEqual(b['error_m'],-.05)
        for t in range(18,40):
            a=h.step(t/5,.55,.10)
        self.assertLess(a['d_hz'],0);self.assertLess(a['hz'],.75)

    def test_no_windup_slew_and_recovery(self):
        pid=VerticalPID(.55,ki=.12)
        last=.75
        for i in range(60):
            row=pid.step(i*.2,.15,0)
            self.assertLessEqual(abs(row['hz']-last),.0080001);last=row['hz']
        self.assertEqual(row['hz'],.85);self.assertEqual(row['i_hz'],0)
        self.assertGreater(row['rail_time_s'],4)
        for i in range(60,80):row=pid.step(i*.2,.60,0)
        self.assertLess(row['hz'],.75)
        with self.assertRaises(ValueError):pid.step(15.8,.6,0)
        for bad in (float('nan'),True,-.2,float('inf')):
            with self.assertRaises(ValueError):VerticalPID(bad)

    def test_vertical_quality_fails_closed(self):
        s=frame()
        self.assertEqual(vertical_observation(s)['lamps'],['beacon2','beacon6'])
        for key,value in [('prediction_only',True),('p_m',[0,0,float('nan')]),('optical_age_s',1.4),
                ('position_std_m',[0,0,.07]),('velocity_std_mps',[0,0,.15]),
                ('epoch','different'),('vertical_sensitivity_rad_m',.01),('geometry_measurement_time_span_s',.5)]:
            x=copy.deepcopy(s);x['estimate'][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):vertical_observation(x)
        x=copy.deepcopy(s)
        for eye in ('eye0','eye1'):
            x['estimate']['eye_quality'][eye]=dict(valid=True,time_s=9.6,beacon_ids=['beacon2'])
        with self.assertRaises(ValueError):vertical_observation(x)
        x=copy.deepcopy(s);x['imu_age_s']=.20;x['stream']['diagnostics']['sample_age_s']=.18
        with self.assertRaises(ValueError):vertical_observation(x)


class SupervisionTests(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory();self.addCleanup(tmp.cleanup)
        self.t=10.;self.s=frame()
        p=profile();cfg={'optical':{'decoder':{'window_s':.75},'eyes':{'eye0':{'hardware_eye_index':0}}}}
        sampling=patch('pool_hold.inspect_sampling',return_value={'ready':True,'issues':[],'eyes':[{'eye':0,'rate_hz':200}]})
        self.sampling=sampling.start();self.addCleanup(sampling.stop)
        station=NS(draft={'pool':p,'installation':'moving_eyes','beacons':p['beacons']},
                   revision=1,lock=app.threading.RLock(),export=lambda _:cfg)
        self.s['config_hash']=hashlib.sha256(json.dumps(cfg,sort_keys=True).encode()).hexdigest()
        self.motion=dict(active=True,fresh=True,pwm_enabled=True,pool_frequency_available=True,
            pool_frequency_expired=False,pool_sample_ms=0,pose_valid=True,body_rpy_deg=[0,0,0],
            saturated=False,device_id='test',protocol='dumbo_motion_v1',boot_id=9,session_id=7,
            parameter_revision=4,config=dict(frequency_hz=.75,channel=[0,1,2,3],inertial_assist=False))
        def send(url,route,payload,timeout):
            self.assertEqual((url,route,payload['action']),('fixture','/api/motion','pool_frequency'))
            return {**self.motion,'accepted':True,'pool_frequency_active':True,
                    'pool_sample_ms':payload['sample_ms'],'pool_target_hz':payload['frequency_hz']}
        self.a=NS(device_id='test',source='live',workspace=NS(store=NS(root=Path(tmp.name))),
            transport=Mock(side_effect=send),motion=NS(snapshot=lambda:copy.deepcopy(self.motion),
            accept=lambda r,m:self.motion.update(r)),server=NS(station=station,stop_epoch=0,
            monitor=NS(url='fixture',fusion=NS(snapshot=lambda:copy.deepcopy(self.s)))),
            beacon=Mock())
        self.a.beacon.snapshot.return_value=dict(connected=True,target={'device_id':'lamp'},
            status={'running':True,'device_id':'lamp'})
        self.h=PoolHold(self.a,clock=lambda:self.t)
        self.addCleanup(self.h.finish)
        self.body=dict(z_reference='pool_floor_z_up',target_z_m=.58,trim_hz=.75,delivery='actuate',
            confirm_tether_trim=True,boot_id=9,session_id=7,parameter_revision=4,duration_s=15)

    def step(self):
        self.t=round(self.t+.2,3)
        self.s['estimate']=frame(self.t)['estimate'];self.h.step()

    def running(self):
        self.h.start(self.body)
        for _ in range(6):self.step()
        self.assertGreater(self.h.state['applied'],0,self.h.state)

    def test_observe_is_read_only_and_persistent_log(self):
        self.body['delivery']='shadow';self.h.start(self.body)
        for _ in range(8):self.step()
        self.assertEqual(self.h.state['phase'],'shadow')
        self.h.finish()
        log=[json.loads(line) for line in Path(self.h.state['log']).read_text(encoding='utf8').splitlines()]
        self.assertTrue(any(r['kind']=='decision' and r['hz']>.75 for r in log))
        self.assertEqual(log[-1]['applied'],0);self.a.transport.assert_not_called()
        scored=score(log,.50)
        self.assertAlmostEqual(scored['rms_mm'],20);self.assertAlmostEqual(scored['bias_mm'],20)
        self.assertIsNone(score(log,.50,99.)['rms_mm'])

    def test_only_bounded_session_writes_and_lost_light_latches(self):
        self.running()
        cmd=self.a.transport.call_args.args[2]
        self.assertEqual((cmd['boot_id'],cmd['session_id'],cmd['parameter_revision']),(9,7,4))
        self.assertLessEqual(cmd['frequency_hz'],.85)
        before=self.a.transport.call_count
        self.s['estimate']['prediction_only']=True;self.h.step();self.step()
        self.assertFalse(self.h.state['active']);self.assertEqual(self.a.transport.call_count,before)

    def test_ruler_score_distinguishes_prediction_other_rejections_and_missing_data(self):
        rows=[dict(kind='start',delivery='shadow',z_reference='pool_floor_z_up')]
        for t,no_fix in ((.2,False),(.4,True),(.6,True),(.8,False),(3.,True),(3.2,True)):
            rows.append(dict(kind='rejected',elapsed_s=t,prediction_only=no_fix))
        rows.append(dict(kind='end',applied=0))
        result=score(rows,.50)
        self.assertIsNone(result['rms_mm'])
        self.assertEqual((result['longest_rejection_observed_s'],result['longest_prediction_only_observed_s'],
                          result['max_status_gap_s']),(.6,.2,2.2))

    def test_roll_is_observed_not_a_stop_condition(self):
        self.motion['body_rpy_deg']=[75,0,0]
        self.running()
        self.motion['body_rpy_deg']=[-120,0,0]
        self.step()
        self.assertTrue(self.h.state['active'])
        self.h.finish()

    def test_capture_session_stop_reboot_and_uncertain_write(self):
        for key in ('recording','stop','reboot','fusion_restart','tilt','expired','revision','receipt'):
            with self.subTest(key=key):
                old_s,old_m=copy.deepcopy(self.s),copy.deepcopy(self.motion)
                self.running();calls=self.a.transport.call_count
                if key=='recording':self.s['recording']=False
                if key=='stop':self.a.server.stop_epoch+=1
                if key=='reboot':self.s['stream']['boot_id']=99
                if key=='fusion_restart':self.s['run_id']='restart'
                if key=='tilt':self.motion['body_rpy_deg']=[0,21,0]
                if key=='expired':self.motion['pool_frequency_expired']=True
                if key=='revision':self.motion['parameter_revision']+=1
                if key=='receipt':self.a.transport.side_effect=TimeoutError('no ack')
                self.step();self.step()
                self.assertFalse(self.h.state['active'])
                self.assertEqual(self.a.transport.call_count,calls+int(key=='receipt'))
                self.s,self.motion=old_s,old_m

    def test_no_unconfirmed_legacy_or_wrong_layout_actuation(self):
        for changes in ({'confirm_tether_trim':False},{'session_id':8},{'target_z_m':.09},{'target_z_m':.35}):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                self.h.start({**self.body,**changes})
        self.motion['pool_frequency_available']=False
        with self.assertRaises(ValueError):self.h.start(self.body)
        self.a.server.station.draft['beacons'][3]['channel']=4
        with self.assertRaises(ValueError):self.h.start({**self.body,'delivery':'shadow'})
        self.a.transport.assert_not_called()

    def test_low_measured_eye_rate_prevents_arm(self):
        self.sampling.return_value['eyes'][0]['rate_hz']=80
        with self.assertRaisesRegex(ValueError,'采样率'):self.h.start(self.body)
        self.a.transport.assert_not_called()

    def test_new_target_cannot_silently_reinterpret_old_surface_depth(self):
        for old in (dict(mode='depth',target_m=.52,surface_z_m=1.10),dict(z_reference='surface'),
                    dict(target_z_m=None),dict(target_z_m=1.41)):
            with self.subTest(old=old),self.assertRaises(ValueError):
                self.h.start({**self.body,**old})
        self.h.start({**self.body,'target_z_m':.47})
        for _ in range(8):self.step()
        self.assertGreater(self.h.state['applied'],0)
        self.assertLess(self.h.state['last']['hz'],.75)
        rows=[json.loads(line) for line in Path(self.h.state['log']).read_text(encoding='utf8').splitlines()]
        self.assertEqual(rows[0]['z_reference'],'pool_floor_z_up')
        self.assertEqual(rows[0]['target_z_m'],.47)
        self.assertNotIn('surface_z_m',rows[0])
        self.assertNotIn('depth_m',self.h.state['last'])


class OpticalReplayTests(unittest.TestCase):
    def test_raw_quadrants_decode_each_physical_lamp_and_all_six(self):
        runtime,lamps=fixture()
        frequencies=[b['frequency_hz'] for b in lamps]
        # Independent wiring fixture; do not derive the expected physical ID from the decoder slot.
        wiring={1:8.,2:13.,3:18.,5:22.5,6:28.5,7:33.}
        for ids in [(),*((i,) for i in wiring),tuple(wiring)]:
            with self.subTest(physical_lamps=ids):
                frames=[]
                for n in range(153):
                    times=[1_000_000+n*5000+ch*110 for ch in range(4)]
                    volts=[1.20-amp*sum(math.sin(2*math.pi*wiring[i]*t/1e6) for i in ids)
                           for amp,t in zip((.007,.006,.004,.005),times)]
                    frames.append(dict(eye=0,seq=n,read_us_ch=times,
                                       raw=[round(v/2.8*8388608) for v in volts]))
                decoded=decode(frames,eye=0,window_s=.75,frequencies=frequencies)
                self.assertTrue(decoded['valid'],decoded['reason'])
                obs=runtime.adapter.from_decoded(decoded,'eye0','synthetic_epoch')['observations']
                self.assertEqual({o['beacon_id'] for o in obs if o['valid']},{f'beacon{i}' for i in ids})

    def test_real_delayed_fusion_with_sparse_ids_then_blackout(self):
        # Invented pair of horizontal eyes in the surveyed six-light layout.
        # Feed two real ID slots (2 and 5), not an oracle z or fabricated ESKF state.
        runtime,lamps=fixture()
        batch=dict(supported=True,boot_id=9,epoch='synthetic_epoch',diagnostics={
            'fusion_ready':True,'sample_age_s':0.,'timing_uncertainty_s':.001,'device_id':'test'})
        def imu(n):
            return dict(sequence=n,time_s=n/100,epoch='synthetic_epoch',valid=True,
                        accel_mps2=[0,0,9.80665],gyro_rps=[0,0,0])
        runtime.ingest({**batch,'samples':[imu(0)]})
        observations=[]
        for n in range(10,440,10):
            if n in (80,160,240):
                light_windows(runtime,lamps,n/100,.55)
            runtime.ingest({**batch,'samples':[imu(k) for k in range(n-9,n+1)]})
            if n in (80,160,240):observations.append(vertical_observation(runtime.snapshot()))
        self.assertEqual(observations[-1]['lamps'],['beacon2','beacon6'])
        self.assertAlmostEqual(observations[-1]['z_m'],.55,places=4)
        self.assertGreater(runtime.last_engine['delayed_replay_count'],0)
        pid=VerticalPID(.60)
        pid.step(2.4,observations[-1]['z_m'],0)
        self.assertGreater(pid.step(2.6,observations[-1]['z_m'],0)['hz'],.75)
        with self.assertRaises(ValueError):vertical_observation(runtime.snapshot())


if __name__=='__main__':unittest.main()
