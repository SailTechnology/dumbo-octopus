"""Synthetic rigid rig; no geometry, gain or tilt here belongs to the robot."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

from pool_metric_selfcal import IDS, fit, pack, read_views, run, setup


def wxyz(r):
    return r.as_quat()[[3,0,1,2]].tolist()


def config():
    f=[8,13,18,22.5,28.5,33]
    lamps=[dict(id=l,frequency_hz=f[i],world_m=[x,0 if i<3 else 2.3,.9 if l in (2,6) else .6])
           for i,(l,x) in enumerate(zip(IDS,[.85,2.35,3.85,3.85,2.35,.85]))]
    eyes=[dict(hardware_eye_index=i,center_body_m=[.035,.06*s,.019],
               q_body_eye_wxyz=wxyz(R.from_euler('x',-90*s,degrees=True)),
               nominal_tangent=[[-3.4,.03,.010],[.02,1.5,-.015]]) for i,s in enumerate([-1,1])]
    return dict(z_reference='pool_floor_z_up',attitude_input='sensor_vqf_wxyz',
                geometry_source='synthetic rig',mount_source='synthetic nominal',optics_signature='synthetic only',
                mount_rpy_deg=[0,0,90],eyes=eyes,lamps=lamps)


TILT=[3.2,-2.7]
GAINS=np.array([[1.11,.93],[.89,1.08]])


def sweep(m,phase,yaw_offset,noise=0,count=42,turn=False):
    rng=np.random.default_rng(21442)
    mount=m['mount']@R.from_euler('xyz',[*TILT,0],degrees=True).as_matrix()
    truth=[]; views=[]
    for i in range(count):
        t=2*i+1.; a=i*.32+phase
        yaw=2.8*np.sin(.61*a) if turn else .36*np.sin(.8*a)
        wb=R.from_euler('xyz',[.21*np.sin(a),.19*np.cos(1.4*a),yaw]).as_matrix()
        sensor=R.from_euler('z',-yaw_offset,degrees=True).as_matrix()@wb@mount.T
        p=np.array([2.35+.54*np.sin(.53*a),1.15+.18*np.cos(.71*a),.54+.13*np.sin(1.17*a)])
        obs=[]
        for e in (0,1):
            for l,lamp in zip(IDS,m['xyz']):
                d=(wb@m['body_eye'][e]).T@(lamp-p-wb@m['lever'][e])
                if d[2]<=0: continue
                a0=m['tangent'][e]
                uv=np.linalg.solve(a0[:,:2],(d[:2]/d[2]-a0[:,2])/GAINS[e])
                if max(abs(uv))<.95 and np.linalg.norm(uv)>.04:
                    obs.append((e,l,uv+rng.normal(0,noise,2),sensor))
        if len({o[1] for o in obs})>=2:
            views.append((t,obs)); truth.append(p)
    return views,np.array(truth)


def write_log(path,views,m,boot,*,gap=False,bad_frame=False,fast=False):
    rows=[]; times=[]; quats=[]
    for t,obs in views:
        rot=R.from_matrix(obs[0][3])
        times.extend([t-.46,t+.46]); quats.extend([rot,rot])
    interpolator=Slerp(times,R.concatenate(quats))
    times=np.arange(times[0]+.005,times[-1],.01)
    quats=interpolator(times).as_quat()[:,[3,0,1,2]]
    def emit(kind,data): rows.append(json.dumps(dict(type=kind,data=data)))
    emit('header',{'schema_version':2,'device_id':'synthetic-board','config':{'provenance':'synthetic'}})
    emit('eye_metadata',{'eyes':[{'address':68+i,'calibration':dict(dark_valid=True,flat_valid=True,
                                                                mapping=1,dark_abcd=[0]*4,gain_abcd=[1]*4)} for i in (0,1)]})
    imu=[dict(valid=True,timebase_ready=True,saturated=False,epoch=f'{boot}:1:0',sequence=i+(gap and i>=50),
              time_s=t,attitude_quaternion=q.tolist()) for i,(t,q) in enumerate(zip(times,quats))]
    emit('imu_samples',imu)
    for t,obs in views:
        for e in (0,1):
            ct=t+e*.02
            freq=m['freq'].tolist()
            if bad_frame: freq[3]=freq[2]
            d=dict(valid=True,frequencies_hz=freq,near_rail_fraction_abcd=[0]*4,
                   window_start_us=(ct-(.9 if fast else .37))*1e6,measurement_time_us=ct*1e6,
                   window_end_us=(ct+.37)*1e6,
                   ids=[dict(present=True,id=IDS.index(l)+1,frequency_hz=m['freq'][IDS.index(l)],u=uv[0],v=uv[1],
                             u_std=.007,v_std=.008,amplitude_to_uncertainty=18)
                        for eye,l,uv,r in obs if e==eye])
            emit('optical_decode',dict(eye_id=e,board_boot_id=boot,decoded=d))
            emit('optical_decode',dict(eye_id=e,board_boot_id=boot,decoded=d))  # overlapping display refresh
    emit('footer',{})
    path.write_text('\n'.join(rows)+'\n',encoding='utf8')


class MetricCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.cfg=config(); self.m=setup(self.cfg)
        self.a,self.pa=sweep(self.m,.1,76,noise=.0004)
        self.b,self.pb=sweep(self.m,1.93,-128,noise=.0004)

    def test_free_positions_known_map_tilt_and_heading(self):
        result=fit(self.m,self.a,self.b)
        self.assertTrue(result['internal_angle_checks_passed'])
        np.testing.assert_allclose(result['mount_delta_body_rp_deg'],TILT,atol=.12)
        np.testing.assert_allclose(result['eye_slope_multipliers'],GAINS,atol=.008)
        self.assertLess(np.max(np.abs(np.asarray(result['train_imu_positions_m'])-self.pa)),.01)
        self.assertFalse(result['formal_fusion_ready']); self.assertFalse(result['independent_metric_accuracy_verified'])

    def test_different_optics_in_validation_are_not_refitted(self):
        changed=[(t,[(e,l,uv*np.array([.68,1.22]),r) for e,l,uv,r in obs]) for t,obs in self.b]
        try: result=fit(self.m,self.a,changed)
        except ValueError: return  # rejection by cheirality/conditioning is also acceptable
        self.assertFalse(result['internal_angle_checks_passed'])

    def test_forward_looking_rigid_pair_with_partial_visibility(self):
        cfg=copy.deepcopy(self.cfg)
        forward=R.from_matrix([[0,0,1],[1,0,0],[0,1,0]])
        for i,side in enumerate([-1,1]):
            cfg['eyes'][i]['q_body_eye_wxyz']=wxyz(R.from_euler('z',side*30,degrees=True)*forward)
        m=setup(cfg)
        a,p=sweep(m,.4,132,noise=.0003,count=94,turn=True)
        b,_=sweep(m,2.6,-47,noise=.0003,count=94,turn=True)
        self.assertTrue(all(len({o[1] for o in obs})<6 for _,obs in a))
        self.assertTrue(any(len({o[1] for o in obs})==2 for _,obs in a))
        result=fit(m,a,b)
        self.assertTrue(result['internal_angle_checks_passed'])
        np.testing.assert_allclose(result['mount_delta_body_rp_deg'],TILT,atol=.15)

    def test_guard_degenerate_experiments(self):
        single_axis=[(t,[(e,l,u,R.from_euler('z',.05*k).as_matrix()) for e,l,u,r in obs])
                     for k,(t,obs) in enumerate(self.a)]
        with self.assertRaisesRegex(ValueError,'multi-axis'): pack(single_axis)
        with self.assertRaisesRegex(ValueError,'six lamp'): pack([(t,[o for o in obs if o[1]!=7]) for t,obs in self.a])
        with self.assertRaises(ValueError): fit(self.m,self.a,[(t,[o for o in obs if o[1] in (1,6)]) for t,obs in self.b])
        for field,value in [('attitude_input','body_corrected'),('mount_rpy_deg',[None]*3)]:
            with self.assertRaises(ValueError): setup({**self.cfg,field:value})
        cfg=copy.deepcopy(self.cfg); cfg['eyes'][1]['center_body_m']=cfg['eyes'][0]['center_body_m']
        with self.assertRaisesRegex(ValueError,'separate eye'): setup(cfg)

    def test_eye_axes_from_mechanical_rpy_and_actual_adc_order(self):
        cfg=copy.deepcopy(self.cfg)
        for i,e in enumerate(cfg['eyes']):
            e.pop('q_body_eye_wxyz'); e['rpy_body_eye_deg']=[90 if i==0 else -90,0,0]
        np.testing.assert_allclose(setup(cfg)['body_eye'],self.m['body_eye'],atol=1e-14)
        cfg['eyes'].reverse()
        with self.assertRaises(ValueError): setup(cfg)

    def test_recording_path_and_independent_withheld_ids(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp); a=root/'a.jsonl'; b=root/'b.jsonl'; cfg=root/'geometry.json'; out=root/'result.json'
            cfg.write_text(json.dumps(self.cfg),encoding='utf8')
            write_log(a,self.a[:22],self.m,1001); write_log(b,self.b[:22],self.m,1002)
            r=run(cfg,a,b,out)
            self.assertTrue(r['internal_angle_checks_passed']); self.assertEqual(r['training']['independent_views'],22)
            self.assertEqual(r['provenance'],'synthetic')
            with self.assertRaisesRegex(ValueError,'independent recordings'): run(cfg,a,a,root/'bad.json')
            self.assertFalse((root/'bad.json').exists())
            write_log(b,self.b[:12],self.m,1002,gap=True)
            with self.assertRaisesRegex(ValueError,'gap'): read_views(b,self.m)
            write_log(b,self.b[:12],self.m,1002,bad_frame=True)
            with self.assertRaisesRegex(ValueError,'carrier order'): read_views(b,self.m)

    def test_onboard_capture_requires_complete_record_and_same_r8(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);cfg=root/'config.json';cfg.write_text(json.dumps(self.cfg),encoding='utf8')
            def log(file,views,boot,device,head='complete',foot=True):
                write_log(file,views[:22],self.m,boot)
                lines=file.read_text('utf8').splitlines();h=json.loads(lines[0]);f=json.loads(lines[-1])
                h['data'].update(source='onboard_pool_sample_v1',capture_state=head,lamp_ids=IDS,frequencies_hz=self.m['freq'].tolist(),
                    beacon_gpio_receipt=dict(beacon_device_id=device,beacon_command_id=3,beacon_phase_start_us=123456))
                f['data'].update(complete=foot,capture_state=head)
                lines[0]=json.dumps(h);lines[-1]=json.dumps(f);file.write_text('\n'.join(lines)+'\n',encoding='utf8')
            a=root/'a.jsonl';b=root/'b.jsonl';device='112233445566'
            log(a,self.a,1001,device);_,meta=read_views(a,self.m)
            self.assertEqual(meta['beacon_gpio_receipt']['beacon_device_id'],device)
            log(b,self.b,1002,'112233445577')
            with self.assertRaisesRegex(ValueError,'R8 identity'):run(cfg,a,b,root/'out.json')
            for head,foot in [('failed',True),('complete',False)]:
                log(b,self.b,1002,device,head,foot)
                with self.assertRaisesRegex(ValueError,'Incomplete onboard'):read_views(b,self.m)


if __name__=='__main__': unittest.main()
