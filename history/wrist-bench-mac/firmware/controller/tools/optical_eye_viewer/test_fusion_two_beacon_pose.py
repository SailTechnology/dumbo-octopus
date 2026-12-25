"""Independent projection through the real adapter; fixtures are synthetic, never wet ground truth."""
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from dataclasses import asdict
import numpy as np
from scipy.spatial.transform import Rotation

from fusion_observations import BearingAdapter, example_config, synthetic_decoded
from fusion_two_beacon_pose import PoseBudget, positive_roots, replay_packets, sensitivity, solve_group

LAMPS=('beacon1','beacon2')
GATE=PoseBudget(math.radians(.3),.01,.001,2.,1.,math.radians(23),math.radians(2.))


def zrot(deg):
    return Rotation.from_euler('z',deg,degrees=True).as_matrix()


def fixture(p=None,lamps=None,tilt=None,world_yaw=0.,nav_yaw=-38.):
    cfg=example_config(mode='moving_eyes',synthetic=True); cfg['initial_state']=None
    if p is None:p=np.array([-.16,.04,.05])
    if lamps is None:lamps=np.array([[2.,-.75,.60],[2.,.75,.60]])
    if tilt is None:tilt=Rotation.from_euler('xy',[3.,-4.],degrees=True).as_matrix()
    R=zrot(world_yaw)@tilt; N=zrot(nav_yaw)@tilt
    mount=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
    for i,k in enumerate(LAMPS):
        cfg['fusion']['beacons'][k]['position_world_m']=lamps[i].tolist()
    attitude=dict(epoch='fixture',time_s=.375,R_nav_body=N,gravity_valid=True,saturated=False,provenance='synthetic')
    rots=[]; centers=[]
    for i,(sign,e) in enumerate([(-1,'eye0'),(1,'eye1')]):
        pos=np.array([.008,sign*.043522/2,.012])
        rot=zrot(sign*22.5)@mount@zrot(180. if i else 0.)
        cfg['fusion']['eyes'][e].update(p_body_m=pos.tolist(),q_body_eye_wxyz=Rotation.from_matrix(rot).as_quat()[[3,0,1,2]].tolist())
        cfg['optical']['eyes'][e]['direction_model']['coefficients']=[[-2.,0.,0.],[0.,-2.,0.]]
        # This fixture is static and noiseless. Specify the assumed small uncertainties explicitly.
        cfg['optical']['eyes'][e]['gates'].update(window_motion_sigma_rad=.001,sigma_floor_rad=.001)
        rots.append(rot);centers.append(pos)
    adapter=BearingAdapter(cfg); batches=[]
    for i,(rot,c) in enumerate(zip(rots,centers)):
        dec=synthetic_decoded()
        for j,L in enumerate(lamps):
            d=rot.T@(R.T@(L-p)-c); uv=-d[:2]/(2.*d[2])
            dec['ids'][j]=synthetic_decoded(*uv)['ids'][j]
            dec['ids'][j].update(u_std=.0006,v_std=.0006)
        batches.append(adapter.from_decoded(dec,f'eye{i}','fixture'))
    return cfg,batches,attitude,np.asarray(p),R


def only(batches, pairs):
    out=copy.deepcopy(batches)
    for batch in out:
        batch['observations']=[o for o in batch['observations'] if (o['eye_id'],o['beacon_id']) in pairs]
    return out


def run(cfg,batches,att,budget=GATE):
    return solve_group(cfg,batches,att,LAMPS,budget,lamp_ids_surveyed=True)


class GravityPose(unittest.TestCase):
    def test_two_rays_same_and_different_eyes(self):
        cfg,b,att,p,R=fixture()
        for e1,e2 in [('eye0','eye0'),('eye0','eye1'),('eye1','eye1')]:
            pair=only(b,[(e1,LAMPS[0]),(e2,LAMPS[1])])
            result=run(cfg,pair,att)
            self.assertEqual(result['status'],'pose_candidate',result)
            np.testing.assert_allclose(result['pose']['p_m'],p,atol=1e-10)
            np.testing.assert_allclose(result['pose']['R_pool_body'],R,atol=1e-10)
            self.assertEqual(result['additional_observations'],0)
            self.assertFalse(result['independent_pose_truth'])

    def test_arbitrary_imu_yaw_and_extra_checks(self):
        for h in (-173.,27.,179.):
            cfg,b,att,p,R=fixture(nav_yaw=h)
            r=run(cfg,b,att)
            self.assertEqual(r['status'],'pose_candidate',r)
            np.testing.assert_allclose(r['pose']['p_m'],p,atol=1e-10)
            np.testing.assert_allclose(r['pose']['R_pool_body'],R,atol=1e-10)
            self.assertGreaterEqual(r['additional_observations'],1)
            self.assertLess(max(r['additional_residuals_rad']),1e-10)

    def test_horizontal_geometry_and_label_symmetry(self):
        cfg,b,att,p,_=fixture()
        self.assertIsNone(solve_group(cfg,b,att,LAMPS,GATE,lamp_ids_surveyed=False)['pose'])
        # Even additional observations of the same two lights cannot detect a globally swapped position map.
        swapped=copy.deepcopy(cfg);l=swapped['fusion']['beacons']
        l[LAMPS[0]],l[LAMPS[1]]=l[LAMPS[1]],l[LAMPS[0]]
        alt=run(swapped,b,att)
        self.assertEqual(alt['status'],'pose_candidate',alt)
        self.assertGreater(np.linalg.norm(alt['pose']['p_m']-p),1.)
        d=np.array([[1.,0.,0.],[0.,1.,0.]])
        self.assertEqual(positive_roots(np.zeros((2,3)),d,[[1,0,.6],[0,1,.6]])[1],'horizontal_rays_no_height_information')
        self.assertEqual(positive_roots(np.zeros((2,3)),d,[[1,0,.6],[1,0,.2]])[1],'no_horizontal_landmark_baseline')

    def test_weak_conditioning_and_ambiguity(self):
        cfg,b,att,p,R=fixture(lamps=np.array([[2.,-.75,.60],[2.,.75,.60]]),p=np.array([-.16,.04,.585]),
                              tilt=np.eye(3))
        r=run(cfg,b,att)
        self.assertEqual(r['reason'],'weak_geometry_for_error_budget',r)
        z=np.array([.01,.005]);d=np.column_stack([np.sqrt(1.-z*z),np.zeros(2),z])
        c=np.array([[0.,0.,0.],[0.,0.,.043522]])
        L=np.array([[0.,0.,.6],[1.5,0.,.6]])
        roots,why=positive_roots(c,d,L)
        self.assertEqual((why,len(roots)),('ok',2))
        for r in roots:self.assertTrue(np.all(r['ranges']>0))
        # Exercise ambiguity rejection before the algorithm can select by uncertainty or position.
        att['R_nav_body']=np.eye(3)
        rot=zrot(10.)@np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
        for i,e in enumerate(('eye0','eye1')):
            cfg['fusion']['eyes'][e].update(p_body_m=c[i].tolist(),q_body_eye_wxyz=Rotation.from_matrix(rot).as_quat()[[3,0,1,2]].tolist())
            cfg['fusion']['beacons'][LAMPS[i]]['position_world_m']=L[i].tolist()
        pair=[];adapter=BearingAdapter(cfg)
        for i,e in enumerate(('eye0','eye1')):
            local=rot.T@d[i];dec=synthetic_decoded(*(-local[:2]/(2*local[2])))
            pair.append(adapter.from_decoded(dec,e,'fixture'))
        pair=only(pair,[('eye0',LAMPS[0]),('eye1',LAMPS[1])])
        self.assertEqual(run(cfg,pair,att)['reason'],'multiple_positive_solutions')

    def test_reject_inconsistent_and_asynchronous_measurements(self):
        cfg,b,att,_,_=fixture()
        missing=only(b,[('eye0',LAMPS[0]),('eye1',LAMPS[0])])
        self.assertEqual(run(cfg,missing,att)['reason'],'fewer_than_two_calibrated_lamps')
        late=copy.deepcopy(b);late[1]['window_end_s']+=.03
        self.assertEqual(run(cfg,late,att)['reason'],'unsynchronized_or_invalid_batches')
        self.assertIsNone(run(cfg,b,dict(att,epoch='new'))['pose'])
        self.assertIsNone(run(cfg,b,dict(att,time_s=.37))['pose'])
        self.assertIsNone(run(cfg,b,dict(att,saturated=True))['pose'])
        base=run(cfg,b,att)
        hold=next(o for batch in b for o in batch['observations'] if o['valid'] and [o['eye_id'],o['beacon_id']] not in base['seed_eye_lamps'])
        hold['direction_eye']=[0.,0.,1.]
        self.assertEqual(run(cfg,b,att)['reason'],'additional_bearing_disagrees')

    def test_gain_and_uncalibrated_observations(self):
        cfg,b,att,_,_=fixture()
        self.assertEqual(run(example_config(mode='moving_eyes'),b,att)['reason'],'missing_registered_geometry_or_optics')
        o=next(o for o in b[0]['observations'] if o['valid']);o['gain_generation']=12
        self.assertEqual(run(cfg,b,att)['reason'],'unqualified_direction_or_id')
        o['gain_generation']=0;o['calibrated']=False
        self.assertIsNone(run(cfg,b,att)['pose'])

    def test_heldout_angular_error_floor_is_not_reduced_by_small_reported_sigma(self):
        cfg,b,att,_,_=fixture()
        for batch in b:
            for o in batch['observations']:
                if o['valid']:o['independent_ray_error_floor_rad']=.40
        self.assertEqual(run(cfg,b,att)['reason'],'weak_geometry_for_error_budget')
        next(o for o in b[0]['observations'] if o['valid'])['independent_ray_error_floor_rad']=-1
        self.assertEqual(run(cfg,b,att)['reason'],'invalid_independent_ray_error_floor')

    def test_packet_replay_rejects_mixed_provenance_and_bad_single_timing(self):
        cfg,b,att,p,_=fixture()
        packet=dict(batches=b,attitude=att,budget=asdict(GATE),lamp_ids=LAMPS,lamp_ids_surveyed=True)
        result,=replay_packets(cfg,[packet])
        np.testing.assert_allclose(result['pose']['p_m'],p,atol=1e-10)
        for which in (0,1):
            bad=copy.deepcopy(b);bad[which]['provenance']='measured'
            self.assertEqual(run(cfg,bad,att)['reason'],'bearing_provenance_mismatch')
        b[0]['time_s']+=.01
        self.assertEqual(run(cfg,b[:1],att)['reason'],'bad_bearing_time')
        self.assertIsNone(run(cfg,b[1:],dict(att,R_nav_body=None))['pose'])
        self.assertIsNone(run(cfg,b[1:],dict(att,time_s='no_clock'))['pose'])
        b[1]['eye_id']='eye0'
        self.assertEqual(run(cfg,b,att)['reason'],'bearing_batch_eye_id_mismatch')

    def test_offline_cli_never_promotes_synthetic_or_unconfirmed_id(self):
        cfg,b,att,p,_=fixture()
        packet=dict(batches=b,attitude=dict(att,R_nav_body=att['R_nav_body'].tolist()),budget=asdict(GATE),
                    lamp_ids=LAMPS,lamp_ids_surveyed=True)
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);config=root/'cfg.json';src=root/'windows.jsonl'
            config.write_text(json.dumps(cfg),encoding='utf8')
            src.write_text(json.dumps(packet)+'\n'+json.dumps(dict(packet,lamp_ids_surveyed=False)),encoding='utf8')
            result=subprocess.run([sys.executable,'-X','utf8','-B',str(Path(__file__).with_name('fusion_two_beacon_pose.py')),
                                  '--config',str(config),'--packets',str(src)],check=True,capture_output=True,text=True)
        accepted,rejected=map(json.loads,result.stdout.splitlines())
        self.assertEqual(accepted['provenance'],'synthetic')
        np.testing.assert_allclose(accepted['pose']['p_m'],p,atol=1.e-10)
        self.assertIsNone(rejected['pose']);self.assertEqual(rejected['reason'],'physical_lamp_id_map_not_confirmed')

    def test_differential_error_budget(self):
        c=np.array([[0.,-.0217,0.],[0.,.0217,0.]])
        L=np.array([[2.,-.75,.6],[2.,.75,.6]])
        p=np.array([0.,.1,-.18]);d=L-p-c;d/=np.linalg.norm(d,axis=1)[:,None]
        r=positive_roots(c,d,L)[0][0];eps=1e-5
        gate=PoseBudget(0.,0.,0.,1.,1.,1.,.1)
        a=sensitivity(r,c,d,L,[eps,eps],gate)
        noisy=np.array([Rotation.from_rotvec([0.,eps,0.]).apply(d[0]),Rotation.from_rotvec([eps,0.,0.]).apply(d[1])])
        nr=positive_roots(c,noisy,L)[0][0]
        self.assertLessEqual(np.linalg.norm(nr['p']-p),1.01*a['position_shift_m'])
        self.assertLessEqual(abs(nr['yaw']),1.01*a['heading_shift_rad'])


if __name__=='__main__':unittest.main(verbosity=2)
