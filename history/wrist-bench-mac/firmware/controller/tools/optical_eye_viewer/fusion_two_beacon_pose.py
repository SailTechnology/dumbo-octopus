"""Offline pose initialization from two known lights and gravity, never from uncalibrated ratios.

R_nav_body includes roll, pitch and any IMU heading origin. R_pool_nav is a yaw
about +Z. Eye origins use the same body origin as the requested position.
"""
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np

if __name__=='__main__':
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parent))

from fusion_observations import load_config, merge_batches
from inertial_fusion import rotation_matrix, skew, tangent_basis

UP = np.array([0., 0., 1.])


def _array(x, shape):
    a = np.asarray(x, float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError('invalid vector or matrix')
    return a


def _rz(angle):
    c,s = math.cos(angle),math.sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


@dataclass(frozen=True)
class PoseBudget:
    """Caller-declared uncertainty and acceptance assumptions, not hardware specifications."""
    tilt_rad: float
    lamp_center_m: float
    eye_center_m: float
    sigma_multiplier: float
    max_position_shift_m: float
    max_heading_shift_rad: float
    max_check_residual_rad: float

    def __post_init__(self):
        positive = (self.sigma_multiplier,self.max_position_shift_m,self.max_heading_shift_rad,self.max_check_residual_rad)
        if (not all(math.isfinite(x) for x in vars(self).values()) or min(self.tilt_rad,self.lamp_center_m,self.eye_center_m)<0
                or min(positive)<=0 or self.max_check_residual_rad>=math.pi/2 or self.max_heading_shift_rad>math.pi):
            raise ValueError('invalid pose uncertainty budget')


def positive_roots(centers, directions, landmarks):
    """All positive-range roots. Each center and unit direction is in the same navigation frame."""
    c=_array(centers,(2,3)); d=_array(directions,(2,3)); L=_array(landmarks,(2,3))
    if not np.allclose(np.linalg.norm(d,axis=1),1.,atol=1.e-8,rtol=0.):
        raise ValueError('directions must already be unit rays')
    target=L[1]-L[0]; delta=c[1]-c[0]; span=np.linalg.norm(target[:2])
    if span<1.e-8: return [],'no_horizontal_landmark_baseline'
    # Gravity determines one linear relation between the two ranges.
    g=np.array([-d[0,2],d[1,2]]); gn=np.linalg.norm(g)
    if gn<1.e-10: return [],'horizontal_rays_no_height_information'
    x0=g*((target[2]-delta[2])/(gn*gn)); along=np.array([g[1],-g[0]])/gn
    M=np.column_stack([-d[0,:2],d[1,:2]])
    a=delta[:2]+M@x0; b=M@along; bn=np.linalg.norm(b)
    if bn<1.e-10: return [],'no_horizontal_range_information'
    # Intersect a line with the circle of surveyed horizontal lamp separation.
    k=-float(a@b)/(bn*bn); nearest=a+k*b
    h2=span*span-float(nearest@nearest)
    if h2 < -1.e-12*span*span: return [],'incompatible_landmark_separation'
    half=math.sqrt(max(0.,h2))/bn
    roots=[]
    for s in ([k] if half<1.e-10 else [k-half,k+half]):
        ranges=x0+s*along
        if np.any(ranges<=1.e-8): continue
        relative=c+ranges[:,None]*d; v=(relative[1]-relative[0])[:2]
        yaw=math.atan2(v[0]*target[1]-v[1]*target[0],v@target[:2])
        poses=L-relative@_rz(yaw).T
        if np.linalg.norm(poses[0]-poses[1])>1e-7*max(1.,span): continue
        roots.append(dict(p=poses.mean(axis=0),yaw=yaw,ranges=ranges))
    return roots,('ok' if roots else 'no_positive_depth_solution')


def sensitivity(root, centers, rays, landmarks, ray_errors, budget):
    """Linearized worst-direction block sums at this root; not a confidence interval."""
    Q=_rz(root['yaw']); J=np.zeros((4,4)); tilt=np.zeros((4,2)); blocks=[]
    for i,(c,d,L,r) in enumerate(zip(centers,rays,landmarks,root['ranges'])):
        E=tangent_basis(d).T; rot=Q.T@(L-root['p']); sl=slice(2*i,2*i+2)
        J[sl,:3]=-E@Q.T/r; J[sl,3]=-E@np.cross(UP,rot)/r
        # Both the origin and direction rotate with a common tilt error.
        tilt[sl]=E@skew(c+r*d)[:,:2]/r
        for G,scale in [(np.eye(2),ray_errors[i]), (E@Q.T/r,budget.lamp_center_m), (-E/r,budget.eye_center_m)]:
            B=np.zeros((4,G.shape[1])); B[sl]=G; blocks.append((B,scale))
    singular=np.linalg.svd(J,compute_uv=False)
    if singular[-1] < 1.e-10*singular[0]: return None
    blocks.append((tilt,budget.tilt_rad))
    pos=heading=0.
    for B,scale in blocks:
        dx=np.linalg.solve(J,B)
        pos+=scale*np.linalg.norm(dx[:3],2); heading+=scale*np.linalg.norm(dx[3])
    return dict(position_shift_m=float(pos),heading_shift_rad=float(heading),
                smallest_singular_value=float(singular[-1]))


def solve_group(config,batches,attitude,lamp_ids,budget,*,lamp_ids_surveyed):
    """Consume the project's same-window BearingAdapter batches. Return a candidate, not an INS reset.

    A measured geometry/optics config may have initial_state=None. The caller
    must supply tilt and mounting at the batch time, with its epoch and provenance.
    A selected pair is never replaced just because its residual looks bad.
    """
    cfg=load_config(config); prov=cfg['provenance']; g=cfg['fusion']
    def reject(reason,**extra):
        return dict(status='rejected',reason=reason,provenance=prov,pose=None,**extra)
    if g['mode']!='moving_eyes' or prov=='unconfigured':return reject('missing_registered_geometry_or_optics')
    if not isinstance(budget,PoseBudget):raise ValueError('explicit pose budget required')
    if lamp_ids_surveyed is not True:return reject('physical_lamp_id_map_not_confirmed')
    lamp_ids=tuple(lamp_ids)
    if len(set(lamp_ids))!=2 or len(lamp_ids)!=2 or any(l not in g['beacons'] for l in lamp_ids):
        return reject('need_two_distinct_surveyed_lamps')
    grav=_array(g['gravity_world_mps2'],(3,))
    if np.linalg.norm(grav[:2])>1e-7 or grav[2]>=0:return reject('pool_not_z_up')
    if not batches:return reject('missing_bearing_batches')
    if any(b.get('provenance') != prov for b in batches):
        return reject('bearing_provenance_mismatch')
    if any(b.get('eye_id') is not None and any(o.get('eye_id')!=b['eye_id'] for o in b['observations']) for b in batches):
        return reject('bearing_batch_eye_id_mismatch')
    try:
        batch=merge_batches(batches)
        ts=float(batch['time_s']); first=float(batch['window_start_s']); last=float(batch['window_end_s'])
        if (not np.isfinite([ts,first,last]).all() or not 0<=first<last or
                abs(ts-(first+last)/2)>1.e-6 or last-first>cfg['optical']['maximum_window_s']+1.e-6 or
                batch.get('epoch') is None):
            return reject('bad_bearing_time')
    except (KeyError,TypeError,ValueError):
        return reject('unsynchronized_or_invalid_batches')
    at=attitude.get('time_s')
    if (attitude.get('epoch')!=batch.get('epoch') or attitude.get('gravity_valid') is not True or
            attitude.get('saturated') is not False or attitude.get('provenance')!=prov or
            type(at) not in (int,float) or not math.isfinite(at) or abs(at-ts)>1.e-6):
        return reject('attitude_time_epoch_provenance_or_gravity')
    try:
        R=_array(attitude.get('R_nav_body'),(3,3))
    except (ValueError,TypeError):
        return reject('bad_attitude_rotation')
    if np.linalg.det(R)<0 or not np.allclose(R.T@R,np.eye(3),atol=1e-7,rtol=0.):return reject('bad_attitude_rotation')
    records=[]; seen=set()
    for o in batch['observations']:
        if o.get('valid') is not True:continue
        e=o.get('eye_id'); l=o.get('beacon_id')
        if l not in lamp_ids:continue
        if (e,l) in seen:return reject('duplicate_eye_lamp')
        seen.add((e,l))
        if e not in g['eyes'] or e not in cfg['optical']['eyes']:return reject('unknown_eye')
        geom=g['eyes'][e]; eye=cfg['optical']['eyes'][e]
        gen=o.get('gain_generation');model=eye.get('direction_models',{}).get(str(gen))
        if model is None and eye['direction_model']['gain_generation']==gen:
            model=eye['direction_model']
        if (o.get('calibrated') is not True or o.get('candidate_valid') is not True or
                o.get('saturated') is not False or o.get('gain_mixed') is not False or geom['calibrated'] is not True or
                type(gen) is not int or gen<0 or ('gain_generations' in geom and gen not in geom['gain_generations']) or
                not model or model.get('kind')!='affine_tangent' or model.get('calibrated') is not True or
                o.get('calibration_id')!=model['calibration_id'] or eye['id_mapping'].get(str(o.get('code_id')))!=l):
            return reject('unqualified_direction_or_id')
        try:
            q=_array(o.get('direction_eye'),(3,))
        except (ValueError,TypeError):
            return reject('invalid_local_ray_or_uncertainty')
        sig=o.get('sigma_rad')
        if (q[2]<=0 or abs(np.linalg.norm(q)-1)>1.e-8 or type(sig) not in (int,float)
                or not math.isfinite(sig) or not 0<sig<math.pi/2):
            return reject('invalid_local_ray_or_uncertainty')
        if (math.atan2(np.linalg.norm(q[:2]),q[2])>math.radians(model['valid_domain']['max_incidence_deg'])
                or sig>eye['gates']['maximum_sigma_rad']):
            return reject('ray_outside_calibration_or_noise_gate')
        qe=np.asarray(geom['q_body_eye_wxyz'],float);qe/=np.linalg.norm(qe)
        error_floor=o.get('independent_ray_error_floor_rad',0.)
        if type(error_floor) not in (int,float) or not math.isfinite(error_floor) or not 0<=error_floor<math.pi/2:
            return reject('invalid_independent_ray_error_floor')
        records.append(dict(eye=e,lamp=l,c=R@geom['p_body_m'],d=R@rotation_matrix(qe)@q,
                            L=np.asarray(g['beacons'][l]['position_world_m'],float),err=max(sig*budget.sigma_multiplier,error_floor)))
    by=[[i for i,o in enumerate(records) if o['lamp']==l] for l in lamp_ids]
    if not all(by):return reject('fewer_than_two_calibrated_lamps')
    idx=[min(items,key=lambda k:(records[k]['err'],records[k]['eye'])) for items in by]
    seed=[records[i] for i in idx]; others=[o for i,o in enumerate(records) if i not in idx]
    c,d,L=[np.array([o[key] for o in seed]) for key in ('c','d','L')]
    roots,reason=positive_roots(c,d,L)
    meta=dict(seed_eye_lamps=[[o['eye'],o['lamp']] for o in seed],additional_observations=len(others),positive_roots=len(roots))
    if not roots:return reject(reason,**meta)
    valid=[]
    for root in roots:
        Q=_rz(root['yaw']); residuals=[]
        for o in others:
            pred=Q.T@(o['L']-root['p'])-o['c']
            err=math.atan2(np.linalg.norm(np.cross(o['d'],pred)),o['d']@pred)
            if o['d']@pred<=0 or err>budget.max_check_residual_rad:break
            residuals.append(err)
        else: valid.append((root,residuals))
    if not valid:return reject('additional_bearing_disagrees',**meta)
    if len(valid)>1:return reject('multiple_positive_solutions',**meta)
    root,extra=valid[0]
    risk=sensitivity(root,c,d,L,[o['err'] for o in seed],budget)
    if risk is None or risk['position_shift_m']>budget.max_position_shift_m or risk['heading_shift_rad']>budget.max_heading_shift_rad:
        return reject('weak_geometry_for_error_budget',sensitivity=risk,**meta)
    return dict(status='pose_candidate',provenance=prov,epoch=batch['epoch'],time_s=ts,
                pose=dict(p_m=root['p'].tolist(),pool_from_nav_yaw_rad=root['yaw'],R_pool_body=(_rz(root['yaw'])@R).tolist()),
                positive_ranges_m=root['ranges'].tolist(),sensitivity=risk,additional_residuals_rad=extra,
                independent_pose_truth=False,**meta)


def replay_packets(config, packets):
    """One JSON object per time group. No inferred site, gravity, or precision defaults."""
    for packet in packets:
        yield solve_group(config,packet['batches'],packet['attitude'],packet['lamp_ids'],
                          PoseBudget(**packet['budget']),lamp_ids_surveyed=packet['lamp_ids_surveyed'])


def main():
    import argparse
    import json
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',required=True,type=Path,help='Validated optical and fixed rig geometry configuration')
    p.add_argument('--packets',required=True,type=Path,help='JSONL: batches, attitude, lamp_ids, lamp_ids_surveyed, budget')
    args=p.parse_args()
    cfg=load_config(args.config)
    with args.packets.open(encoding='utf-8') as fp:
        for result in replay_packets(cfg,(json.loads(line) for line in fp if line.strip())):
            print(json.dumps(result,allow_nan=False))


if __name__=='__main__':
    main()
