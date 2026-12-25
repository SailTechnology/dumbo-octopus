"""Offline free-motion calibration against a fixed, surveyed pool beacon map.

No underwater pose labels, hardware I/O, scale normalization or NVS writes.
Inputs: two independently recorded joint.jsonl files, sensor-frame VQF attitude,
mechanical eye geometry and nominal optical axes. Outputs are candidates.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

if __name__ == '__main__' and sys.flags.isolated:
    sys.path.insert(0,str(Path(__file__).resolve().parent))  # embedded Windows Python
from relative_selfcal import matrix, save_new, unit


IDS = (1, 2, 3, 5, 6, 7)


def vec(x, shape):
    a = np.asarray(x, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f'Missing or non-finite numeric geometry: expected {shape}')
    return a


def setup(cfg):
    if (cfg['z_reference'] != 'pool_floor_z_up' or cfg['attitude_input'] != 'sensor_vqf_wxyz'
            or not cfg['geometry_source'] or not cfg['mount_source'] or not cfg['optics_signature']):
        raise ValueError('Require pool floor, sensor-frame VQF, geometry/mount sources and actual optics signature')
    lamps, eyes = cfg['lamps'], cfg['eyes']
    if tuple(l['id'] for l in lamps) != IDS or tuple(e['hardware_eye_index'] for e in eyes)!=(0,1):
        raise ValueError('Provide both eyes in ADC index order and physical lamps in decoder order 1,2,3,5,6,7')
    freq = vec([l['frequency_hz'] for l in lamps], (6,))
    xyz = vec([l['world_m'] for l in lamps], (6,3))
    if min(freq)<=0 or len(set(freq))!=6 or np.linalg.matrix_rank(xyz-xyz.mean(0))!=3:
        raise ValueError('Need six distinct carriers and a 3D surveyed high/low, two-wall map')
    lever = vec([e['center_body_m'] for e in eyes],(2,3))
    if np.linalg.norm(lever[1]-lever[0])<1e-4:
        raise ValueError('Supply separate eye origins relative to the IMU, in mechanical body axes')
    def eye_rotation(e):
        if ('q_body_eye_wxyz' in e)==('rpy_body_eye_deg' in e):
            raise ValueError('Specify one eye-to-body rotation, RPY degrees or wxyz quaternion')
        if 'rpy_body_eye_deg' in e:
            return Rotation.from_euler('xyz',vec(e['rpy_body_eye_deg'],(3,)),degrees=True).as_matrix()
        return matrix(e['q_body_eye_wxyz'])
    body_eye = np.array([eye_rotation(e) for e in eyes])
    tangent = vec([e['nominal_tangent'] for e in eyes],(2,2,3))
    if any(np.linalg.matrix_rank(a[:,:2])<2 for a in tangent):
        raise ValueError('Nominal quadrant signs/axes and a nonsingular optical slope are required')
    mount = Rotation.from_euler('xyz',vec(cfg['mount_rpy_deg'],(3,)),degrees=True).as_matrix()
    return dict(xyz=xyz,freq=freq,lever=lever,body_eye=body_eye,tangent=tangent,mount=mount)


def read_views(path, model):
    # Stream the log: recordings at IMU FIFO rate can be hundreds of MB.
    digest=hashlib.sha256(); ts=[]; qs=[]; decoded=[]; counts=Counter()
    header=None; footer=False; epoch=None; seq=None; eye_signature=None; boot=None; receipt=None
    with Path(path).open('rb') as stream:
        for raw in stream:
            digest.update(raw)
            if not raw.strip(): continue
            row=json.loads(raw); kind,d=row['type'],row['data']
            if (header is None and kind!='header') or footer:
                raise ValueError('Expected a single complete joint recording')
            if kind=='header':
                if header is not None or d.get('schema_version')!=2 or not d.get('device_id'):
                    raise ValueError('Require one schema-2 board joint recording')
                header=d
                if d.get('source')=='onboard_pool_sample_v1':
                    receipt=d.get('beacon_gpio_receipt')
                    if (d.get('capture_state')!='complete' or tuple(d.get('lamp_ids',()))!=IDS or
                            not np.array_equal(d.get('frequencies_hz'),model['freq']) or not isinstance(receipt,dict)
                            or not re.fullmatch('[0-9a-f]{12}',str(receipt.get('beacon_device_id',''))) or
                            receipt['beacon_device_id']==d['device_id'] or any(type(receipt.get(k)) is not int or receipt[k]<=0
                                for k in ('beacon_command_id','beacon_phase_start_us'))):
                        raise ValueError('Incomplete onboard capture or missing/mismatched six-lamp receipt')
            elif kind=='footer':
                if header.get('source')=='onboard_pool_sample_v1' and (d.get('complete') is not True or d.get('capture_state')!='complete'):
                    raise ValueError('Incomplete onboard footer')
                footer=True
            elif kind=='imu_samples':
                for s in d:
                    if (not s.get('valid') or s.get('saturated') or not s.get('timebase_ready')
                            or (epoch is not None and epoch!=s['epoch'])
                            or (seq is not None and s['sequence']!=seq+1)):
                        raise ValueError('Invalid IMU sample, epoch change or sequence gap: reacquire')
                    epoch=s['epoch']; seq=s['sequence']; ts.append(s['time_s']); qs.append(s['attitude_quaternion'])
            elif kind=='eye_metadata' and len(d.get('eyes',[]))==2:
                sig=[]
                for eye in d['eyes']:
                    c=eye.get('calibration',{})
                    if not (c.get('dark_valid') and c.get('flat_valid')):
                        raise ValueError('Verify saved dark/flat field on the final assembly before recording (can be done on shore)')
                    sig.append([eye['address'],c['mapping'],c['dark_abcd'],c['gain_abcd']])
                if eye_signature is not None and sig!=eye_signature:
                    raise ValueError('Optical calibration changed during the recording')
                eye_signature=sig
            elif kind=='optical_decode':
                v=d['decoded']
                if not v.get('valid'): counts['invalid_decode']+=1; continue
                if boot is not None and boot!=d['board_boot_id']: raise ValueError('Mixed optical board boots')
                boot=d['board_boot_id']
                if not np.array_equal(v.get('frequencies_hz'),model['freq']):
                    raise ValueError('Recorded carrier order does not match the physical lamp table')
                if v.get('near_rail_fraction_abcd')!=[0]*4: counts['clipping']+=1; continue
                eye=d['eye_id']
                if type(eye) is not int or eye not in (0,1): raise ValueError('Unknown ADC eye')
                a,t,b=[v[k]*1e-6 for k in ('window_start_us','measurement_time_us','window_end_us')]
                if not (np.isfinite([a,t,b]).all() and a<t<b): raise ValueError('Invalid optical board times')
                obs=[]; seen=set()
                for item in v['ids']:
                    if not item.get('present'): continue
                    slot=item['id']
                    if type(slot) is not int or not 1<=slot<=6 or slot in seen: raise ValueError('Invalid/duplicate decoder slot')
                    seen.add(slot)
                    if item.get('frequency_hz')!=model['freq'][slot-1]: raise ValueError('Decoded ID/carrier mismatch')
                    uv=vec([item['u'],item['v']],(2,))
                    std=vec([item['u_std'],item['v_std']],(2,))
                    if (np.max(abs(uv))<=1 and np.linalg.norm(uv)>=.03 and np.min(std)>=0 and max(std)<=.05
                            and 6<=item.get('amplitude_to_uncertainty',0)<np.inf):
                        obs.append((eye,IDS[slot-1],uv))
                if obs: decoded.append((a,t,b,eye,obs))
    if not footer or eye_signature is None or len(ts)<100 or not decoded or str(epoch).split(':')[0]!=str(boot):
        raise ValueError('Need complete matching eye metadata, sensor VQF and six-carrier optical_decode in joint.jsonl')
    t=vec(ts,(len(ts),)); q=vec(qs,(len(ts),4))
    if np.any(np.diff(t)<=0) or np.max(np.diff(t))>.02 or np.max(abs(np.linalg.norm(q,axis=1)-1))>1e-3:
        raise ValueError('Discontinuous IMU time or invalid sensor-frame quaternion')
    interp=Slerp(t,Rotation.from_quat(q[:,[1,2,3,0]]))
    windows=[]
    for a,c,b,e,obs in sorted(decoded,key=lambda w:w[1]):
        if a<t[0] or b>t[-1]: continue
        rc=interp(c)
        if np.rad2deg((rc.inv()*interp(np.linspace(a,b,9))).magnitude()).max()>3:
            counts['window_rotation']+=1; continue
        windows.append((a,c,b,e,[(eye,lamp,uv,rc.as_matrix()) for eye,lamp,uv in obs]))
    views=[]; end=-np.inf; i=0
    while i<len(windows):
        w=windows[i]; i+=1
        if w[0]<end: continue
        group=[w]
        for j in range(i,len(windows)):
            v=windows[j]
            if v[1]-w[1]>.05: break
            if v[3]!=w[3] and v[0]>=end and max(w[0],v[0])<min(w[2],v[2]):
                group.append(v); break
        obs=[o for v in group for o in v[4]]
        if len({o[1] for o in obs})<2: counts['one_lamp']+=1; continue
        views.append((w[1],obs)); end=max(v[2] for v in group)
    if len(views)>160: views=[views[i] for i in np.linspace(0,len(views)-1,160,dtype=int)]
    return views,dict(sha256=digest.hexdigest(),device=header['device_id'],boot=boot,eye_signature=eye_signature,beacon_gpio_receipt=receipt,
                      windows_rejected=dict(counts),independent_views=len(views),imu_start_s=float(t[0]),imu_end_s=float(t[-1]),
                      synthetic_header=(header.get('config') or {}).get('provenance')=='synthetic')


def pack(views, check=True):
    if len(views)<12: raise ValueError('Need >=12 usable nonoverlapping multi-lamp views')
    if check and any(len({o[1] for o in obs})<2 for _,obs in views):
        raise ValueError('Each usable view must have at least two different physical lamp IDs')
    rows=[(i,*o) for i,(_,obs) in enumerate(views) for o in obs]
    vi=np.array([r[0] for r in rows]); eye=np.array([r[1] for r in rows])
    li=np.array([IDS.index(r[2]) for r in rows]); uv=np.array([r[3] for r in rows])
    rot=np.array([r[4] for r in rows])
    if check:
        if set(li)!=set(range(6)):
            raise ValueError('Cover both walls and all six lamp IDs over the run, not necessarily simultaneously')
        for e in range(2):
            u=uv[eye==e]
            if len(u)<12 or np.linalg.eigvalsh(np.cov(u.T))[0]<.001:
                raise ValueError('Insufficient two-dimensional coverage of each eye')
        rr=Rotation.from_matrix([obs[0][3] for _,obs in views])
        # Do not subtract Euler angles across +/-180 degrees.
        rv=(rr[0].inv()*rr).as_rotvec()
        if np.linalg.svd(rv-rv.mean(0),compute_uv=False)[1]/np.sqrt(len(rv))<.04:
            raise ValueError('Insufficient multi-axis attitude excitation for mount tilt')
    return dict(n=len(views),v=vi,e=eye,l=li,uv=np.c_[uv,np.ones(len(uv))],rot=rot)


def geometry(m, data, x, positions=None):
    # R_pool_body = Rz(session yaw) * R_nav_sensor * M_saved * delta_body.
    # The eye pair is a rigid body. Do not fit separate eye rotations or turn
    # a common boresight error into two arbitrary optical zero offsets.
    v,e,l=data['v'],data['e'],data['l']
    mount=m['mount']@Rotation.from_euler('xyz',[x[0],x[1],0]).as_matrix()
    wb=Rotation.from_euler('z',x[-1]).as_matrix()@data['rot']@mount
    slope=m['tangent'][e]
    gain=np.exp(x[2:6].reshape(2,2))[e]
    tangent=np.einsum('nij,nj->ni',slope[:,:,:2],data['uv'][:,:2])*gain+slope[:,:,2]
    d=np.einsum('nij,nj->ni',wb@m['body_eye'][e],unit(np.c_[tangent,np.ones(len(v))]))
    c=m['xyz'][l]-np.einsum('nij,nj->ni',wb,m['lever'][e])
    condition=None
    if positions is None:
        P=np.eye(3)-d[:,:,None]*d[:,None,:]
        A=np.zeros((data['n'],3,3)); b=np.zeros((data['n'],3))
        np.add.at(A,v,P); np.add.at(b,v,np.einsum('nij,nj->ni',P,c))
        w,U=np.linalg.eigh(A)
        condition=w[:,0]/np.maximum(w[:,-1],1e-12)
        positions=np.einsum('nij,nj->ni',U,np.einsum('nji,nj->ni',U,b)/np.maximum(w,1e-8))
    delta=c-positions[v]
    pred=unit(delta)
    err=pred-d
    ok=np.einsum('ni,ni->n',delta,d)>0
    return err,positions,condition,ok


def fit(m, train, hold):
    a=pack(train); pack(hold)
    support=[]; withheld=[]
    for k,(t,obs) in enumerate(hold):
        distinct=sorted({o[1] for o in obs})
        if len(distinct)<3: continue
        lamp=distinct[k%len(distinct)]  # omit this physical ID from BOTH eyes
        support.append((t,[o for o in obs if o[1]!=lamp]))
        withheld.append((t,[o for o in obs if o[1]==lamp]))
    b=pack(support,False); c=pack(withheld,False)
    if min(np.count_nonzero(c['e']==e) for e in (0,1))<5:
        raise ValueError('Need at least five held-out lamp predictions per eye')
    bounds=np.radians(10.)  # small residual relative to a separately identified nominal mount
    lo=np.r_[-bounds,-bounds,np.full(4,np.log(.4)),-2*np.pi]
    hi=np.r_[bounds,bounds,np.full(4,np.log(2.5)),2*np.pi]
    def solve_yaw(data, fixed=None):
        def residual(z):
            x=z if fixed is None else np.r_[fixed,z[0]]
            return geometry(m,data,x)[0].ravel()
        # Solve from multiple pool headings; 6-axis VQF has no absolute yaw.
        seeds=[np.r_[np.zeros(6),yaw] if fixed is None else np.array([yaw])
               for yaw in np.linspace(-np.pi,np.pi,8,endpoint=False)]
        rank=sorted(seeds,key=lambda x:np.mean(np.minimum(abs(residual(x)),1.)))
        results=[least_squares(residual,s,bounds=(lo,hi) if fixed is None else (-2*np.pi,2*np.pi),
                    loss='soft_l1',f_scale=.02,max_nfev=150) for s in rank[:3]]
        valid=sorted((r for r in results if r.success),key=lambda r:r.cost)
        if not valid: raise ValueError('Geometric fit failed to converge')
        best=valid[0]
        for other in valid[1:]:
            delta=other.x-best.x
            different=(abs(np.arctan2(np.sin(delta[-1]),np.cos(delta[-1])))>np.radians(10)
                       or (fixed is None and (np.linalg.norm(delta[:2])>np.radians(1) or max(abs(delta[2:6]))>.1)))
            if different and other.cost<=1.02*best.cost+1e-10:
                raise ValueError('Competing solutions with similar residual; collect more varied views')
        return best
    sol=solve_yaw(a); x=sol.x
    if np.any(x[:6]-lo[:6]<1e-3) or np.any(hi[:6]-x[:6]<1e-3):
        raise ValueError('Tilt or optical gain reached a search bound; check mount, axes and excitation')
    # Information from the data only, after eliminating every free position.
    # Columns express 1-degree rotations and 10% log-gain perturbations.
    sv=np.linalg.svd(sol.jac*np.r_[np.radians([1,1]),np.full(4,.1),np.radians(1)],compute_uv=False)
    if sv[-1]/max(sv[0],1e-12)<1e-3: raise ValueError('Calibration parameters are locally indistinguishable')
    train_err,p,cond,front=geometry(m,a,x)
    if np.linalg.norm(np.ptp(p[:,:2],axis=0))<.30 or np.ptp(p[:,2])<.08:
        raise ValueError('Insufficient fitted horizontal/depth variation; collect a wider path')
    y=solve_yaw(b,x[:6]).x[0]
    xv=np.r_[x[:6],y]
    _,pv,cv,fv=geometry(m,b,xv)
    hold_err,_,_,fh=geometry(m,c,xv,pv)
    if min(cond.min(),cv.min())<.005 or not (front.all() and fv.all() and fh.all()):
        raise ValueError('Weak intersection or negative range; repeat with different lamp directions')
    def stats(err):
        angles=np.rad2deg(2*np.arcsin(np.clip(np.linalg.norm(err,axis=1)/2,0,1)))
        return dict(rms_deg=float(np.sqrt(np.mean(angles**2))),max_deg=float(max(angles)),count=len(angles))
    tr,va=stats(train_err),stats(hold_err)
    per_eye=[dict(train=stats(train_err[a['e']==e]),withheld=stats(hold_err[c['e']==e]),
                  withheld_ids=sorted({IDS[i] for i in c['l'][c['e']==e]})) for e in (0,1)]
    corrected=m['mount']@Rotation.from_euler('xyz',[x[0],x[1],0]).as_matrix()
    gains=np.exp(x[2:6].reshape(2,2)); tangents=m['tangent'].copy()
    tangents[:,:,:2]*=gains[:,:,None]
    return dict(artifact_type='pool_metric_selfcal_candidate',formal_fusion_ready=False,
        independent_metric_accuracy_verified=False,hardware_enabled=False,
        internal_angle_checks_passed=all(v['train']['rms_deg']<=2 and v['withheld']['rms_deg']<=2
                                         and v['withheld']['max_deg']<=5 for v in per_eye),
        z_reference='pool_floor_z_up',mount_delta_body_rp_deg=np.rad2deg(x[:2]).tolist(),
        mount_final_body_to_sensor_matrix=corrected.tolist(),tangent_matrices=tangents.tolist(),
        eye_slope_multipliers=gains.tolist(),yaw_nav_to_pool_deg=np.rad2deg([x[-1],y]).tolist(),
        train_angles=tr,held_out_lamp_angles=va,per_eye=per_eye,condition_ratio=float(sv[-1]/sv[0]),
        min_position_eigen_ratio=float(min(cond.min(),cv.min())),
        train_imu_positions_m=p.tolist(),train_times_s=[t for t,_ in train],
        validation_imu_positions_m=pv.tolist(),validation_times_s=[t for t,_ in support])


def run(config,training,validation,out):
    raw=Path(config).read_bytes(); cfg=json.loads(raw.decode('utf-8-sig')); m=setup(cfg)
    train,t=read_views(training,m); hold,h=read_views(validation,m)
    if t['sha256']==h['sha256'] or t['device']!=h['device'] or t['eye_signature']!=h['eye_signature']:
        raise ValueError('Require independent recordings of the same board and optical setup')
    if (t['beacon_gpio_receipt'] or {}).get('beacon_device_id')!=(h['beacon_gpio_receipt'] or {}).get('beacon_device_id'):
        raise ValueError('R8 identity/receipt differs between training and validation')
    if t['boot']==h['boot'] and not (t['imu_end_s']<h['imu_start_s'] or h['imu_end_s']<t['imu_start_s']):
        raise ValueError('Training and validation time intervals overlap; reacquire separately')
    result=fit(m,train,hold)
    result.update(config_sha256=hashlib.sha256(raw).hexdigest(),
                  solver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),training=t,validation=h,
                  provenance='synthetic' if t['synthetic_header'] or h['synthetic_header'] else 'recorded_unvalidated')
    save_new(out,result)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('config','training','validation','output'): parser.add_argument(name,type=Path)
    args=parser.parse_args()
    try:
        r=run(args.config,args.training,args.validation,args.output)
        print(json.dumps({k:r[k] for k in ('internal_angle_checks_passed','mount_delta_body_rp_deg','held_out_lamp_angles')}))
        raise SystemExit(0 if r['internal_angle_checks_passed'] else 2)
    except (ValueError,KeyError,TypeError,OSError,np.linalg.LinAlgError) as exc:
        parser.exit(2,str(exc)+'\n')
