"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import copy, time, math
from collections import deque
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize
from . import kernel as b
capture=[]; records=[]
SCALE_YAW=np.deg2rad(20.); SCALE_XY=.5; MARGIN=1e-6


def seed(obs):
    ei=obs['elevation_index'];f=obs['features'];angles=obs['angle'][ei];elev=obs['elevation']
    local=np.c_[np.cos(elev)*np.cos(angles),np.cos(elev)*np.sin(angles),np.sin(elev)]
    mat=obs['bodies'].as_matrix()[obs['index'][ei]]
    direction=np.einsum('nij,nj->ni',mat,local)
    lever=np.einsum('nij,nj->ni',mat,np.c_[np.zeros(len(ei)),obs['lever'][ei],np.zeros(len(ei))])
    vertical=obs['lamp'][ei,2]-lever[:,2]
    distance=np.divide(vertical,direction[:,2],out=np.full(len(ei),np.nan),where=abs(direction[:,2])>.10)
    good=np.isfinite(distance)&(distance>.075)&(distance<8.)&(obs['elevation_weight']>.05)
    vector=direction*distance[:,None]+lever
    rows=[]
    for ix in np.unique(obs['index'][ei][good]):
        selected=np.flatnonzero(good&(obs['index'][ei]==ix))
        for j,a in enumerate(selected):
            for b in selected[j+1:]:
                if f.lamp.iloc[ei[a]]==f.lamp.iloc[ei[b]]:continue
                u=vector[a,:2]-vector[b,:2];v=obs['lamp'][ei[a],:2]-obs['lamp'][ei[b],:2]
                ratio=np.linalg.norm(u)/np.linalg.norm(v)
                if not .4<ratio<2.5:continue
                theta=np.arctan2(v[1],v[0])+np.arctan2(u[1],u[0])
                weight=min(obs['elevation_weight'][a],obs['elevation_weight'][b])**2*min(abs(direction[a,2]),abs(direction[b,2]))**2
                rows.append((ix,float(np.arctan2(np.sin(theta),np.cos(theta))),float(weight)))
    if len(rows)<12:return None
    a=np.asarray(rows);ix=a[:,0].astype(int);theta=a[:,1];w=a[:,2]
    # Give every sensor window one total vote, regardless of eye-pair count.
    for i in np.unique(ix):w[ix==i]/=max(w[ix==i].sum(),1e-12)
    grid=np.deg2rad(np.arange(-180,180));width=np.deg2rad(20)
    dif=np.arctan2(np.sin(theta[:,None]-grid),np.cos(theta[:,None]-grid))
    support=np.sum(w[:,None]*np.maximum(0,1-(dif/width)**2)**2,axis=0)
    axis=grid[int(np.argmax(support))]
    for _ in range(3):
        delta=np.arctan2(np.sin(theta-axis),np.cos(theta-axis));keep=abs(delta)<width
        ww=w*np.maximum(0,1-(delta/width)**2)**2
        axis=np.angle(np.sum(ww*np.exp(1j*theta)))
    delta=np.arctan2(np.sin(theta-axis),np.cos(theta-axis));keep=abs(delta)<width
    windows=np.unique(ix[keep]);span=float(np.ptp(obs['times'][windows])) if len(windows) else 0.
    concentration=float(abs(np.sum(w[keep]*np.exp(1j*theta[keep])))/max(w[keep].sum(),1e-12))
    capture.append([int(x) for x in windows])
    if len(windows)<12 or span<4. or concentration<.90:return None
    return dict(axis_deg=float(np.rad2deg(axis)),source='sensor_only_two_lamp_elevation_depth_closure',
        sensor_windows=int(len(windows)),span_s=span,pairs=len(rows),inlier_pairs=int(keep.sum()),
        circular_concentration=concentration,angular_deviation_p50_deg=float(np.median(abs(np.rad2deg(delta[keep])))),
        available_s=60.,uses_video=False,uses_position_labels=False)

def qualify(times, solutions):
    t = list(map(float, times))
    if len(t) < 12 or not all(math.isfinite(x) for x in t):
        return None, 'insufficient_windows'
    gaps = [b-a for a,b in zip(t,t[1:])]
    if any(g <= 0 or g > .75 for g in gaps) or t[-1]-t[0] < 4:
        return None, 'discontinuous_support'
    if len(solutions) != 5:
        return None, 'incomplete_branch_evidence'
    good = []
    for s in solutions:
        try:
            xy = s['eye_xy_m']
            nums = [s['cost'], s['yaw_deg'], s['min_forward_x_m']] + [v for p in xy for v in p]
            if (s['valid'] and s['success'] and all(math.isfinite(v) for v in nums)
                    and xy and s['active_xy_bounds'] == 0 and s['min_forward_x_m'] > .075
                    and all(-3 < x < 6 and .05 < y < 6 for x,y in xy)):
                good.append(s)
        except (KeyError, TypeError, ValueError):
            return None, 'incomplete_branch_evidence'
    if not good:
        return None, 'no_physical_solution'
    best = min(good, key=lambda x:x['cost'])
    def diff(a,b): return abs((a-b+180)%360-180)
    if any(diff(s['yaw_deg'],best['yaw_deg']) > 15 and s['cost'] <= best['cost']*1.1+1 for s in good):
        return None, 'competing_branch'
    return best, 'qualified_candidate_unvalidated'

class JointProblem:
    def __init__(self,windows,base):
        self.ws=windows;self.base=base;self.n=len(windows)
        self.idx=np.concatenate([np.full(len(w['angle']),i,int) for i,w in enumerate(windows)])
        self.R=np.concatenate([np.repeat(w['R'][None],len(w['angle']),axis=0) for w in windows])
        self.lamp=np.concatenate([w['lamp'] for w in windows])
        self.lever=np.concatenate([w['lever'] for w in windows])
        self.az=np.concatenate([w['angle'] for w in windows])
        offsets=np.r_[0,np.cumsum([len(w['angle']) for w in windows])]
        self.ei=np.concatenate([w['ei']+offsets[i] for i,w in enumerate(windows)]).astype(int)
        self.el=np.concatenate([w['elevation'] for w in windows])
        self.std=np.r_[np.concatenate([b.sigmas(w)[:len(w['angle'])] for w in windows]),
                       np.concatenate([b.sigmas(w)[len(w['angle']):] for w in windows])]
        self.z=np.r_[self.az,self.el];self.last=None
        self.lb=np.r_[-np.pi/SCALE_YAW,np.tile(np.array([-3.,.05])+MARGIN,self.n)/SCALE_XY]
        self.ub=np.r_[np.pi/SCALE_YAW,np.tile(np.array([6.,6.])-MARGIN,self.n)/SCALE_XY]

    def arrays(self,u):
        if self.last is not None and np.array_equal(u,self.last):return self.cached
        a=self.base+u[0]*SCALE_YAW;cs,sn=np.cos(a),np.sin(a)
        C=self.R.copy();D=np.zeros_like(C)
        C[:,0,:]=cs*self.R[:,0,:]+sn*self.R[:,1,:]
        C[:,1,:]=sn*self.R[:,0,:]-cs*self.R[:,1,:]
        D[:,0,:]=-sn*self.R[:,0,:]+cs*self.R[:,1,:]
        D[:,1,:]=cs*self.R[:,0,:]+sn*self.R[:,1,:]
        xy=u[1:].reshape(-1,2)*SCALE_XY
        v=self.lamp.copy();v[:,:2]-=xy[self.idx]
        rr=np.einsum('ni,nij->nj',v,C);rr[:,1]-=self.lever
        derivatives=np.stack([np.einsum('ni,nij->nj',v,D)*SCALE_YAW,
                              -C[:,0,:]*SCALE_XY,-C[:,1,:]*SCALE_XY],axis=1)
        x,y,z=rr.T;h2=np.maximum(x*x+y*y,1e-24);h=np.sqrt(h2);r2=np.maximum(h2+z*z,1e-24)
        pred=np.r_[np.arctan2(y,x),np.arctan2(z[self.ei],h[self.ei])]
        residual=self.z-pred;residual[:len(x)]=b.wrap(residual[:len(x)]);residual/=self.std
        az_grad=np.c_[-y/h2,x/h2,np.zeros(len(x))]
        el_grad=np.c_[-z*x/(h*r2),-z*y/(h*r2),h/r2]
        local=np.vstack([np.einsum('nj,nkj->nk',az_grad,derivatives),
                         np.einsum('nj,nkj->nk',el_grad[self.ei],derivatives[self.ei])])
        local=-local/self.std[:,None]
        wi=np.r_[self.idx,self.idx[self.ei]];rows=np.arange(len(residual))
        J=np.zeros((len(residual),1+2*self.n));J[:,0]=local[:,0]
        J[rows,1+2*wi]=local[:,1];J[rows,2+2*wi]=local[:,2]
        G=np.zeros((len(x),1+2*self.n));G[:,0]=derivatives[:,0,0]
        ri=np.arange(len(x));G[ri,1+2*self.idx]=derivatives[:,1,0];G[ri,2+2*self.idx]=derivatives[:,2,0]
        self.last=u.copy();self.cached=(residual,J,rr[:,0]-.075-MARGIN,G,rr,xy,a)
        return self.cached

    def objective(self,u):
        r,J,*_=self.arrays(u);root=np.sqrt(1+r*r)
        return float(np.sum(root-1)),J.T@(r/root)

    def constraints(self,u):return self.arrays(u)[2]
    def constraint_jac(self,u):return self.arrays(u)[3]

    def start(self,shift):
        a=self.base+np.deg2rad(shift);xy=[]
        for w in self.ws:
            eye,_=b.raw_fix(w,a)
            xy.extend(eye if eye is not None else [1.,1.])
        return np.clip(np.r_[np.deg2rad(shift)/SCALE_YAW,np.asarray(xy)/SCALE_XY],self.lb,self.ub)

def initialize(obs):
    hit=seed(obs)
    if hit is None:return None
    windows=[];included=[];excluded=[]
    for i in range(len(obs['times'])):
        w=b.window(obs,i)
        if len(set(w['lamps']))<2:continue
        if len(b.measured(w))<=2:
            excluded.append(dict(index=i,reason='two_or_fewer_scalars_for_two_independent_XY_nuisances'))
            continue
        windows.append(w);included.append(i)
    if not windows:return None
    problem=JointProblem(windows,np.deg2rad(hit['axis_deg']))
    solutions=[]
    for shift in (0,-30,30,-60,60):
        try:
            fit=minimize(problem.objective,problem.start(shift),jac=True,method='SLSQP',
                bounds=list(zip(problem.lb,problem.ub)),
                constraints=[dict(type='ineq',fun=problem.constraints,jac=problem.constraint_jac)],
                options=dict(maxiter=200,ftol=1e-6))
            r,J,g,G,rr,xy,a=problem.arrays(fit.x)
            physical=bool(np.all(xy[:,0]>-3)&np.all(xy[:,0]<6)&np.all(xy[:,1]>.05)&np.all(xy[:,1]<6)&np.all(rr[:,0]>.075))
            good=bool(fit.success and np.isfinite(fit.fun) and np.isfinite(fit.x).all() and physical)
            solutions.append(dict(shift_deg=shift,success=bool(fit.success),status=int(fit.status),message=str(fit.message),
                valid=good,cost=float(fit.fun),yaw_deg=float(np.rad2deg(b.wrap(a))),iterations=int(fit.nit),
                min_forward_x_m=float(rr[:,0].min()),eye_xy_m=xy.tolist(),residuals=r.tolist(),
                active_xy_bounds=int(np.count_nonzero((fit.x[1:]-problem.lb[1:]<1e-5)|(problem.ub[1:]-fit.x[1:]<1e-5)))))
        except Exception as error:
            solutions.append(dict(shift_deg=shift,valid=False,error=str(error)))
    good=[s for s in solutions if s['valid']]
    selected=min(good,key=lambda x:x['cost']) if good else None
    out=hit.copy()
    if selected:
        out['axis_deg']=selected['yaw_deg'];out['source']='bounded_joint_prefix'
    available=float(obs['features'].available_s.max())
    out['legacy_available_s']=out.get('available_s');out['available_s']=available
    records.append(dict(available_s=available,original_axis_deg=hit['axis_deg'],included_indices=included,
        excluded_structurally_underdetermined=excluded,solutions=solutions,
        selected_axis_deg=None if selected is None else selected['yaw_deg'],fallback_to_retained=selected is None))
    return out

def subset(o, indices):
    indices=np.asarray(indices,dtype=int)
    mask=np.isin(o['index'],indices); oldrows=np.flatnonzero(mask)
    rowmap=np.full(len(o['index']),-1,dtype=int); rowmap[oldrows]=np.arange(len(oldrows))
    emask=np.isin(o['elevation_index'],oldrows)
    result=dict(o);result['features']=o['features'].iloc[oldrows].copy().reset_index(drop=True)
    for k in ('angle','lever','lamp','weight'):result[k]=o[k][oldrows].copy()
    result['index']=np.searchsorted(indices,o['index'][oldrows])
    result['elevation_index']=rowmap[o['elevation_index'][emask]]
    for k in ('elevation','elevation_weight'):result[k]=o[k][emask].copy()
    result['times']=o['times'][indices].copy();result['sens']=o['sens'].iloc[indices].copy().reset_index(drop=True)
    result['bodies']=o['bodies'][indices]
    return result

def attempt(obs,now):
    start=time.perf_counter(); event={'available_s':float(now),'reason':'insufficient_windows'}
    ii=np.flatnonzero((obs['times']>=now-12-1e-9)&(obs['times']<=now+1e-9))
    if len(ii)<12:return event
    rolling=subset(obs,ii);capture.clear();seed(rolling)
    if not capture:return event
    ids=capture[-1]
    if not ids:return event
    tail=[ids[-1]]
    for j in reversed(ids[:-1]):
        if float(rolling['times'][tail[0]]-rolling['times'][j])>.75+1e-9:break
        tail.insert(0,j)
    times=rolling['times'][tail]
    event.update(inliers=len(tail),start_s=float(times[0]),end_s=float(times[-1]),max_gap_s=float(max(np.diff(times),default=0)))
    if now-times[-1]>.5+1e-9:event['reason']='stale_suffix';return event
    _,reason=qualify(times,[])
    if reason!='incomplete_branch_evidence':event['reason']=reason;return event
    segment=subset(rolling,tail);capture.clear();hit=seed(segment)
    if not capture or hit is None:event['reason']='seed_recheck_failed';return event
    re_times=segment['times'][capture[-1]]
    _,reason=qualify(re_times,[])
    if reason!='incomplete_branch_evidence' or now-re_times[-1]>.5+1e-9:
        event['reason']='seed_recheck_'+reason;return event
    records.clear();before=len(records);t0=time.perf_counter();initialize(segment);event['solve_s']=time.perf_counter()-t0
    if len(records)==before:event['reason']='joint_no_record';return event
    rec=records[-1];winner,reason=qualify(re_times,rec['solutions'])
    event.update(reason=reason,solutions=rec['solutions'],recheck_inliers=len(re_times),elapsed_s=time.perf_counter()-start)
    if winner:event.update(axis_deg=winner['yaw_deg'],selected_shift=winner['shift_deg'])
    return event

def assemble(windows):
    parts=list(windows);o=dict(parts[0]);offsets=np.cumsum([0]+[len(x['index']) for x in parts])
    o['features']=pd.concat([x['features'] for x in parts],ignore_index=True)
    o['sens']=pd.concat([x['sens'] for x in parts],ignore_index=True)
    o['times']=np.concatenate([x['times'] for x in parts])
    o['bodies']=Rotation.concatenate([x['bodies'] for x in parts])
    o['index']=np.concatenate([np.full(len(x['index']),i,dtype=int) for i,x in enumerate(parts)])
    for k in ('angle','lever','lamp','weight','elevation','elevation_weight'):
        o[k]=np.concatenate([x[k] for x in parts],axis=0)
    o['elevation_index']=np.concatenate([x['elevation_index']+offsets[i] for i,x in enumerate(parts)])
    return o

class Startup:
    """consume(one-window observation dict, now seconds) -> WAIT/READY diagnostic.

    Fields use the existing b.observations schema, with exactly one times/bodies/sens
    entry and local zero-based index/elevation_index. now and sample timestamps are
    on the same clock. Caller handles raw input, reset on new boot, and timeouts.
    READY is latched; no earlier outputs are modified. Not thread-safe.
    """
    def __init__(self):self.windows=deque();self.last_now=None;self.last_center=None;self.result=None
    def consume(self,window,now):
        now=float(now);t=np.asarray(window['times'],dtype=float)
        if len(t)!=1 or not np.isfinite(now) or not np.isfinite(t).all():raise ValueError('one finite timestamp required')
        if self.last_now is not None and (now<=self.last_now or t[0]<=self.last_center):raise ValueError('nonmonotonic window')
        if t[0]>now or now-t[0]>.5+1e-9:raise ValueError('window timestamp future or stale')
        if len(window['index']) and np.any(np.asarray(window['index'])!=0):raise ValueError('index must be local to single window')
        if len(window['features']) and np.any(np.asarray(window['features'].available_s,dtype=float)>now+1e-9):raise ValueError('future optical feature')
        self.last_now=now;self.last_center=float(t[0])
        if self.result is not None:return dict(self.result)
        self.windows.append(copy.deepcopy(window))
        while self.windows and self.windows[0]['times'][0]<now-12-1e-9:self.windows.popleft()
        ev=attempt(assemble(self.windows),now)
        result={'status':'READY' if 'axis_deg' in ev else 'WAIT','event':ev}
        if result['status']=='READY':self.result=result
        return result
