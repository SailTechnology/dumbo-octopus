"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import numpy as np
from scipy.optimize import least_squares
from .assets import CAL
CFG=dict(CAL['kernel_config'])
EYE=np.array(CAL['eye_cm']); PORT=np.array(CAL['port_cm'])


def wrap(x):return np.arctan2(np.sin(x),np.cos(x))

def basis(a):return np.array([[np.cos(a),np.sin(a)],[np.sin(a),-np.cos(a)]])

def basis_derivative(a):return np.array([[-np.sin(a),np.cos(a)],[np.cos(a),np.sin(a)]])

def orientation(a,R):
    B=np.eye(3);B[:2,:2]=basis(a);return B@R

def window(o,i):
    ids=np.flatnonzero(o['index']==i);k0=int(ids[0]) if len(ids) else 0
    mask=np.isin(o['elevation_index'],ids)
    return dict(angle=o['angle'][ids],lever=o['lever'][ids],lamp=o['lamp'][ids],
        weight=o['weight'][ids],ei=o['elevation_index'][mask]-k0,
        elevation=o['elevation'][mask],ew=o['elevation_weight'][mask],
        lamps=o['features'].lamp.to_numpy(int)[ids],R=o['bodies'][i].as_matrix())

def ray(x,w,eye_state=False):
    C=orientation(x[4],w['R'])
    eye=x[:2] if eye_state else x[:2]+(C@(EYE/100))[:2]
    rr=w['lamp'].copy();rr[:,:2]-=eye
    rr=rr@C;rr[:,1]-=w['lever']
    return rr

def measured(w):return np.r_[w['angle'],w['elevation']]

def predicted(x,w):
    rr=ray(x,w);ei=w['ei']
    return np.r_[np.arctan2(rr[:,1],rr[:,0]),np.arctan2(rr[ei,2],np.hypot(rr[ei,0],rr[ei,1]))]

def residual(z,p,w):
    rr=z-p;rr[:len(w['angle'])]=wrap(rr[:len(w['angle'])]);return rr

def sigmas(w):
    return np.r_[np.deg2rad(CFG['azimuth_sigma_deg'])/np.maximum(w['weight'],.05),
                  np.deg2rad(CFG['elevation_sigma_deg'])/np.maximum(w['ew'],.05)]

def raw_fix(w,axis):
    if len(set(w['lamps']))<2:return None,dict(reason='less_than_two_lamps')
    C=orientation(axis,w['R']);a=w['angle']
    normal=np.c_[-np.sin(a),np.cos(a),np.zeros(len(a))]@C.T
    A=normal[:,:2];rhs=np.sum(normal*w['lamp'],axis=1)-np.cos(a)*w['lever']
    seed=np.linalg.lstsq(A*w['weight'][:,None],rhs*w['weight'],rcond=None)[0]
    condition=float(np.linalg.cond(A*w['weight'][:,None]))
    if not np.isfinite(seed).all() or condition>CFG['raw_max_condition']:
        return None,dict(reason='weak_ray_geometry',condition=condition)
    def fun(p):
        x=np.r_[p,np.zeros(2),axis];r=ray(x,w,True);ei=w['ei']
        pred=np.r_[np.arctan2(r[:,1],r[:,0]),np.arctan2(r[ei,2],np.hypot(r[ei,0],r[ei,1]))]
        return residual(measured(w),pred,w)/sigmas(w)
    bounds=(np.array([-3.,.05]),np.array([6.,6.]))
    op=least_squares(fun,np.clip(seed,bounds[0]+1e-7,bounds[1]-1e-7),bounds=bounds,
        loss='soft_l1',f_scale=1.,max_nfev=60,ftol=1e-6,xtol=1e-6,gtol=1e-6)
    if not np.isfinite(op.x).all():return None,dict(reason='nonfinite')
    return op.x,dict(reason='independent_window_solution',condition=condition,
        at_bound=bool(np.any(op.x-bounds[0]<1e-4) or np.any(bounds[1]-op.x<1e-4)),
        optimizer_success=bool(op.success),normalized_residual_rms=float(np.sqrt(np.mean(fun(op.x)**2))))

def propagate(x,P,t0,t1,imu):
    dt=t1-t0;dp,dv,used=imu.integral(t0,t1);B=basis(x[4]);D=basis_derivative(x[4])
    y=x.copy();y[:2]+=x[2:4]*dt+B@dp;y[2:4]+=B@dv
    F=np.eye(5);F[0,2]=F[1,3]=dt;F[:2,4]=D@dp;F[2:4,4]=D@dv
    Q=np.zeros((5,5));g=np.array([dt*dt/2,dt]);Qsmall=np.outer(g,g)*CFG['acceleration_sigma_mps2']**2
    for k in (0,1):Q[np.ix_([k,k+2],[k,k+2])]=Qsmall
    Q[4,4]=np.deg2rad(CFG['heading_walk_deg_sqrt_s'])**2*dt
    return y,F@P@F.T+Q,used

def row_top(body_xy,axis,R,m):
    pool=body_xy+(orientation(axis,R)@(PORT/100))[:2]
    T,origin=frame_transform(m['optical'])
    return (pool@T+origin)*100

def frame_transform(model):
    lamp=np.asarray(model["landmarks_m"]);v=lamp[-1,:2]-lamp[0,:2];v/=np.linalg.norm(v)
    return np.array([[-v[0],-v[1]],[-v[1],v[0]]]),lamp[2,:2]
