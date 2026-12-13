"""Independent frozen quintic correction evaluator; m/rad/s internally."""
from __future__ import annotations
import json
import math
from pathlib import Path
import numpy as np


def validate_base(law):
    expected = dict(frequency_Hz=1.5,A_deg=[45,45],B_deg=[40,40],A_bias_deg=[0,0],B_bias_deg=[-8,8],
        A_phase_deg=[-30,-30],side_phase_deg=[0,0],phase_warp=0,side_phase_warp=[-.3,-.3],
        A_retime=0,B_retime=0,kappa=0,startup_ramp_s=1,warp_phase_deg=0,two_stroke_phase_deg=0)
    assert all(law[k]==v for k,v in expected.items())


def baseline(t, offsets):
    t = np.atleast_1d(t).astype(float)
    omega=3*np.pi
    x=omega*t
    phase=x-.3*np.sin(x)
    pd=omega*(1-.3*np.cos(x)); pdd=.3*omega**2*np.sin(x); pddd=.3*omega**3*np.cos(x)
    theta=phase[:,None]+np.deg2rad([-30,0,-30,0])[None,:]
    sn,cs=np.sin(theta),np.cos(theta)
    amp=np.deg2rad([45,40,-45,-40])
    bias=np.deg2rad([0,-8,0,8])
    q0=np.column_stack((cs[:,0],sn[:,1],cs[:,2],sn[:,3]))*amp+bias
    f1=np.column_stack((-sn[:,0],cs[:,1],-sn[:,2],cs[:,3]))*amp
    f2=np.column_stack((-cs[:,0],-sn[:,1],-cs[:,2],-sn[:,3]))*amp
    f3=-f1
    v0=f1*pd[:,None]
    a0=f2*pd[:,None]**2+f1*pdd[:,None]
    j0=f3*pd[:,None]**3+3*f2*(pd*pdd)[:,None]+f1*pddd[:,None]
    u=np.clip(t,0,1)[:,None]
    r=u**3*(10+u*(-15+6*u)); rd=30*u*u*(1-u)**2
    rdd=60*u*(1-u)*(1-2*u)
    rddd=np.where((t>0)&(t<1),60*(1-6*t+6*t*t),0)[:,None]
    return (np.asarray(offsets)+r*q0,r*v0+rd*q0,r*a0+2*rd*v0+rdd*q0,
            r*j0+3*rd*a0+3*rdd*v0+rddd*q0)


def baseline_bounds():
    omega=3*np.pi; amp=np.deg2rad([45,40,45,40]); q=amp+np.deg2rad([0,8,0,8])
    p=1.3*omega; p2=.3*omega**2; p3=.3*omega**3
    v=amp*p; acc=amp*(p*p+p2); jerk=amp*(p**3+3*p*p2+p3)
    return dict(speed=v+1.875*q, acceleration=acc+3.75*v+(10/np.sqrt(3))*q,
        jerk=jerk+3*1.875*acc+3*(10/np.sqrt(3))*v+60*q)


def derivative_coefficients(c, knots, order):
    d=np.asarray(c).copy()
    h=np.diff(knots)[None,:,None]
    for _ in range(order):
        d=(len(d)-1)*np.diff(d,axis=0)/h
    return d


def bernstein_eval(c,z):
    # de Casteljau: evaluation independent of scipy's BPoly implementation.
    val=np.asarray(c).copy()
    for degree in range(len(val)-1,0,-1):
        val=(1-z)[None,:,None]*val[:-1]+z[None,:,None]*val[1:]
    return val[0]


class Motion:
    def __init__(self,data):
        if isinstance(data,(str,Path)):
            data=json.loads(Path(data).read_text('utf-8-sig'))
        assert data['schema']=='return_quintic_correction_v1'
        validate_base(data['base_law'])
        self.data=data
        self.ref=np.asarray(data['offsets_saved_rad'])
        self.knots=np.asarray(data['return_knots_s'])
        self.c=np.asarray(data['correction_bernstein_rad'])
        assert self.c.shape==(6,len(self.knots)-1,4) and self.knots[0]==0 and np.all(np.diff(self.knots)>0)
        self.coeffs=[derivative_coefficients(self.c,self.knots,k) for k in range(4)]
        self.frequency=1.5; self.ramp=1.; self.period=2/3
        self.activation=data['activation_s']; self.duration=float(self.knots[-1])
        self.end=self.activation+self.period
        self.guard=np.asarray(data.get('continuous_bounds',{}).get('speed_rad_s',[np.nan]*4))

    def state(self,t,derivatives=2):
        t=np.atleast_1d(t).astype(float)
        states=list(baseline(t,self.ref))
        local=np.remainder(t-self.activation,self.period)
        eps=16*np.finfo(float).eps*self.period
        local[(local<eps)|(self.period-local<eps)]=0.
        inside=(t>self.activation)&(local>0)&(local<self.duration)
        if inside.any():
            x=local[inside]
            i=np.clip(np.searchsorted(self.knots,x,side='right')-1,0,len(self.knots)-2)
            z=(x-self.knots[i])/(self.knots[i+1]-self.knots[i])
            for order in range(derivatives):
                states[order][inside]+=bernstein_eval(self.coeffs[order][:,i,:],z)
        return tuple(states[:derivatives])

    def __call__(self,t,periodic=False):
        # The full verifier uses this scalar evaluator for the actual startup.
        if periodic and t<self.activation:
            t += math.ceil((self.activation-t)/self.period+1)*self.period
        q,v=self.state([t])
        return q[0],v[0]

    def speed_bounds(self):
        assert np.isfinite(self.guard).all() and (self.guard>0).all()
        return self.guard
