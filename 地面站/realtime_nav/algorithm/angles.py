"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import numpy as np
import pandas as pd
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull, cKDTree
from functools import lru_cache
from .assets import CAL
FLOOR=np.array(CAL['floor_mv'])
QUAD=np.array(CAL['quad']); W=np.array(CAL['quad_weight'])
KEY=['sid','t_s','eye','lamp']
MODELS={(m['eye'],m['method']):m for m in CAL['models']}
OLD_CURVE={(m['holdout'],m['eye'],m['method']):m for m in CAL['old_curves']}
SHAPE={(m['holdout'],m['eye']):m for m in CAL['old_shapes']}
_grid_cache={}

@lru_cache(maxsize=16)
def _curve(knots, values):
    curve=PchipInterpolator(knots,values,extrapolate=False)
    return curve,curve.derivative()

@lru_cache(maxsize=16)
def _hull(uv, center, scale):
    return ConvexHull((np.asarray(uv)-center)/scale).equations
def warmup():
    for eye in (0,1):
        model_grid(MODELS[eye,'shape']); model_grid(SHAPE[0,eye])


def canonical_q(f):
    u=f.u.to_numpy();v=f.v.to_numpy();d=f['diag'].to_numpy()
    return np.c_[1+u-v+d,1+u+v-d,1-u+v+d,1-u-v-d]/4

def decode(p,ellipse):
    if ellipse:return np.asarray(p)
    return np.r_[p[:5],p[4],0.,0.]

def forward(p,angles,ellipse,power=1):
    ox,oy,fx,fy,lsx,lsy,k,rho=decode(p,ellipse)
    aa=np.atleast_2d(angles)*np.pi/180
    tx=np.tan(aa[:,0]);ty=np.tan(aa[:,1])/np.cos(aa[:,0])
    sx,sy=np.exp(lsx),np.exp(lsy)
    xx=sx*sx*(1+k*tx*tx);yy=sy*sy*(1+k*ty*ty);xy=sx*sy*(rho+k*tx*ty)
    det=xx*yy-xy*xy
    dx=QUAD[None,:,:,0]-(ox-fx*tx)[:,None,None]
    # The optical image is inverted on both sensor axes after the one-time board transform.
    dy=QUAD[None,:,:,1]-(oy-fy*ty)[:,None,None]
    radius2=(yy[:,None,None]*dx*dx-2*xy[:,None,None]*dx*dy+xx[:,None,None]*dy*dy)/det[:,None,None]
    exponent=-.5*np.maximum(radius2,0)**power
    exponent-=exponent.max(axis=(1,2),keepdims=True)
    q=(np.exp(exponent)*W).sum(axis=2)
    return q/q.sum(axis=1,keepdims=True)

def invert(m, f):
    """Same frozen grid, tree, optimizer and tolerances; cache fixed model grid."""
    grid,tree=model_grid(m)
    observed=canonical_q(f);_,indices=tree.query(observed)
    angles=[];resids=[];condition=[]
    for obs,start in zip(observed,grid[indices]):
        def residual(a):return forward(m['params'],a,m['ellipse'],m['power'])[0]-obs
        ans=least_squares(residual,start,bounds=([-75,-45],[75,70]),max_nfev=35,ftol=1e-8,gtol=1e-8,xtol=1e-8)
        angles.append(ans.x);resids.append(np.linalg.norm(ans.fun))
        sv=np.linalg.svd(ans.jac,compute_uv=False)
        condition.append(sv[0]/max(sv[-1],1e-15))
    return np.asarray(angles),np.asarray(resids),np.asarray(condition)

def model_grid(m):
    key=(tuple(m['params']),m['ellipse'],m['power'])
    if key not in _grid_cache:
        ag,eg=np.meshgrid(np.arange(-70,70.01,2.),np.arange(-40,65.01,2.))
        grid=np.c_[ag.ravel(),eg.ravel()]
        q=np.vstack([forward(m['params'],g,m['ellipse'],m['power']) for g in np.array_split(grid,16)])
        _grid_cache[key]=(grid,cKDTree(q))
    return _grid_cache[key]

def quadrants(f):
    sign=1-2*f.eye.to_numpy()
    u=f.u.to_numpy()*sign;v=f.v.to_numpy()*sign;d=f['diag'].to_numpy()
    return np.column_stack([1+u-v+d,1+u+v-d,1-u+v+d,1-u-v-d])/4

def effective_u(f,gain):
    q=quadrants(f)*np.asarray(gain)
    return (1-2*f.eye.to_numpy())*(q@np.array([1,1,-1,-1]))/np.maximum(q.sum(axis=1),1e-10)

def extras(f):
    return np.column_stack([f.u.to_numpy()*f.v.to_numpy()**2,f.v.to_numpy()])

def predict(m,f):
    x=effective_u(f,m['gain']) if 'gain' in m else f.u.to_numpy()
    lo,hi=m['support'];inside=(x>=lo)&(x<=hi)
    if 'knots' in m:
        pp,dp=_curve(tuple(m['knots']),tuple(m['values']))
        # For fixed-denominator diagnostics only, use bounded endpoint tangent continuation.
        # Production admission still rejects all x outside training support.
        xx=np.clip(x,lo,hi);deriv=dp(xx);pred=pp(xx)+deriv*(x-xx)
    else:
        pred=np.polynomial.polynomial.polyval(x,m['coef'])
        deriv=np.polynomial.Polynomial(m['coef']).deriv()(x)
        a,b=m['branch'];inside &= (x>=a)&(x<=b)
        if 'extra_coef' in m:
            z=(extras(f)-m['extra_mean'])/m['extra_sd']
            pred+=z@np.asarray(m['extra_coef'])
            deriv+=f.v.to_numpy()**2/m['extra_sd'][0]*m['extra_coef'][0]
            inside &= f.v.between(*m['v_support']).to_numpy()
        if 'lamp_bias' in m:pred+=2*(f.lamp.to_numpy()-2.5)*m['lamp_bias']
    inside &= deriv<0
    return pred,inside,np.minimum(x-lo,hi-x)

def blend_weight(support,limit,f):
    scale=np.asarray(support['scale']);center=np.asarray(support['center'])
    equations=_hull(tuple(map(tuple,support['uv'])),tuple(center),tuple(scale))
    xy=(f[['u','v']].to_numpy()-center)/scale
    margin=np.min(-(xy@equations[:,:2].T+equations[:,2]),axis=1)
    w=np.clip(margin/.15,0,1)
    w*=np.clip((limit-f.shape_residual.to_numpy())/(.5*limit),0,1)
    w*=np.clip((10-f.shape_condition.to_numpy())/5,0,1)
    w*=np.clip((45-abs(f.pred_shape.to_numpy()))/5,0,1)
    return w

def apply(g, mono, guard, shape):
    f=g.copy()
    p,inside,margin=predict(mono,f)
    c,domain,_=predict(guard,f)
    a,resid,cond=invert(shape,f)
    f['pred_shape']=a[:,0];f['shape_residual']=resid;f['shape_condition']=cond
    w=blend_weight(shape['support'],shape['residual_limit'],f)
    pred=p+w*(a[:,0]-p)
    ok=f.valid.to_numpy()&f.fresh.to_numpy()&(f.total_mv.to_numpy()>=FLOOR[f.eye])
    ok &= inside&domain&(abs(c)<=45)&(abs(pred)<=45)
    f['accepted']=ok;f['angle_raw_deg']=np.where(ok,pred,np.nan)
    f['angle_monotone_deg']=np.where(ok,p,np.nan)
    f['pred_diagnostic']=np.where(f.valid,pred,np.nan)
    f['shape_weight']=w;f['margin_u']=margin
    f['elevation_diagnostic_deg']=a[:,1]
    f['elevation_candidate_deg']=np.where(ok&(w>0),a[:,1],np.nan)
    f['uses_imu']=False
    return f

def replay(z, eye, orig, mono, guard, new_shape):
    old_m = OLD_CURVE[orig,eye,"mono45"]
    old_c = OLD_CURVE[orig,eye,"cubic60"]
    shape = SHAPE[orig,eye]
    a = apply(z, old_m, old_c, shape)
    b = apply(z, mono, guard, new_shape)
    assert np.array_equal(a.index,b.index)
    a["A_ok"],a["A_deg"],a["A_diag"] = a.accepted,a.angle_raw_deg,a.pred_diagnostic
    a["B_ok"],a["B_deg"],a["B_diag"] = b.accepted,b.angle_raw_deg,b.pred_diagnostic
    a["A_el"],a["B_el"] = a.elevation_candidate_deg,b.elevation_candidate_deg
    return a

def predict_carriers(f, bank):
    return pd.concat([replay(z, e, 0, bank[e,"mono45"],bank[e,"cubic60"],bank[e,"shape"])
                      for e,z in f[f.lamp>0].groupby("eye")]).sort_values(KEY)

def shape_admitted(f):
    return f.B_ok&f.snr.ge(5)&f.B_shape_residual.le(.035)&f.B_shape_condition.lt(10)&f.B_pred_shape.abs().le(45)&f.B_elevation_diagnostic_deg.between(-40,50)

def extended(f,support):
    f=f.copy()
    for eye in (0,1):
        ix=np.flatnonzero(f.eye.to_numpy()==eye);s=support[str(eye)]
        xy=(f.iloc[ix][['u','v']].to_numpy()-s['center'])/s['scale'];eq=np.asarray(s['equations'])
        margin=np.min(-(xy@eq[:,:2].T+eq[:,2]),axis=1)
        w=np.clip(margin/.15,0,1)
        w*=np.clip((.035-f.B_shape_residual.to_numpy()[ix])/.0175,0,1)
        w*=np.clip((10-f.B_shape_condition.to_numpy()[ix])/5,0,1)
        w*=np.clip((45-abs(f.B_pred_shape.to_numpy()[ix]))/5,0,1)
        w*=shape_admitted(f.iloc[ix]).to_numpy()
        old=f.B_shape_weight.to_numpy()[ix]
        use=w>0
        f.loc[ix[use],'B_el']=f.B_elevation_diagnostic_deg.to_numpy()[ix[use]]
        f.loc[ix,'B_shape_weight']=np.maximum(old,w)
    return f

def design(f,model,kind):
    a=f.B_deg.to_numpy()/45.;ee=f.eye.to_numpy(int)
    ep=np.asarray(model['elevation_correction'])[ee]
    el=(f.B_el.to_numpy()*(1+ep[:,1])+ep[:,0])/30.
    has=np.isfinite(el)
    el=np.where(has,np.clip(el,-1.5,1.8),0.)
    eweight=np.sqrt(f.B_shape_weight.to_numpy())*has
    if kind=='bias':return np.ones((len(f),1))
    if kind=='linear':return np.c_[np.ones(len(f)),a]
    if kind=='coupled':return np.c_[np.ones(len(f)),a,el*eweight,a*el*eweight]
    raise ValueError(kind)

def apply_coupling(f,model):
    if 'azimuth_cross_calibration' not in model:return f
    f=f.copy();c=model['azimuth_cross_calibration'];X=design(f,model,c['kind']);delta=np.zeros(len(f))
    for eye in (0,1):
        ix=f.eye.to_numpy()==eye;delta[ix]=X[ix]@np.asarray(c['per_eye'][str(eye)]['coefficients_deg'])
    delta=np.clip(delta,-c['correction_clip_deg'],c['correction_clip_deg'])
    f['azimuth_before_coupling_deg']=f.B_deg;f['azimuth_correction_deg']=delta
    f['B_deg']=f.B_deg+delta
    return f

def corrected(g,m):
    b=g.B_deg.to_numpy(float);eye=g.eye.to_numpy(int);p=np.asarray(m["correction"])
    return b+p[eye,0]+p[eye,1]*b+p[eye,2]*(b*b/45-15)

def admitted(f,config):
    good=f.B_ok&f.snr.ge(5.)&f.B_deg.notna()
    gate=config.get('quality','historical_A')
    if gate=='historical_A':good &= f.shape_residual.le(.035)
    elif gate=='correct_B':good &= f.B_shape_residual.le(.035)
    else:raise ValueError(gate)
    return good
