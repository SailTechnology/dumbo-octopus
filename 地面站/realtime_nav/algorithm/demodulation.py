"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import numpy as np
from scipy.optimize import minimize_scalar, brentq
from .assets import CAL
BASE=np.array(CAL['bank_hz']); LSB_MV=CAL['lsb_mv']; W=.5
GRID=np.arange(720)*np.pi/720
NORMALS=np.stack([-np.sin(GRID),np.cos(GRID)],axis=-1)


def fit(tt,y,center,width,am,high,taper,noise):
    freq=np.r_[BASE,300.,400.] if high else BASE
    d=tt-center;ph=d[:,:,None]*(2*np.pi*freq)
    car=np.stack([np.sin(ph),np.cos(ph)],axis=-1).reshape(4,tt.shape[1],-1)
    cols=[car,np.ones_like(d)[:,:,None],(d/width)[:,:,None],np.maximum(d/width,0)[:,:,None]]
    if am:
        which=np.flatnonzero(np.isin(freq,[100.,200.]))
        cs=np.ravel(np.column_stack([2*which,2*which+1]))
        cols.append(car[:,:,cs]*(d/width)[:,:,None])
    A=np.concatenate(cols,axis=2);n,p=A.shape[1:]
    if n<p+6:return None
    Y=y-np.median(y,axis=1,keepdims=True)
    pos=np.clip(d/width+.5,0,1)
    if taper=='hann':basew=.5-.5*np.cos(2*np.pi*pos)
    elif taper=='tukey':
        a=.5;basew=np.ones_like(d)
        low=pos<a/2;highmask=pos>1-a/2
        basew[low]=.5*(1+np.cos(np.pi*(2*pos[low]/a-1)))
        basew[highmask]=.5*(1+np.cos(np.pi*(2*pos[highmask]/a-2/a+1)))
    else:basew=np.ones_like(d)
    weights=basew.copy()
    eff_df=np.full(4,p,dtype=float)
    for it in range(3):
        w=np.sqrt(weights);aw=A*w[:,:,None]
        if noise=='ridge':
            scale=np.maximum(np.linalg.norm(aw,axis=1),1e-10)
            B=aw/scale[:,None,:];BT=B.transpose(0,2,1)
            gram=BT@B
            penalty=np.zeros(p)
            penalty[2*len(BASE):2*len(freq)]=1.
            if am:penalty[-4:]=1.
            choices=[]
            for strength in [.1,1.,10.,100.]:
                inv0=np.linalg.solve(gram+np.diag(1e-10+strength*penalty)[None],BT)/scale[:,:,None]
                c0=(inv0@(Y*w)[:,:,None])[:,:,0]
                e0=Y-(A@c0[:,:,None])[:,:,0]
                df0=np.trace(inv0@aw,axis1=1,axis2=2)
                gcv=(weights*e0**2).sum(axis=1)/np.maximum(5,n-df0)**2
                choices.append((inv0,df0,gcv))
            pick=np.argmin(np.stack([z[2] for z in choices]),axis=0)
            inv=np.stack([choices[pick[j]][0][j] for j in range(4)])
            eff_df=np.array([choices[pick[j]][1][j] for j in range(4)])
        else:
            inv=np.linalg.pinv(aw,rcond=1e-7)
        coeff=(inv@(Y*w)[:,:,None])[:,:,0]
        err=Y-(A@coeff[:,:,None])[:,:,0]
        mad=np.maximum(LSB_MV,1.4826*np.median(abs(err-np.median(err,axis=1,keepdims=True)),axis=1))
        if it!=2:weights=basew*np.minimum(1.,2.5*mad[:,None]/np.maximum(abs(err),1e-10))
    ident=(np.diagonal(inv@aw,axis1=1,axis2=2)[:,:8]>.995).all()
    sigma=np.maximum(mad,np.sqrt((weights*err**2).sum(axis=1)/np.maximum(5.,weights.sum(axis=1)-eff_df)))
    variance=(inv*inv).sum(axis=2)[:,:8]
    if taper!='rect':
        # A deterministic taper is not inverse noise variance. Use the actual linear operator.
        L=inv*np.sqrt(weights)[:,None,:]
        variance=(L*L).sum(axis=2)[:,:8]
        sigma=np.maximum(mad,np.sqrt(np.mean(err**2,axis=1)*n/max(n-p,5)))
    covdiag=sigma[:,None]**2*variance
    if noise=='ridge':
        L=inv*np.sqrt(weights)[:,None,:]
        covdiag=sigma[:,None]**2*(L[:,:8,:]**2).sum(axis=2)
    if noise=='hac':
        # Bartlett HAC of coefficient influences, preserving each carrier's response.
        L=inv*np.sqrt(weights)[:,None,:]
        infl=L[:,:8,:]*err[:,None,:]
        diag=(infl**2).sum(axis=2)
        for lag in range(1,5):
            diag+=2*(1-lag/5)*(infl[:,:,lag:]*infl[:,:,:-lag]).sum(axis=2)
        covdiag=np.maximum(diag*n/max(n-p,5),LSB_MV**2*variance)
    se=np.sqrt(covdiag[:,::2]+covdiag[:,1::2])
    iq=(coeff[:,:8:2]+1j*coeff[:,1:8:2])*np.exp(-2j*np.pi*center*freq[:4])
    singular=np.linalg.svd(aw,compute_uv=False)
    info=dict(n=n,p=p,condition=float(np.max(singular[:,0]/np.maximum(singular[:,-1],1e-16))),
              effective_n=float(np.min(weights.sum(axis=1)**2/np.sum(weights**2,axis=1))),
              effective_df=float(np.mean(eff_df)))
    return dict(iq=iq.T,se=se.T,valid=bool(ident),info=info,A=A,coeff=coeff,
        L=inv*np.sqrt(weights)[:,None,:],sigma=sigma,weights=weights,err=err,
        projection=np.diagonal(inv@aw,axis1=1,axis2=2),freq=freq,
        conditional_variance_diagonal=covdiag)

def diagnostics(spec):
    p=spec['iq'];se=spec['se']
    C=p.sum(axis=-1);a=abs(C);unc=np.linalg.norm(se,axis=-1)
    coh=a/np.maximum(abs(p).sum(axis=-1),1e-12)
    q=(p*np.conj(C[...,None])/np.maximum(a[...,None],1e-12)).real
    return C,a,unc,coh,q

def circ(d):
    return np.arctan2(np.sin(d),np.cos(d))

def project(p,se):
    """Rank-one fit in R2 using 1/trace(Cq) as isotropic precision.

    min sum_q wq ||bq-aq*u||^2, ||u||=1. Principal eigenvector of
    sum_q wq bq bq^T gives u. aq are signed; no positivity clipping.
    The isotropic assumption is explicit: no calibrated covariance claim.
    """
    p=np.asarray(p,complex);se=np.asarray(se,float)
    assert p.shape==se.shape and p.shape[-1]==4
    b=np.stack([p.real,p.imag],axis=-1)
    # Normalizing weights avoids unnecessarily large scales and is invariant.
    variance=np.maximum(se**2,np.finfo(float).tiny)
    w=variance.min(axis=-1,keepdims=True)/variance
    H=np.einsum('...q,...qi,...qj->...ij',w,b,b)
    values,vectors=np.linalg.eigh(H);u=vectors[...,-1]
    C=p.sum(axis=-1);amp=abs(C)
    axis=np.stack([C.real,C.imag],axis=-1)/np.maximum(amp[...,None],1e-12)
    u*=np.where(np.sum(u*axis,axis=-1)>=0,1.,-1.)[...,None]
    gap=values[...,1]-values[...,0]
    usable=(amp>1e-12)&(gap>1e-12*np.maximum(values[...,1],1e-30))
    u=np.where(usable[...,None],u,axis)
    projected=np.sum(b*u[...,None,:],axis=-1)
    denominator=projected.sum(axis=-1)
    usable&=denominator>1e-12
    old=(p*np.conj(C[...,None])/np.maximum(amp[...,None],1e-12)).real
    # Keep the original total signal amplitude and admission statistics.
    # q/amp is now the fitted signed amplitude fraction (sum equals one).
    q=projected*amp[...,None]/np.maximum(denominator[...,None],1e-12)
    q=np.where(usable[...,None],q,old)
    delta=np.arctan2(axis[...,0]*u[...,1]-axis[...,1]*u[...,0],np.sum(axis*u,axis=-1))
    return q,dict(phase_delta_deg=np.degrees(delta),used=usable,
                  eigenvalues=values,weights=w,axis=u,projection=projected)

def covariance(fit,center):
    """iq=(sin coefficient + i*cos coefficient)*exp(-i*2*pi*f*center)."""
    L=fit['L'][:,:8,:].reshape(4,4,2,-1)
    V=np.einsum('qlin,qljn->qlij',L,L)*fit['sigma'][:,None,None,None]**2
    theta=-2*np.pi*center*fit['freq'][:4]
    R=np.array([[[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]] for t in theta])
    V=np.einsum('lab,qlbc,ldc->qlad',R,V,R).transpose(1,0,2,3)
    np.testing.assert_allclose(np.trace(V,axis1=-2,axis2=-1),fit['se']**2,rtol=2e-12,atol=1e-12)
    return V

def profile(phi,b,C):
    """Eliminate four signed amplitudes; n is perpendicular to phase direction."""
    n=np.array([-np.sin(phi),np.cos(phi)])
    return float(np.sum((b@n)**2/np.einsum('i,qij,j->q',n,C,n)))

def profile_derivative(phi,b,C):
    n=np.array([-np.sin(phi),np.cos(phi)])
    nd=np.array([-np.cos(phi),-np.sin(phi)])
    z=b@n;zd=b@nd
    v=np.einsum('i,qij,j->q',n,C,n)
    vd=2*np.einsum('i,qij,j->q',nd,C,n)
    return float(np.sum(2*z*zd/v-z*z*vd/(v*v)))

def project_one(p,se,C):
    retained,prior=project(p,se)
    b=np.stack([p.real,p.imag],axis=-1)
    total=p.sum();amp=abs(total)
    info=dict(used=False,reason='invalid_covariance',phase_delta_deg=0.,objective_before=0.,objective_after=0.,
              maximum_covariance_axis_ratio=0.,maximum_abs_iq_correlation=0.,local_minima=0)
    if not np.isfinite(b).all() or not np.isfinite(C).all() or amp<=1e-12:return retained,info
    C=(C+C.transpose(0,2,1))*.5
    eigen=np.linalg.eigvalsh(C)
    if eigen.min()<=0 or np.min(eigen[:,0]/eigen[:,1])<=1e-12:return retained,info
    info['maximum_covariance_axis_ratio']=float(np.max(eigen[:,1]/eigen[:,0]))
    info['maximum_abs_iq_correlation']=float(np.max(abs(C[:,0,1])/np.sqrt(C[:,0,0]*C[:,1,1])))
    # A common scale does not alter the minimizer; keep numerical sizes bounded.
    C=C/np.max(np.trace(C,axis1=-2,axis2=-1));b_norm=b/amp
    vals=np.sum((NORMALS@b_norm.T)**2/np.einsum('ki,qij,kj->kq',NORMALS,C,NORMALS),axis=1)
    phi0=float(np.arctan2(prior['axis'][1],prior['axis'][0]))
    best=(profile(phi0,b_norm,C),phi0)
    if float(np.ptp(vals))<=1e-12*max(float(np.max(abs(vals))),1e-30):
        info['reason']='flat_profile';return retained,info
    minima=np.flatnonzero((vals<=np.roll(vals,1))&(vals<=np.roll(vals,-1)))
    info['local_minima']=int(len(minima))
    for k in minima:
        g=float(GRID[k]);step=np.pi/720
        left,right=g-step,g+step
        dl=profile_derivative(left,b_norm,C);dr=profile_derivative(right,b_norm,C)
        if dl<0 and dr>0:
            phi=brentq(profile_derivative,left,right,args=(b_norm,C),xtol=5e-15,rtol=4*np.finfo(float).eps,maxiter=100)
            value=profile(phi,b_norm,C)
            if np.isfinite(value) and value<best[0]:best=(value,float(phi))
        else:
            sol=minimize_scalar(profile,args=(b_norm,C),bounds=(left,right),method='bounded',
                                options={'xatol':1e-11,'maxiter':100})
            if sol.success and np.isfinite(sol.fun) and sol.fun<best[0]:best=(float(sol.fun),float(sol.x))
    cost,phi=best;u=np.array([np.cos(phi),np.sin(phi)])
    if np.dot(u,[total.real,total.imag])<0:u=-u
    W=np.linalg.inv(C)
    amplitudes=np.einsum('i,qij,qj->q',u,W,b)/np.einsum('i,qij,j->q',u,W,u)
    denominator=amplitudes.sum()
    if not np.isfinite(amplitudes).all() or denominator<=1e-12:
        info['reason']='nonpositive_total_projection';return retained,info
    revised=amplitudes*amp/denominator
    axis=prior['axis']
    delta=np.arctan2(axis[0]*u[1]-axis[1]*u[0],np.dot(axis,u))
    info.update(used=True,reason='gls',phase_delta_deg=float(np.degrees(delta)),
                objective_before=profile(phi0,b_norm,C),objective_after=cost)
    return revised,info
