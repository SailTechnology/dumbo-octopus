"""Inference-only radiometric functions: no file or reference access."""
import numpy as np

def angular_terms(azimuth, elevation):
    a, b = np.asarray(azimuth)/45, np.asarray(elevation)/30
    return np.column_stack([a, b, a*a, b*b, a*b])

def sensor_measurements(frame, model):
    p = np.asarray(model['parameters'])
    eye, lamp = frame.eye.to_numpy(int), frame.lamp.to_numpy(int)
    gid = eye*3+lamp-1
    terms = angular_terms(frame.B_deg.to_numpy(), frame.B_el.to_numpy())
    intercept = p[gid]+np.sum(terms*p[6:16].reshape(2,5)[eye], axis=1)
    log_amplitude = np.log(np.maximum(frame.total_mv.to_numpy(), 1e-30))
    relative = frame.amplitude_uncertainty_mv.to_numpy()/frame.total_mv.to_numpy()
    good = (frame.valid.eq(True).to_numpy() & frame.B_ok.eq(True).to_numpy() &
            frame.snr.ge(5).to_numpy() & frame.B_shape_residual.le(.035).to_numpy() &
            np.isfinite(terms).all(axis=1) & np.isfinite(relative) &
            (relative >= 0) & (relative <= .2) & frame.total_mv.gt(0).to_numpy())
    domain = np.zeros(len(frame), bool)
    for e in (0,1):
        mask = eye == e
        hull = np.asarray(model['shape_hull_normalized'][str(e)])
        domain[mask] = np.all(terms[mask,:2]@hull[:,:2].T+hull[:,2] <= 1e-10, axis=1)
    z = log_amplitude-intercept
    k = model['k_per_m']
    lo, hi = np.full(len(frame), .01), np.full(len(frame),100.)
    for _ in range(64):
        mid = (lo+hi)/2
        right = -2*np.log(mid)-k*(mid-1) > z
        lo, hi = np.where(right,mid,lo), np.where(right,hi,mid)
    inferred = (lo+hi)/2
    bounds = np.asarray(model['range_bounds_m'])[gid]
    range_ok = (inferred >= bounds[:,0]) & (inferred <= bounds[:,1])
    return dict(z=z, sigma=np.sqrt(.25**2+relative**2), eligible=good & domain & range_ok,
                quality=good, shape_domain=domain, range_domain=range_ok, inferred_range_m=inferred)

def range_predict(x, window, indices, ray_function, k):
    distance = np.linalg.norm(ray_function(x,window)[indices],axis=1)
    distance = np.maximum(distance, 1e-4)
    return -2*np.log(distance)-k*(distance-1)

def update(x, P, window, ray_function, k):
    m = window['_rss']
    ids = np.flatnonzero(m['eligible'])
    if len(set(window['lamps'])) != 1 or not len(ids):
        return x,P,dict(used=0,downweighted=0,maximum_residual_log=0.)
    z = np.atleast_1d(np.mean(m['z'][ids]))
    sigma = np.atleast_1d(np.sqrt(np.mean(m['sigma'][ids]**2)))
    original = x.copy()
    for _ in range(3):
        pred = np.atleast_1d(np.mean(range_predict(x,window,ids,ray_function,k)))
        residual = z-pred
        H = np.zeros((1,5))
        for j in (0,1,4):
            step = 1e-5 if j < 2 else 1e-6
            plus, minus = x.copy(), x.copy()
            plus[j] += step
            minus[j] -= step
            H[:,j] = np.mean(range_predict(plus,window,ids,ray_function,k)-range_predict(minus,window,ids,ray_function,k))/(2*step)
        weight = 1/np.sqrt(1+(residual/(2*sigma))**2)
        R = np.diag((sigma/np.maximum(weight,.02))**2)
        K = np.linalg.solve(H@P@H.T+R,H@P).T
        x = original+K@(residual+H@(x-original))
    J = np.eye(5)-K@H
    cov = J@P@J.T+K@R@K.T
    cov = (cov+cov.T)/2
    assert np.isfinite(x).all() and np.isfinite(cov).all()
    assert np.linalg.eigvalsh(cov).min() > -1e-10
    return x,cov,dict(used=len(ids),downweighted=int((weight<.25).sum()),
                       maximum_residual_log=float(abs(residual).max()))
