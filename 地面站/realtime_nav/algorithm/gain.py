"""Past-only robust scalar lamp gain, with no file/reference access."""
import numpy as np

class GainBank:
    def __init__(self,config):
        self.config=dict(config)
        self.rows={lamp:[] for lamp in (1,2,3)}
        self.last_time=-np.inf

    def prune(self,t):
        assert t>=self.last_time-1e-10,'time reversal requires a new gain bank'
        self.last_time=t
        for lamp in self.rows:
            self.rows[lamp]=[(s,v) for s,v in self.rows[lamp] if t-self.config['history_s']-1e-10<=s<=t+1e-10]

    def add(self,lamp,t,value):
        self.prune(t)
        assert lamp in self.rows
        if not np.isfinite(value) or abs(value)>self.config['maximum_absolute_anchor_log_gain']:
            return 'gain_guard'
        rows=self.rows[lamp]
        if rows and t-rows[-1][0]<self.config['minimum_sample_interval_s']-1e-10:
            return 'overlapping_window'
        rows.append((float(t),float(value)))
        return 'accepted'

    def query(self,lamp,t):
        self.prune(t)
        rows=self.rows[lamp]
        values=np.array([v for s,v in rows],float)
        span=rows[-1][0]-rows[0][0] if rows else 0.
        median=float(np.median(values)) if len(values) else 0.
        scatter=float(1.4826*np.median(abs(values-median))) if len(values) else 0.
        ready=(len(rows)>=self.config['minimum_samples'] and span>=self.config['minimum_span_s']-1e-10
               and scatter<=self.config['maximum_robust_scatter_log'])
        return dict(ready=bool(ready),n=len(rows),span_s=float(span),gain_log=median,
            sigma_log=max(self.config['gain_sigma_log_floor'],scatter),scatter_log=scatter,
            latest_center_s=float(rows[-1][0]) if rows else None)

def inverse_range(z,k):
    z=np.asarray(z,float)
    lo,hi=np.full(z.shape,.01),np.full(z.shape,100.)
    for _ in range(64):
        mid=(lo+hi)/2
        right=-2*np.log(mid)-k*(mid-1)>z
        lo,hi=np.where(right,mid,lo),np.where(right,hi,mid)
    return (lo+hi)/2

def corrected_measurements(measurements,gain,group_ids,model):
    q={k:v.copy() if isinstance(v,np.ndarray) else v for k,v in measurements.items()}
    q['eligible']=np.zeros(len(q['z']),bool)
    if not gain['ready']:return q
    q['z']=q['z']-gain['gain_log']
    q['sigma']=np.sqrt(q['sigma']**2+gain['sigma_log']**2)
    q['inferred_range_m']=inverse_range(q['z'],model['k_per_m'])
    bounds=np.asarray(model['range_bounds_m'])[group_ids]
    q['range_domain']=(q['inferred_range_m']>=bounds[:,0])&(q['inferred_range_m']<=bounds[:,1])
    q['eligible']=q['quality']&q['shape_domain']&q['range_domain']
    return q
