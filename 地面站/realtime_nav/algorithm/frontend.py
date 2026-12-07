"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import io, time
from dataclasses import dataclass
import numpy as np
import pandas as pd
from . import angles, demodulation as dm
from .assets import CAL
EYE=np.dtype([('t', '<i8', (4,)), ('raw', '<i4', (4,)), ('seq', '<u4'), ('eye', '|u1'), ('counter', '|u1', (4,)), ('pad', '|u1', (7,))])
IMU=np.dtype([('seq', '<u8'), ('t', '<u8'), ('sensor', '<u8'), ('dt', '<u4'), ('flags', '<u4'), ('v', '<f4', (16,))])
CH=np.array([1, 0, 3, 2])
THRESH=np.array(CAL['threshold_mv'])
KEY=['t_s','eye','lamp']
B_QUALITY=('shape_residual','shape_condition','shape_weight','pred_shape','angle_monotone_deg','elevation_diagnostic_deg')
def warmup():
    angles.warmup()


@dataclass
class Inputs:
    trial: int
    meta: dict
    eyes: np.ndarray
    imu: np.ndarray
    hashes: dict
    full_counts: dict

def _csv12(frame):
    # Reproduce historical cache serialization IN MEMORY, not by reading a cache.
    return pd.read_csv(io.StringIO(frame.to_csv(index=False, float_format='%.12g')))

def angles_and_quality(carriers, bank):
    if len(carriers) == 0:
        return pd.DataFrame()
    # angles.predict_carriers runs frozen A and B; A fields preserve qf's historical_A option.
    # This first roundtrip matches features.extract's original R3 cache boundary.
    f = _csv12(angles.predict_carriers(carriers, bank))
    out = []
    for eye, g in f.groupby('eye'):
        b = angles.apply(g, bank[eye,'mono45'], bank[eye,'cubic60'], bank[eye,'shape'])
        assert np.array_equal(g.B_ok, b.accepted)
        np.testing.assert_allclose(g.B_deg, b.angle_raw_deg, atol=1e-3, rtol=0, equal_nan=True)
        np.testing.assert_allclose(g.B_el, b.elevation_candidate_deg, atol=1e-3, rtol=0, equal_nan=True)
        g = g.assign(B_recomputed_azimuth_delta_deg=b.angle_raw_deg-g.B_deg,
                     B_recomputed_elevation_delta_deg=b.elevation_candidate_deg-g.B_el)
        for k in B_QUALITY:
            g['B_'+k] = b[k]
        out.append(g)
    # R7 quality cache has the same %.12g contract.
    return _csv12(pd.concat(out).sort_values(KEY).reset_index(drop=True))

def extract_inputs(src, centers, tracker, bank, window_s=.5, cutoff=np.inf):
    if window_s not in (.25, .5):
        raise ValueError('Only declared .25 s candidate and .5 s baseline are implemented')
    if np.isnan(cutoff) or cutoff < 0:
        raise ValueError('invalid cutoff')
    fits={}
    eye_lookup={tuple((v['t'][CH]-src.meta['begin_us']).tolist()):int(v['eye']) for v in src.eyes}
    def _fit(tt,y,c,width,*unused):
        fit=dm.fit(tt,y,c,.5,True,True,'rect','ridge')
        if fit is None:return None
        eye=eye_lookup[tuple(np.rint(tt[:,0]*1e6).astype('i8').tolist())]
        fits[c,eye]=dm.covariance(fit,c)
        return fit['iq'],fit['se'],fit['valid'],fit['info']
    def projected_diagnostics(spec):
        coherent,amp,unc,coh,original=dm.diagnostics(spec)
        q,_=dm.project(spec['iq'],spec['se'])
        for k,end in enumerate(spec['end']):
            for eye in (0,1):
                cov=fits.get((float(end-.25),eye))
                if cov is not None:
                    for j in range(4):
                        q[k,eye,j],_=dm.project_one(spec['iq'][k,eye,j],spec['se'][k,eye,j],cov[j])
        return coherent,amp,unc,coh,q
    start = time.perf_counter()
    begin = src.meta['begin_us']
    if np.isfinite(cutoff):
        lim = begin + int(np.floor(cutoff*1e6))
        assert not len(src.eyes) or src.eyes['t'].max() <= lim, 'raw eyes not truncated'
        assert not len(src.imu) or src.imu['t'].max() <= lim, 'raw attitude not truncated'
    centers = centers[centers + window_s/2 <= cutoff]
    iq = np.zeros((len(centers),2,4,4), complex)
    se = np.full(iq.shape, 1e3)
    valid = np.zeros((len(centers),2), bool)
    support = []
    _, am, high, taper, noise = ('regularized',True,True,'rect','ridge')
    for eye in (0, 1):
        a = src.eyes[src.eyes['eye'] == eye]
        ts = (a['t'] - begin)*1e-6
        tt = ts[:,CH].T
        vv = (a['raw']*(2.8/2**23))[:,CH].T
        for k, c in enumerate(centers):
            left, right = c-window_s/2, c+window_s/2
            lo = ts[:,0].searchsorted(left, 'left')
            hi = ts[:,-1].searchsorted(right, 'right')
            count = max(int(hi-lo), 0)
            rec = dict(t_s=float(c), eye=eye, window_s=window_s,
                       support_start_s=float(left), support_end_s=float(right),
                       raw_record_count=count, raw_min_t_s=np.nan, raw_max_t_s=np.nan,
                       raw_span_s=np.nan, record_span_max_s=np.nan, raw_gap_max_s=np.nan,
                       first_raw_seq=-1, last_raw_seq=-1,
                       fit_n=0, fit_p=0, fit_condition=np.nan, fit_effective_n=np.nan,
                       fit_effective_df=np.nan, demod_status='too_few_records',
                       imu_used=False, maximum_input_s=np.nan)
            if count:
                block = tt[:,lo:hi]
                rec.update(raw_min_t_s=float(block.min()), raw_max_t_s=float(block.max()),
                           raw_span_s=float(np.ptp(block)),
                           record_span_max_s=float(np.ptp(ts[lo:hi],axis=1).max()),
                           raw_gap_max_s=float(np.diff(ts[lo:hi,-1]).max()) if count>1 else 0.,
                           first_raw_seq=int(a['seq'][lo]), last_raw_seq=int(a['seq'][hi-1]),
                           maximum_input_s=float(block.max()))
                assert block.min() >= left and block.max() <= right
            y = vv[:,lo:hi]
            if count >= 32:
                if rec['raw_gap_max_s'] > .065:
                    rec['demod_status'] = 'raw_gap'
                elif y.min() < .05 or y.max() > 2.75:
                    rec['demod_status'] = 'voltage_out_of_range'
                else:
                    fit = _fit(tt[:,lo:hi], -1000*y, c, window_s, am, high, taper, noise)
                    if fit is None:
                        rec['demod_status'] = 'insufficient_fit_dof'
                    else:
                        iq[k,eye], se[k,eye], valid[k,eye], info = fit
                        rec.update({'fit_'+name:info[name] for name in ('n','p','condition','effective_n','effective_df')})
                        rec['demod_status'] = 'ok' if valid[k,eye] else 'carrier_unidentifiable'
            support.append(rec)
    spec = dict(end=centers+window_s/2, iq=iq, se=se, valid=valid)
    # Preserve original causal two-lane tracking gate. r.W=.5 controls confirmation
    # and internal age, NOT the samples supplied to _fit. Only raw_hit/measured
    # are used; no smoothed amplitude, direction or effective time is exported.
    tr = tracker.step(spec, {'floor_mV':THRESH})
    _, amp, unc, coh, q = projected_diagnostics(spec)
    rows = []
    for k, c in enumerate(centers):
        for eye in (0, 1):
            frac = q[k,eye]/np.maximum(amp[k,eye,:,None],1e-10)
            u = (1-2*eye)*(frac @ [1,1,-1,-1])
            v = (1-2*eye)*(frac @ [-1,1,1,-1])
            diag = frac @ [1,-1,1,-1]
            for j in range(4):
                rows.append(dict(group='7mm罩',sid=100+src.trial,t_s=c,
                                 available_s=c+window_s/2,eye=eye,lamp=j+1 if j<3 else 0,
                                 u=u[j],v=v[j],diag=diag[j],total_mv=amp[k,eye,j],
                                 snr=amp[k,eye,j]/max(unc[k,eye,j],1e-12),coh=coh[k,eye,j],
                                 amplitude_uncertainty_mv=unc[k,eye,j],
                                 valid=bool(valid[k,eye]),hit=bool(tr['raw_hit'][k,eye,j]),
                                 fresh=bool(tr['measured'][k,eye,j])))
    demod_seconds = time.perf_counter()-start
    if not rows:
        # Keep a usable downstream schema even before the first released window.
        cols = KEY + ['group','sid','trial','available_s','u','v','diag','total_mv','snr','coh',
                      'valid','hit','fresh','B_ok','B_deg','B_el','shape_residual']
        cols += ['B_'+k for k in B_QUALITY] + ['window_s','support_start_s','support_end_s','raw_min_t_s','raw_max_t_s','maximum_input_s']
        f = pd.DataFrame({c:pd.Series(dtype=bool if c in ('B_ok','valid','hit','fresh') else float) for c in cols})
    else:
        f = angles_and_quality(pd.DataFrame(rows), bank).assign(trial=src.trial)
        f = f.merge(pd.DataFrame(support), on=['t_s','eye'], how='left', validate='many_to_one')
        assert len(f) == len(centers)*6 and not f.duplicated(KEY).any()
        assert (f.raw_max_t_s.dropna() <= f.loc[f.raw_max_t_s.notna(),'available_s']).all()
    f.attrs['audit'] = dict(trial=src.trial, window_s=window_s,
                           cutoff_s=float(cutoff) if np.isfinite(cutoff) else None,
                           raw_records=len(src.eyes), imu_records=len(src.imu),
                           full_counts=src.full_counts, imu_used=False,
                           raw_max_after_truncate_s=float((src.eyes['t'].max()-begin)*1e-6) if len(src.eyes) else None,
                           imu_max_after_truncate_s=float((int(src.imu['t'].max())-begin)*1e-6) if len(src.imu) else None,
                           input_sha256=src.hashes, demod_seconds=demod_seconds,
                           frozen_five_station_model_sha256=CAL['five_station_model_sha256'],
                           demod_bank_hz=dm.BASE.tolist(),additional_high_hz=[300.,400.],
                           demod_parameters=dict(am=am,high=high,taper=taper,noise=noise),
                           tracking_confirmation_W_s=float(dm.W),
                           total_seconds=time.perf_counter()-start,
                           available_semantics='last permitted raw read timestamp; excludes computation, scheduling and transport latency',
                           historical_csv_rounding='R3 and R7 %.12g roundtrips in memory')
    return f

def from_monitor_frames(frames):
    """Convert viewer.Monitor.frames dictionaries, preserving all ADC timestamps."""
    z = np.zeros(len(frames), dtype=EYE)
    for i, f in enumerate(frames):
        t, raw, counter = f['read_us_ch'], f['raw'], f['counter_ch']
        if len(t)!=4 or len(raw)!=4 or len(counter)!=4 or f['eye'] not in (0,1):
            raise ValueError('invalid monitor frame')
        if any(a>=b for a,b in zip(t,t[1:])) or any((b-a)%256!=1 for a,b in zip(counter,counter[1:])):
            raise ValueError('invalid ADC sweep')
        if any(not -8388608<=v<=8388607 for v in raw):
            raise ValueError('raw ADC out of range')
        z[i]['t'],z[i]['raw'],z[i]['counter']=t,raw,counter
        z[i]['seq'],z[i]['eye']=f['seq'],f['eye']
    return z

class ConfirmationTracker:
    """Persistent state for original two interleaved tracking lanes."""
    def __init__(self):
        self.index=0
        self.lanes=[[[dict(last=-np.inf,lastphi=0.,drift=0.,smooth=None,noise=None,eff=0.,candidate=None)
                      for lane in range(2)] for lamp in range(4)] for eye in range(2)]

    def step(self,spec,cal):
        r=dm
        C,a,unc,coh,q=r.diagnostics(spec)
        floor=np.asarray(cal['floor_mV'])[None,:,None]
        rawok=spec['valid'][:,:,None]&(a>=floor)&(a>=6*unc)&(coh>=.80)
        measured=np.zeros_like(rawok,dtype=bool)
        lane=self.index%2;now=spec['end'][0]
        for j in (0,1):
            for l in range(4):
                s=self.lanes[j][l][lane]
                dt=now-s['last'];alive=dt<=1.+1e-9
                if not alive:s['smooth']=None;s['drift']=0.
                observed=np.angle(C[0,j,l]);pred=s['lastphi']+2*np.pi*s['drift']*dt if alive else observed
                delta=r.circ(observed-pred);strength=a[0,j,l]/max(unc[0,j,l],1.e-10)
                high=rawok[0,j,l];agree=abs(delta)<np.deg2rad(50);candidate=s['candidate']
                confirm=(candidate is not None and now-candidate[0]<=r.W+1.e-9 and abs(r.circ(observed-candidate[1]))<np.deg2rad(35))
                strong=high and ((alive and agree) or ((not alive or confirm) and (strength>=9 or confirm)))
                weak=(alive and agree and abs(delta)<np.deg2rad(28) and spec['valid'][0,j] and coh[0,j,l]>=.74 and strength>=3.8 and a[0,j,l]>=floor[0,j,0])
                s['candidate']=(now,observed) if high else None
                if not (strong or weak):continue
                fresh=(s['smooth'] is None or not agree)
                phase=observed if fresh else pred+.65*delta
                drift=0. if fresh else np.clip(s['drift']+.07*delta/(2*np.pi*dt),-.12,.12)
                sample=(spec['iq'][0,j,l]*np.exp(-1j*phase)).real
                if fresh:
                    smooth=sample.copy();noise=spec['se'][0,j,l].copy();eff=now-r.W/2
                else:
                    change=abs(sample.sum()-s['smooth'].sum())
                    alpha=.90 if change>max(2.25*unc[0,j,l],.20*abs(s['smooth'].sum())) else 1-np.exp(-dt/.85)
                    smooth=(1-alpha)*s['smooth']+alpha*sample
                    noise=np.hypot((1-alpha)*s['noise'],alpha*spec['se'][0,j,l])
                    eff=(1-alpha)*s['eff']+alpha*(now-r.W/2)
                if smooth.sum()<=0:raise ArithmeticError('nonpositive coherent update')
                s.update(last=now,lastphi=phase,drift=drift,smooth=smooth,noise=noise,eff=eff)
                measured[0,j,l]=True
        self.index+=1
        return {'raw_hit':rawok,'measured':measured}

class IncrementalFrontend:
    def __init__(self,trial,begin_us):
        self.trial=trial; self.begin_us=int(begin_us); self.next_center=.5
        self.tracker=ConfirmationTracker(); self.models=angles.MODELS
    def step(self,center_s,records):
        c=float(center_s)
        if abs(c-self.next_center)>1e-8: raise ValueError('centers must start at .5 and advance .25 seconds')
        z=np.asarray(records)
        if len(z) and (z['t'].max()>self.begin_us+round((c+.25)*1e6) or z['t'].min()<self.begin_us+round((c-.25)*1e6)):
            raise ValueError('records outside arrived window')
        if len(z) and np.any(np.diff(z['seq'].astype('i8'))<=0): raise ValueError('records must be ordered by sequence')
        src=Inputs(self.trial,{'begin_us':self.begin_us},z,np.empty(0,dtype=IMU),{}, {})
        frame=extract_inputs(src,np.array([c]),self.tracker,self.models,cutoff=c+.25)
        self.next_center+=.25
        return frame

class RawStream:
    """Batched viewer frames with explicit complete-through board-us watermark.

    push(rows, boot_id, watermark_us) returns list of six-row DataFrames. A
    watermark asserts all records through that time have arrived in sequence.
    Construct a new instance on boot/session change or a detected sequence gap.
    The trial is a frozen frontend schema tag (3 or 5), not a calibration input.
    """
    def __init__(self, boot_id, begin_us, trial=3):
        if trial not in (3,5): raise ValueError('frozen frontend requires trial tag 3 or 5')
        self.boot_id=boot_id
        self.begin_us=int(begin_us)
        self.frontend=IncrementalFrontend(trial,begin_us)
        self.buffer=np.empty(0,dtype=EYE)
        self.last_seq=None
        self.watermark=None
        self.failed=False

    def push(self, rows, boot_id, watermark_us):
        if self.failed: raise RuntimeError('stream failed; create a new instance')
        try:
            if boot_id!=self.boot_id: raise ValueError('boot changed')
            watermark=int(watermark_us)
            if self.watermark is not None and watermark<self.watermark: raise ValueError('watermark moved backwards')
            z=from_monitor_frames(rows) if not isinstance(rows,np.ndarray) else rows.copy()
            if z.dtype!=EYE: raise ValueError('wrong raw record dtype')
            if len(z)>10000 or len(self.buffer)+len(z)>20000: raise ValueError('raw buffer limit exceeded')
            if watermark > self.begin_us+round((self.frontend.next_center+2.25)*1e6): raise ValueError('watermark too far ahead; submit smaller batches')
            if len(z):
                seq=z['seq'].astype('i8')
                if np.any(np.diff(seq)!=1) or (self.last_seq is not None and seq[0]!=self.last_seq+1): raise ValueError('raw sequence gap')
                if self.watermark is not None and np.any(z['t'].max(axis=1)<=self.watermark): raise ValueError('record arrived after watermark')
                if np.any(z['t'].max(axis=1)>watermark): raise ValueError('record beyond watermark')
                self.last_seq=int(seq[-1])
                self.buffer=np.concatenate([self.buffer,z])
            self.watermark=watermark
            frames=[]
            while self.begin_us+round((self.frontend.next_center+.25)*1e6)<=watermark:
                c=self.frontend.next_center
                lo=self.begin_us+round((c-.25)*1e6);hi=self.begin_us+round((c+.25)*1e6)
                w=self.buffer[(self.buffer['t'].min(axis=1)>=lo)&(self.buffer['t'].max(axis=1)<=hi)]
                frames.append(self.frontend.step(c,w))
                next_lo=self.begin_us+round((self.frontend.next_center-.25)*1e6)
                self.buffer=self.buffer[self.buffer['t'].min(axis=1)>=next_lo]
            return frames
        except Exception:
            self.failed=True
            raise
