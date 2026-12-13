"""A55 prescribed joint trajectories, in geometric degrees. No inferred joint feedback."""
import hashlib
import importlib.util
import math
from fractions import Fraction
from pathlib import Path
import numpy as np
from campaign import HERE, digest, filehash, require

MASTER = HERE.parents[1]
REF = MASTER / '重构_几何中位_20261115/reference/kinematic_reference.json'
FEATHER = MASTER / '回冲续研_20261203/feather_spline_motion.py'
JOINTS = ['A1','B1','A2','B2']
DEFAULT = dict(frequency_Hz=1., A_deg=[30.,30.], B_deg=[25.,25.],
    A_bias_deg=[0.,0.], B_bias_deg=[0.,0.], A_phase_deg=[-30.,-30.],
    side_phase_deg=[0.,0.], side_phase_warp=[0.,0.], A_retime=0., B_retime=0.,
    warp_phase_deg=0., two_stroke_phase_deg=0., kappa=0., startup_ramp_s=1.)


def law(source=None, **kw):
    source={**(source or {}), **kw}
    out={k:source.get(k,v) for k,v in DEFAULT.items()}
    out['side_phase_warp']=source.get('side_phase_warp',[source.get('phase_warp',0)]*2)
    for k,v in out.items():
        out[k]=[float(x) for x in v] if isinstance(v,(list,tuple,np.ndarray)) else float(v)
    return out


def smooth(u):
    u=np.clip(u,0.,1.)
    return u**3*(10+u*(-15+6*u))


def base(g,t, cycles=None, ramp=True):
    t=np.asarray(t,dtype=float)
    c=g['frequency_Hz']*t if cycles is None else np.asarray(cycles)
    q=np.empty((len(t),4))
    for s,sgn in enumerate((1.,-1.)):
        x=2*np.pi*(c[:,s] if c.ndim==2 else c)+np.deg2rad(g['side_phase_deg'][s])
        wp=np.deg2rad(g['warp_phase_deg'])
        p=x+g['side_phase_warp'][s]*(np.sin(x+wp)-math.sin(wp))
        a=p+np.deg2rad(g['A_phase_deg'][s])+np.deg2rad(g['two_stroke_phase_deg'])*np.sin(x/2)+g['A_retime']*np.sin(2*x)
        b=p+g['B_retime']*np.sin(2*x)
        ca=np.cos(a)
        if g['kappa']:ca=np.tanh(g['kappa']*ca)/math.tanh(g['kappa'])
        q[:,2*s]=g['A_bias_deg'][s]+sgn*g['A_deg'][s]*ca
        q[:,2*s+1]=g['B_bias_deg'][s]+sgn*g['B_deg'][s]*np.sin(b)
    if ramp and g['startup_ramp_s']>0:q*=smooth(t/g['startup_ramp_s'])[:,None]
    return q


_feather_module=None
def feather(data,t,expected):
    global _feather_module
    require(filehash(FEATHER)==expected,'冻结顺桨 evaluator 已变化，须新建批次')
    if _feather_module is None:
        spec=importlib.util.spec_from_file_location('frozen_feather',FEATHER)
        _feather_module=importlib.util.module_from_spec(spec);spec.loader.exec_module(_feather_module)
    m=_feather_module.Motion(data)
    return np.rad2deg(m.state(t,1)[0]-m.ref)


def evaluate(recipe,t,stop_at=None):
    """Full startup, variant and terminal envelope; offsets are NEVER added to PWM."""
    t=np.asarray(t,dtype=float);g=recipe['law'];kind=recipe['kind'];o=recipe.get('options',{})
    if kind=='feather':q=feather(recipe['spline'],t,recipe['evaluator_sha256'])
    elif kind=='recovery_clock':
        local=np.remainder(t-o['start'],2/3);u=local/o['span']
        scale=o['sign']*.20*math.sqrt(7)/(1024*(3/14)**3)
        dt=np.where((t>=1)&(local<o['span']),o['span']*scale*256*(u*(1-u))**4,0)
        q=base(g,t+dt)
    elif kind=='transition':
        blend=smooth((t-o['at_s'])/o['blend_s'])[:,None]
        q=(1-blend)*base(g,t,ramp=False)+blend*base(recipe['to_law'],t,ramp=False)
        q*=smooth(t/g['startup_ramp_s'])[:,None]
    elif kind=='chirp':
        span=o['span_s'];tt=np.minimum(t,span)
        cycles=o['f0']*tt+(o['f1']-o['f0'])*tt**2/(2*span)+o['f1']*np.maximum(0,t-span)
        q=base(g,t,cycles)
    elif kind in ('multisine','random_smooth'):
        rng=np.random.default_rng(o['seed']);q=np.zeros((len(t),4))
        if kind=='multisine':
            for j in range(4):
                for f,phase in zip(o['frequencies_hz'],rng.uniform(0,2*np.pi,len(o['frequencies_hz']))):
                    q[:,j]+=o['amplitude_deg']/len(o['frequencies_hz'])*np.sin(2*np.pi*f*t+phase)
        else:
            # Whole episode is determined by seed, independent of sampling calls.
            knots=rng.uniform(-o['amplitude_deg'],o['amplitude_deg'],(512,4));knots[0]=0
            u=t/o['knot_s'];idx=np.floor(u).astype(int)
            require(np.all(idx<511),'随机动作超出冻结序列')
            q=knots[idx]+smooth(u-idx)[:,None]*(knots[idx+1]-knots[idx])
        q*=smooth(t/g['startup_ramp_s'])[:,None]
    else:
        cycles=None
        if kind=='independent_frequency':cycles=t[:,None]*np.asarray(o['frequency_hz'])[None,:]
        if kind=='endpoint_dwell':
            # A continuous clock with zero speed/acceleration at each half-stroke.
            c=t*g['frequency_Hz'];i=np.floor(c);u=c-i;d=o['power_fraction']
            cycles=i+np.where(u<d,.5*smooth(u/d),.5+.5*smooth((u-d)/(1-d)))
        if kind=='reverse':cycles=-t*g['frequency_Hz']
        q=base(g,t,cycles)
        if kind=='harmonic':
            x=2*np.pi*g['frequency_Hz']*t
            for j in range(4):
                amp=g['A_deg' if j%2==0 else 'B_deg'][j//2]
                q[:,j]+=(-1 if j>=2 else 1)*amp*o['weight']*np.sin(o['order']*x+np.deg2rad(o['phase_deg']))*smooth(t/g['startup_ramp_s'])
        elif kind=='burst_coast':
            local=np.remainder(t,o['period_s']);fade=o['fade_s']
            envelope=smooth(local/fade)*smooth((o['on_s']-local)/fade)
            q*=envelope[:,None]
    if stop_at is not None:q*=smooth((stop_at-t)/2.)[:,None]
    require(np.all(np.isfinite(q)),'轨迹非有限')
    return q


def timing(r):
    g=r['law'];kind=r['kind'];o=r.get('options',{})
    transient=kind in ('transition','chirp','multisine','random_smooth','burst_coast')
    static=all(x==0 for k in ('A_deg','B_deg') for x in g[k]) and kind=='periodic'
    if transient:
        return dict(dwell_s=60,stop_at_s=58.,window_s=[2.,56.],superperiod_s=None,cycles=None,
                    analysis='transient',max_hz=max(g['frequency_Hz'],o.get('f0',0),o.get('f1',0),max(o.get('frequencies_hz',[0]))))
    if static:return dict(dwell_s=40,stop_at_s=38.,window_s=[5.,29.],superperiod_s=None,cycles=None,analysis='static',max_hz=1.)
    period=(2 if g['two_stroke_phase_deg'] else 1)/g['frequency_Hz']
    if kind=='independent_frequency':
        periods=[Fraction(1/f).limit_denominator(10000) for f in o['frequency_hz']]
        period=float(Fraction(math.lcm(*(x.numerator for x in periods)),math.gcd(*(x.denominator for x in periods))))
    # Eight complete settled superperiods and 24 measured superperiods.
    a=(math.ceil(max(g['startup_ramp_s'],3)/period)+8)*period;b=a+24*period
    return dict(dwell_s=max(40,math.ceil(b+3)),stop_at_s=b+2,window_s=[a,b],superperiod_s=period,
                cycles=24,analysis='periodic',max_hz=max([g['frequency_Hz'],*o.get('frequency_hz',[])]))


def screen(r,step=.01):
    w=timing(r);d=w['dwell_s'];reasons=[]
    if d>180:reasons.append('超过离线单组180秒；不得截掉完整超周期')
    t=np.linspace(0,d,round(d/step)+1);q=evaluate(r,t,w['stop_at_s'])
    v=np.gradient(q,t,axis=0);acc=np.gradient(v,t,axis=0)
    peaks=[np.max(np.abs(x),axis=0).tolist() for x in (q,v,acc)]
    if any(x>lim+1e-6 for x,lim in zip(peaks[0],[90,60,90,60])):reasons.append('指令角度越研究域')
    if max(peaks[1])>600:reasons.append('采样速度超过600度每秒研究门')
    if max(peaks[2])>8000:reasons.append('采样加速度超过8000度每秒平方研究门')
    return dict(sampled_only=True,step_s=step,peak_abs_q_deg=peaks[0],peak_abs_v_deg_s=peaks[1],
                peak_abs_a_deg_s2=peaks[2],passed=not reasons,reasons=reasons,wet_qualified=False)


def compile_wave(r,cal,config,dt_ms,limits):
    require(dt_ms in (5,10,20),'PWM周期必须为5/10/20ms')
    w=timing(r);require(w['dwell_s']<=180,'单组过长')
    t=np.arange(w['dwell_s']*1000//dt_ms+1)*dt_ms/1000
    q=evaluate(r,t,w['stop_at_s'])
    # Independent, denser diagnostic; this is not a continuous collision certificate.
    diag=screen(r,min(.0025,dt_ms/4000))
    require(diag['passed'],'研究筛查未通过: '+'; '.join(diag['reasons']))
    require(set(cal)==set(JOINTS),'需要A1/B1/A2/B2逐轴实测标定')
    centers=np.asarray(config['center_us'])+np.asarray(config['trim_us'])
    require(len(centers)==5 and len(set(config['channel']))==4,'板上通道/中位无效')
    rows=np.tile(centers,(len(t),1)).astype(float)
    for j,name in enumerate(JOINTS):
        c=cal[name];ch=c['channel'];deg=np.asarray(c['q_geometry_deg']);us=np.asarray(c['pwm_us'])
        require(ch==config['channel'][j] and len(deg)==len(us)>=3 and np.all(np.diff(deg)>0) and
                (np.all(np.diff(us)>0) or np.all(np.diff(us)<0)),'标定必须逐轴单调且绑定物理通道')
        require(np.all(np.isfinite(deg)) and np.all(np.isfinite(us)) and deg[0]<0<deg[-1],'标定坐标不完整')
        require(abs(np.interp(0,deg,us)-centers[ch])<.01,'几何零位不等于已确认的PWM中位')
        require(q[:,j].min()>=deg[0] and q[:,j].max()<=deg[-1],'超出实测角度标定，禁止外推或裁剪')
        require(np.all(np.abs(q[:,j])<=limits['angle_deg'][j]) and diag['peak_abs_v_deg_s'][j]<=limits['speed_deg_s'][j]
                and diag['peak_abs_a_deg_s2'][j]<=limits['accel_deg_s2'][j],'超出本机湿态执行器许可')
        rows[:,ch]=np.interp(q[:,j],deg,us)
    rows=np.rint(rows)
    for j,ch in enumerate(config['channel']):
        require(np.max(np.abs(rows[:,ch]-centers[ch]))<=config['pwm_half_span_us'][j],'超出板上逐轴行程界限')
    # These are physical channel limits; no clip and no second invert/trim pass.
    require(np.all(rows>=np.asarray(limits['pwm_min_us'])) and np.all(rows<=np.asarray(limits['pwm_max_us']))
            and np.all(rows>=np.asarray(config['min_us'])) and np.all(rows<=np.asarray(config['max_us']))
            and np.all(rows>=0) and np.all(rows<=4096) and np.all(rows<dt_ms*1000),'物理PWM越界')
    require(np.array_equal(rows[0],centers) and np.array_equal(rows[-1],centers),'首末帧须精确中位')
    data=rows.astype('<u2').tobytes()
    info=dict(schema='a55_wave_v1',wave_sha256=hashlib.sha256(data).hexdigest(),dt_ms=dt_ms,count=len(rows),
              timing=w,recipe_sha256=digest(r),calibration_sha256=digest(cal),diagnostic=diag,
              reference_sha256=filehash(REF),compiler_sha256=filehash(Path(__file__)),
              interpolation='physical PWM zero-order hold; rounded to integer microseconds',
              joint_feedback_available=False)
    return data,info,q
