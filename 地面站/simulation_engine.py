"""Synthetic, metric trajectory + finite-FOV bearings + existing 15-state ESKF.

Truth is used only to generate sensor samples and score results. Neither filter
receives true positions after the common, deliberately perturbed initialization.
"""
import json
import math
from pathlib import Path
import sys
import hashlib
import bisect
import copy
from collections import Counter
import numpy as np

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'firmware/controller/tools/optical_eye_viewer'))
from inertial_fusion import FusionConfig, InertialFusion, rotation_matrix
from fusion_geometry import eye_world_pose, bearing_ray
from fusion_runtime import FusionRuntime
from fusion_observations import example_config, load_config, BearingAdapter
from simulation_context import capture_context, ENGINE_REVISION
from core import validate_mission, finite

DEFAULTS={'geometry_source':'project','fov_deg':60,'max_range_m':4,'baseline_m':.05,'left_yaw_deg':-22.5,'right_yaw_deg':22.5,
    'bearing_noise_deg':.5,'accel_noise':.015,'gyro_noise':.001,'accel_bias':.025,'gyro_bias':.001,
    'surface_z_m':0,'bridge_threshold_m':.2,'blackout_start_s':0,'blackout_end_s':0,'seed':22}
BOUNDS={'fov_deg':(5,170),'max_range_m':(.1,50),'baseline_m':(.001,.3),'left_yaw_deg':(-180,180),
    'right_yaw_deg':(-180,180),'bearing_noise_deg':(.01,10),'accel_noise':(.0001,1),
    'gyro_noise':(.00001,.1),'accel_bias':(0,1),'gyro_bias':(0,.1),'surface_z_m':(-100,100),
    'bridge_threshold_m':(.001,10),'blackout_start_s':(0,math.inf),'blackout_end_s':(0,math.inf),'seed':(0,99999)}

def settings(data):
    if not isinstance(data,dict) or set(data)-set(DEFAULTS):raise ValueError('仿真参数无效')
    result={**DEFAULTS,**data}
    if result['geometry_source'] not in ('project','manual'):raise ValueError('眼位来源无效')
    for key,bounds in BOUNDS.items():finite(result[key],key,*bounds)
    if type(result['seed']) is not int:raise ValueError('随机种子必须为整数')
    if result['blackout_end_s']<result['blackout_start_s']:raise ValueError('全失视结束应不早于开始')
    return result

def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])

def quat_matrix(R):
    # Positive trace for the fixed eye frame with +/-180 degree yaw is not
    # guaranteed; select the standard stable diagonal branch.
    q=np.empty(4);trace=np.trace(R)
    if trace>0:
        scale=math.sqrt(trace+1)*2;q[:]=[.25*scale,(R[2,1]-R[1,2])/scale,(R[0,2]-R[2,0])/scale,(R[1,0]-R[0,1])/scale]
    else:
        i=int(np.argmax(np.diag(R)));j=(i+1)%3;k=(i+2)%3;scale=math.sqrt(1+R[i,i]-R[j,j]-R[k,k])*2
        q[0]=(R[k,j]-R[j,k])/scale;q[i+1]=.25*scale;q[j+1]=(R[j,i]+R[i,j])/scale;q[k+1]=(R[k,i]+R[i,k])/scale
    return q/np.linalg.norm(q)

class Trajectory:
    def __init__(self,mission,surface_z):
        points=validate_mission(mission)['points']
        if len(points)<2:raise ValueError('先保存至少两个任务航点')
        self.points=[np.array([p['x'],p['y'],surface_z-p['depth_m']],float) for p in points]
        self.headings=[]
        for i,p in enumerate(points):
            nxt=self.points[min(i+1,len(points)-1)];prev=self.points[max(0,i-1)]
            delta=nxt-self.points[i] if i<len(points)-1 else self.points[i]-prev
            yaw=math.atan2(delta[1],delta[0]) if math.hypot(*delta[:2])>1e-9 else (self.headings[-1] if self.headings else 0)
            if p.get('heading_deg') is not None:yaw=math.radians(p['heading_deg'])
            self.headings.append(yaw)
        self.segments=[];t=0
        for i,p in enumerate(points):
            hold=p['hold_s']+(2 if i==0 else 1 if i==len(points)-1 else 0)
            if hold:self.segments.append((t,t+hold,self.points[i],self.points[i],self.headings[i],0.));t+=hold
            if i+1<len(points):
                distance=float(np.linalg.norm(self.points[i+1]-self.points[i]))
                dyaw=(self.headings[i+1]-self.headings[i]+math.pi)%(2*math.pi)-math.pi
                # Quintic endpoints have zero velocity and acceleration. Peak
                # translation speed is 1.875 * distance / segment duration.
                duration=max(.5,1.875*distance/points[i+1]['speed_mps'],abs(dyaw)/math.radians(25))
                self.segments.append((t,t+duration,self.points[i],self.points[i+1],self.headings[i],dyaw));t+=duration
        self.duration=t
        self.ends=[s[1] for s in self.segments]

    def at(self,t):
        segment=self.segments[min(bisect.bisect_right(self.ends,t),len(self.segments)-1)];start,end,p0,p1,y0,dy=segment
        duration=end-start;u=max(0,min(1,(t-start)/duration));q=10*u**3-15*u**4+6*u**5
        dq=(30*u**2-60*u**3+30*u**4)/duration;ddq=(60*u-180*u**2+120*u**3)/duration**2
        return p0+(p1-p0)*q,(p1-p0)*dq,(p1-p0)*ddq,y0+dy*q,dy*dq

def visibility(p,R,eyes,beacons,cfg,t,*,signal=False):
    """Use the same world/eye transforms as the live ESKF; dropout is separate."""
    visible={key:[] for key in eyes};rays=[]
    blackout=signal and cfg['blackout_start_s']<=t<cfg['blackout_end_s']
    for eye_id,eye in eyes.items():
        for b in beacons:
            ray=bearing_ray('moving_eyes',p,R,eye,np.asarray(b['position_m']))
            distance=float(np.linalg.norm(ray))
            if (distance<.02 or distance>cfg['max_range_m'] or blackout
                    or ray[2]/distance<math.cos(math.radians(cfg['fov_deg']/2))):continue
            visible[eye_id].append(b['channel']);rays.append((eye_id,b.get('id',str(b['channel'])),ray/distance))
    return visible,rays


def prepare_configuration(data,cfg,trajectory):
    context=copy.deepcopy(data.get('runtime_context') or capture_context())
    if context['sources']!=capture_context()['sources']:raise ValueError('融合源码或 CAD 眼位已改变，请重新生成预演')
    actual=context.get('configuration')
    full=copy.deepcopy(actual) if actual else example_config('moving_eyes',synthetic=True)
    full['provenance']='synthetic'
    full['description']='SYNTHETIC preview through production FusionRuntime; not hardware observations.'
    full['fusion']['calibration_id']='SYNTHETIC_PREVIEW / '+(actual['fusion']['calibration_id'] if actual else 'CAD_GEOMETRY')
    source=context['configuration_source'] if actual else '当前 CAD 眼位 + 合成方向模型'
    if not actual:
        full['fusion']['eyes']={}
        for eye_id,eye in context['cad']['eyes'].items():
            R=np.asarray(eye['R_body_eye'])
            full['fusion']['eyes'][eye_id]={'calibrated':True,'p_body_m':eye['p_body_m'],
                'q_body_eye_wxyz':quat_matrix(R).tolist()}
        if context.get('station_eye_geometry'):
            full['fusion']['eyes']={k:{'calibrated':True,**copy.deepcopy(v)} for k,v in context['station_eye_geometry'].items()}
            full['optical']['eyes']={k:v for k,v in full['optical']['eyes'].items() if k in full['fusion']['eyes']}
            source=context['configuration_source']
    if cfg['geometry_source']=='manual':
        source='手动眼位假设'
        basis=np.array([[0,0,1],[1,0,0],[0,1,0.]])
        for eye_id,side,angle in [('eye0',-1,cfg['left_yaw_deg']),('eye1',1,cfg['right_yaw_deg'])]:
            if eye_id not in full['fusion']['eyes']:continue
            R=rotation(math.radians(angle))@basis
            full['fusion']['eyes'][eye_id].update(p_body_m=[0,side*cfg['baseline_m']/2,0],q_body_eye_wxyz=quat_matrix(R).tolist())
    beacons=[copy.deepcopy(b) for b in data['beacons'] if b['enabled']]
    for b in beacons:
        if not isinstance(b.get('id'),str):b['id']=str(b['channel'])
        if not isinstance(b.get('position_m'),list) or len(b['position_m'])!=3 or any(type(v) not in (float,int) or not math.isfinite(v) for v in b['position_m']):raise ValueError('启用信标缺少完整 XYZ')
    if not beacons:raise ValueError('先布置至少一盏启用信标')
    full['fusion']['beacons']={b['id']:{'position_world_m':b['position_m']} for b in beacons}
    decoder=copy.deepcopy(context['decoder'])
    frequencies=list(dict.fromkeys(b['frequency_hz'] for b in beacons))
    decoder.update(source='configured_beacons',frequencies_hz=frequencies)
    full['optical']['decoder']=decoder
    full['optical']['maximum_window_s']=max(full['optical']['maximum_window_s'],decoder['window_s'])
    mapping={str(frequencies.index(b['frequency_hz'])+1):b['id'] for b in beacons}
    duplicate_frequencies=len(frequencies)!=len(beacons)
    if duplicate_frequencies:mapping={}  # Ambiguous identities do not become invented bearings.
    # Keep a valid configuration while explicitly emitting not-detected entries
    # for ambiguous carriers. The original physical controller still permits them.
    if not mapping:mapping={'1':beacons[0]['id']}
    for eye_id,opt in full['optical']['eyes'].items():
        opt['id_mapping']=copy.deepcopy(mapping)
        if not actual:
            opt['direction_model']['valid_domain']['max_incidence_deg']=min(80,cfg['fov_deg']/2)
    p0,v0,_,yaw0,_=trajectory.at(0);yaw_initial=yaw0+math.radians(1)
    initial=copy.deepcopy(full['initial_state'])
    initial.update(time_s=0,p_m=(p0+[.025,-.02,.025]).tolist(),v_mps=(v0+[.008,-.005,.006]).tolist(),
        q_wxyz=[math.cos(yaw_initial/2),0,0,math.sin(yaw_initial/2)],epoch='synthetic-layout',
        source='合成航线起点附近的共同扰动初值；不是实物初态')
    full['initial_state']=initial
    full=load_config(full)
    return full,context,beacons,source,duplicate_frequencies


def make_decoded(full,eye_id,beacons,trajectory,eyes,cfg,end,rng,ambiguous):
    window=full['optical']['decoder']['window_s'];start=end-window;center=(start+end)/2
    opt=full['optical']['eyes'][eye_id];model=opt['direction_model']
    coeff=np.asarray(model['coefficients']);entries=[]
    by_id={b['id']:b for b in beacons}
    for code,beacon_id in opt['id_mapping'].items():
        b=by_id[beacon_id];uvs=[]
        # These are synthetic demodulated quantities, not a fabricated raw ADC
        # capture. Whole-window support is checked at nine deterministic poses.
        for t in np.linspace(start,end,9):
            p,_,_,yaw,_=trajectory.at(t)
            _,rays=visibility(p,rotation(yaw),{eye_id:eyes[eye_id]},[b],cfg,t,signal=True)
            if not rays or ambiguous:break
            ray=rays[0][2]
            uvs.append(np.linalg.solve(coeff[:,:2],ray[:2]/ray[2]-coeff[:,2]))
        entry={'id':int(code),'frequency_hz':b['frequency_hz'],'present':len(uvs)==9 and not ambiguous}
        if entry['present']:
            mean_uv=np.mean(uvs,axis=0);tangent=coeff[:,:2]@mean_uv+coeff[:,2]
            direction=np.array([*tangent,1.]);direction/=np.linalg.norm(direction)
            sigma=math.radians(cfg['bearing_noise_deg']);noisy=direction+rng.normal(0,sigma,3);noisy/=np.linalg.norm(noisy)
            u,v=np.linalg.solve(coeff[:,:2],noisy[:2]/noisy[2]-coeff[:,2])
            z=direction[2];J=np.array([[1/z,0,-direction[0]/z**2],[0,1/z,-direction[1]/z**2]])
            uv_std=np.linalg.norm(np.linalg.solve(coeff[:,:2],J),axis=1)*sigma
            fractions=np.array([(1+u)*(1-v),(1+u)*(1+v),(1-u)*(1+v),(1-u)*(1-v)])/4
            if np.min(fractions)<0:entry['present']=False
            else:entry.update(u=float(u),v=float(v),u_std=float(uv_std[0]),
                v_std=float(uv_std[1]),amplitude_abcd_v=(.02*fractions).tolist(),
                sum_amplitude_v=.02,amplitude_to_uncertainty=30.)
        entries.append(entry)
    return {'valid':True,'reason':'ok','window_start_us':max(0,start)*1e6,
        'measurement_time_us':center*1e6,'window_end_us':end*1e6,
        'near_rail_fraction_abcd':[0]*4,'residual_rms_abcd_v':[.0001]*4,
        'gain_generation':opt['gain']['generation'],'gain_signature':opt['gain']['signature'],'ids':entries}


def run(data,progress=None,event_sink=None):
    cfg=settings(data['settings']);trajectory=Trajectory(data['mission'],cfg['surface_z_m'])
    full,context,beacons,geometry_source,ambiguous=prepare_configuration(data,cfg,trajectory)
    config=FusionConfig.from_dict(full['fusion']);eyes=config.eyes
    runtime=FusionRuntime(None,offline=True);runtime.initialize_synthetic(full)
    fused=runtime.engine;pure=InertialFusion(config);init=full['initial_state']
    pure.initialize(**{k:init[k] for k in ('time_s','p_m','v_mps','q_wxyz','bg_rps','ba_mps2','covariance_std','epoch')})
    epoch=init['epoch'];rate=context['imu_rate_hz'];dt=1/rate;frames=[];events=[];rejections=Counter();rejected=0
    metadata={'supported':True,'epoch':epoch,'boot_id':'synthetic-layout','diagnostics':{'fusion_ready':True,'timing_uncertainty_s':dt/2}}
    if event_sink:event_sink({'kind':'header','schema':1,'configuration':full,'context':context,'metadata':metadata})
    def ingest(samples):
        runtime.ingest({**metadata,'samples':samples})
        if not runtime.armed:raise RuntimeError('正式融合处理拒绝合成输入：'+runtime.runtime_error)
        if event_sink and samples:event_sink({'kind':'imu','arrival_time_s':samples[-1]['time_s'],'samples':samples})
    anchor={'time_s':0,'accel_mps2':[0,0,9.80665],'gyro_rps':[0,0,0],'sequence':0,'epoch':epoch}
    ingest([anchor]);pure.push_imu(anchor)
    rng=np.random.default_rng(cfg['seed']);accel_bias=np.array([1,-.7,.5])*cfg['accel_bias'];gyro_bias=np.array([1,-.5,.7])*cfg['gyro_bias']
    window=full['optical']['decoder']['window_s'];interval=full['optical']['decoder']['update_interval_ms']/1000
    next_optical=window;pending=[];frame_accepted=False;max_error=max_imu=error_sum=0.;score_samples=0
    previous_t=0.;last_candidates={'left':[],'right':[]}
    if progress:progress(0,trajectory.duration)
    def frame(t):
        nonlocal frame_accepted
        p,_,_,yaw,_=trajectory.at(t);R=rotation(yaw);visible,_=visibility(p,R,eyes,beacons,cfg,t);signal,_=visibility(p,R,eyes,beacons,cfg,t,signal=True)
        aliases={eye_id:('left' if full['optical']['eyes'][eye_id]['hardware_eye_index']==0 else 'right') for eye_id in eyes}
        snap=fused.snapshot();eye_frames={}
        for eye_id,eye in eyes.items():
            origin,orientation=eye_world_pose(config.mode,p,R,eye)
            eye_frames[eye_id]={'origin_world_m':origin.tolist(),'R_world_eye':orientation.tolist(),
                'hardware_eye_index':full['optical']['eyes'][eye_id]['hardware_eye_index'],'visible_channels':visible[eye_id]}
        frames.append({'t':round(t,8),'truth':p.tolist(),'estimate':fused.state.p.tolist(),'imu':pure.state.p.tolist(),
            'yaw_rad':yaw,'body_rotation':R.tolist(),'eyes':eye_frames,
            'visible':{name:visible.get(next((k for k,v in aliases.items() if v==name),''),[]) for name in ('left','right')},
            'signal_visible':{name:signal.get(next((k for k,v in aliases.items() if v==name),''),[]) for name in ('left','right')},
            'optical_accepted':frame_accepted,'prediction_only':snap['prediction_only'],'mode':snap['mode'],
            'sigma3_m':3*float(np.linalg.norm(snap['position_std_m'])),'position_std_m':snap['position_std_m'],
            'error_m':float(np.linalg.norm(fused.state.p-p)),'imu_error_m':float(np.linalg.norm(pure.state.p-p)),
            'accepted_batches':fused.accepted_batch_count,'rejected_batches':rejected,'optical_candidates':copy.deepcopy(last_candidates)})
        frame_accepted=False
    frame(0)
    for i in range(1,math.ceil(trajectory.duration*rate)+1):
        t=min(i/rate,trajectory.duration);step=t-previous_t;p,v,a,yaw,yaw_rate=trajectory.at((t+previous_t)/2);R=rotation(yaw)
        imu={'time_s':t,'accel_mps2':(R.T@(a-config.gravity_world_mps2)+accel_bias+rng.normal(0,cfg['accel_noise']/math.sqrt(step),3)).tolist(),
            'gyro_rps':(np.array([0,0,yaw_rate])+gyro_bias+rng.normal(0,cfg['gyro_noise']/math.sqrt(step),3)).tolist(),'sequence':i,'epoch':epoch}
        pending.append(imu)
        if not pure.push_imu(imu)['accepted']:raise RuntimeError('共同 IMU 输入被纯惯导拒绝')
        optical_due=t+1e-9>=next_optical;frame_due=i%int(rate/20)==0 or t>=trajectory.duration
        if optical_due or frame_due:ingest(pending);pending=[]
        while t+1e-9>=next_optical:
            for eye_id,opt in full['optical']['eyes'].items():
                decoded=make_decoded(full,eye_id,beacons,trajectory,eyes,cfg,next_optical,rng,ambiguous)
                batch=runtime.adapter.from_decoded(decoded,eye_id,epoch)
                side='left' if opt['hardware_eye_index']==0 else 'right'
                last_candidates[side]=[next(b['channel'] for b in beacons if b['id']==o['beacon_id']) for o in batch['observations'] if o['valid']]
                runtime.decoded(decoded,opt['hardware_eye_index'],metadata['boot_id'])
                if event_sink:event_sink({'kind':'decoded','arrival_time_s':t,'eye_index':opt['hardware_eye_index'],'decoded':decoded})
                ingest([]);result=copy.deepcopy(runtime.observation_result or {})
                frame_accepted|=bool(result.get('accepted'));rejected+=int(not result.get('accepted'))
                if not result.get('accepted'):rejections[result.get('reason','unknown')]+=1
                events.append({'arrival_time_s':t,'eye_id':eye_id,'measurement_time_s':batch['time_s'],
                    'window_start_s':batch['window_start_s'],'window_end_s':batch['window_end_s'],
                    'candidate_count':len(last_candidates[side]),'result':result})
            next_optical+=interval
        if optical_due or frame_due:
            truth=trajectory.at(t)[0];error=float(np.linalg.norm(fused.state.p-truth));max_error=max(max_error,error)
            max_imu=max(max_imu,float(np.linalg.norm(pure.state.p-truth)));error_sum+=error*error;score_samples+=1
        if frame_due:frame(t)
        if progress and i%rate==0:progress(t,trajectory.duration)
        previous_t=t
    outages=[];gap=None
    for f in frames:
        blind=not any(f['signal_visible'].values())
        if blind:
            if gap is None:gap={'start_s':f['t'],'end_s':f['t'],'max_error_m':f['error_m']}
            gap['end_s']=min(frames[-1]['t'],round(f['t']+.05,8));gap['max_error_m']=max(gap['max_error_m'],f['error_m'])
        elif gap is not None:outages.append(gap);gap=None
    if gap:outages.append(gap)
    accepted_times=[e['arrival_time_s'] for e in events if e['result'].get('accepted')]
    for gap in outages:gap['reacquired_s']=next((t for t in accepted_times if t>=gap['end_s']-1e-8),None)
    worst=max((g['max_error_m'] for g in outages),default=0)
    conclusion=('当前场景没有信号视野完全丢失区段。' if not outages else f'合成信号失视期间最大误差 {worst:.3f} m，'+('在所设门限内。' if worst<=cfg['bridge_threshold_m'] else '超过所设门限。'))
    if ambiguous:conclusion='存在同频灯，身份有歧义；预演未编造可用方向更新。'+conclusion
    xs=[p['x'] for p in data['mission']['points']]+[b['position_m'][0] for b in beacons];ys=[p['y'] for p in data['mission']['points']]+[b['position_m'][1] for b in beacons];margin=max(.5,(max(xs)-min(xs))*.15,(max(ys)-min(ys))*.15)
    metrics={'duration_s':frames[-1]['t'],'imu_rate_hz':rate,'optical_window_s':window,'optical_update_interval_s':interval,
        'visible_fraction':sum(any(f['signal_visible'].values()) for f in frames)/len(frames),
        'geometric_visible_fraction':sum(any(f['visible'].values()) for f in frames)/len(frames),
        'longest_outage_s':max((g['end_s']-g['start_s'] for g in outages),default=0),'max_error_m':max_error,
        'max_imu_error_m':max_imu,'rmse_m':math.sqrt(error_sum/max(score_samples,1)),
        'accepted_batches':fused.accepted_batch_count,'rejected_batches':rejected,'rejection_reasons':dict(rejections),
        'delayed_replays':fused.replay_count,'conclusion':conclusion,'score_sampling':'按输出帧与观测事件评分'}
    return {'schema':2,'engine_revision':ENGINE_REVISION,'evidence':'synthetic_not_hardware','settings':cfg,'input':data,
        'input_sha256':hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest(),
        'engine':'production FusionRuntime.ingest + decoded / BearingAdapter / InertialFusion',
        'initialization':init,'fusion_config':full['fusion'],'runtime_configuration':full,
        'geometry_source':geometry_source,'source_context':context,'optical_events':events,
        'bounds':{'x_min':min(xs)-margin,'x_max':max(xs)+margin,'y_min':min(ys)-margin,'y_max':max(ys)+margin},
        'beacons':beacons,'metrics':metrics,'outages':outages,'frames':frames,
        'limitations':['数据是合成输入；未作为实物方向标定或 IMU 安装测量。',
            '与实机共用融合核心、光学质量门限、重叠窗口拒绝及延迟重放；合成解调量没有模拟完整 ADC 与频率解码。',
            '方向量按窗口九个姿态合成；暂未模拟折射、机体遮挡、水体衰减和多径。',
            '图中的圆形视场是几何投影；真实方向有效域与信号质量仍由正式观测适配器判定。',
            '共同扰动初值；无独立深度、绝对航向或零速辅助。','3σ 是位置标准差向量范数的三倍，不是实测精度保证。']}

if __name__=='__main__':
    def report(current,total):
        if len(sys.argv)<4:return
        target=Path(sys.argv[3]);temp=target.with_suffix('.tmp')
        temp.write_text(json.dumps({'simulated_s':round(current,2),'duration_s':total,'progress':min(1,current/total)}),encoding='utf-8')
        temp.replace(target)
    data=json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
    with Path(sys.argv[2]).with_name('sensor_inputs.jsonl').open('w',encoding='utf-8') as stream:
        result=run(data,report,event_sink=lambda event:stream.write(json.dumps(event,ensure_ascii=False,allow_nan=False)+'\n'))
    Path(sys.argv[2]).write_text(json.dumps(result,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print('complete',len(result['frames']),result['metrics']['accepted_batches'],flush=True)
