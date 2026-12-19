import {archive} from './fin-mapping.js';

export const sequence=[0,1,-1,1,-1,0,-1,0,1];
const levels={EQ:[5,4],DW:[3,.02]};
const check=(ok,label)=>{if(!ok)throw Error(label);};
const span=a=>Math.max(...a)-Math.min(...a);
const wrap=d=>d-360*Math.floor((d+180)/360);
const finite=Number.isFinite;
const vector=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(finite);

export function trialShape(axis,sign){
  check(Object.hasOwn(levels,axis)&&[-1,0,1].includes(sign),'无效动作');
  const q=[1,0,0,0,0,0,0,0,45,-30,40,0], [i,x]=levels[axis];
  q[i]=x*sign;
  return q;
}

export function trialDraft(base,axis,sign){
  return {...base,controller_id:3,gait_mode:1,stabilize:true,autonomous:true,depth_hold:false,
    forward_force_n:0,yaw_rate_dps:0,unified_adaptation:false,unified_bench_frame:true,
    unified_heading_gate:false,unified_yaw_disable_eq:axis!=='EQ',unified_yaw_disable_dw:axis!=='DW',
    unified_yaw_autotrim:false,unified_yaw_response_dps:0,unified_identification_mode:1,
    unified_yaw_recovery:false,unified_yaw_recheck:false,unified_cruise_refine:false,
    unified_identification_gait:trialShape(axis,sign)};
}

export function probeDraft(base,axis){
  check(base.unified_depth_kp>0 && base.unified_frequency_max_hz>=1 && base.unified_frequency_max_hz<=1.5,
    '需要正定深增益及 1 至 1.5 Hz 的频率上限');
  return {...trialDraft(base,axis,0),depth_hold:true,inertial_assist:false,unified_identification_mode:2};
}

export const probeWindows={
  7:{cycles:6,limit:12,label:'零差动检查',confirm:'neutral_6'},
  6:{cycles:8,limit:12,label:'短窗辨识',confirm:'short_8'},
  5:{cycles:19,limit:30,label:'长窗辨识'}
};

export function probeBoard(b,trial=5){
  check(b?.yaw_probe_protocol==='r66_probe_v1' && b.yaw_controller_id==='heading-recheck-20261218' &&
    typeof b.device_id==='string' && b.device_id && Number.isInteger(b.boot_id) && b.boot_id>0 &&
    Number.isInteger(b.parameter_revision) && b.parameter_revision>0,'需要读取支持自动辨识的 1.2.11 或更新兼容主板');
  check(Number.isInteger(trial) && Object.hasOwn(probeWindows,trial),'辨识窗口无效');
  check(trial===5 || b.yaw_window_protocol==='r66_window_v1','短窗和零差动检查需要匹配 1.2.12 主板');
}

export function probeResult(b,axis,trial=5){
  probeBoard(b,trial);
  const p=b.yaw_probe,{cycles,label}=probeWindows[trial],neutral=trial===7,short=trial===6;
  check(b.pool_trial_id===trial && p && Object.hasOwn(levels,axis) && p.axis===axis &&
    (p.cycles===cycles || (trial===5 && p.cycles===undefined)) &&
    Number.isInteger(p.step) && p.step>=0 && p.step<=cycles,'试验、拍数或通道不匹配');
  const reasons=['','传感器或采样异常','姿态、深度或动作超限','拍周期异常','陀螺与航角不符',
    '拍频变化过大','响应过小或超范围','偏流或拟合误差过大','正负段不一致','手停或故障','辨识超时',
    short?'起始漂转或姿态、深度不稳，未施加差动':'零差动漂转过大','定深、姿态或拍频不稳','反序预测误差或拍频差异过大'];
  if(['waiting_placement','running','centering'].includes(b.pool_trial_state)){
    const phase={waiting_placement:'等待放置',running:label,centering:'回中'}[b.pool_trial_state];
    return {message:phase+' · '+p.step+' / '+cycles+' 拍'};
  }
  const metrics=[p.mean_hz,p.peak_depth_m,p.peak_tilt_deg,p.peak_speed_mps,p.baseline_dps];
  const stats=metrics.every(finite)?' · 首两拍 '+p.baseline_dps.toFixed(2)+' °/s · 深度峰差 '+
    (100*p.peak_depth_m).toFixed(1)+' cm · 最大倾角 '+p.peak_tilt_deg.toFixed(1)+'° · 均频 '+p.mean_hz.toFixed(2)+' Hz':'';
  check(b.pool_trial_state==='complete' && b.active===false && b.pwm_enabled===false &&
    p.state===(neutral?6:3) && p.reason===0 && p.step===cycles,
    (reasons[p.reason]||b.pool_trial_reason||'未正常完成')+(trial!==5 && p.step>=2?stats:''));
  check(p.current===true && Number.isInteger(p.session) && p.session>0 && p.session===b.session_id &&
    p.reverse===(!neutral && p.session%2===1) && p.stop_revision===b.parameter_revision &&
    Number.isInteger(p.revision) && p.revision>0 && p.revision+1===p.stop_revision,'结果过期、会话或参数修订已改变');
  const x=p.previous_response_dps,y=p.response_dps,response=p.paired_response_dps,mag=Math.abs(y);
  const minimum=short?6:3;
  check([x,y,response,p.bias_dps,p.lag_s,p.train_rms,p.test_rms,p.min_hz,p.max_hz,p.rest_ms].every(finite) &&
    p.rest_ms>=0 && p.rest_ms<=10000 && p.min_hz>=.8 && p.max_hz<=1.20001 &&
    p.max_hz>=p.min_hz && p.max_hz-p.min_hz<=(neutral ? .15001 : .25001),'拍频或回读数据异常');
  const rest=p.rest_ms?' · 剩余静置 '+Math.ceil(p.rest_ms/1000)+' s':'';
  if(trial!==5){
    const pitch=p.peak_pitch_deg===undefined?p.peak_tilt_deg:p.peak_pitch_deg;
    check(metrics.every(finite) && Math.abs(p.baseline_dps)<=3 && p.mean_hz>=p.min_hz-.0001 &&
      p.mean_hz<=p.max_hz+.0001 && p.peak_depth_m>=0 && p.peak_depth_m<=(neutral ? .040001 : .080001) &&
      p.peak_tilt_deg>=0 && p.peak_tilt_deg<=180 && finite(pitch) && pitch>=0 && (neutral?pitch<=15:pitch<20) &&
      p.peak_speed_mps>=0 && p.peak_speed_mps<=(neutral ? .050001 : .100001),'漂转、姿态或定深数据异常');
    if(neutral){
      check(!x && !y && !response && p.previous_session===0,'零差动检查不能携带辨识结果');
      return {message:'零差动检查通过'+stats+' · 无锁航参数'+rest};
    }
    check(finite(p.prediction_rms) && p.prediction_rms>=0 && finite(p.previous_hz),'缺少反序预测记录');
  }
  check(mag>=minimum && mag<=60 && Math.abs(p.bias_dps)<=.45001*mag &&
    p.train_rms>=0 && p.train_rms<=.18001*mag && p.test_rms>=0 && p.test_rms<=.22001*mag &&
    p.lag_s>=.119 && p.lag_s<=1.151,'响应或拟合质量不合格');
  const detail=axis+' · 会话 '+p.session+' · 本次 '+y.toFixed(2)+' °/s · 偏流 '+p.bias_dps.toFixed(2)+
    ' °/s · 留出误差 '+p.test_rms.toFixed(2)+' °/s';
  if(p.previous_session===0 && x===0 && !response)return {message:detail+' · 待反序复核'+rest};
  const both=detail+' · 上次 '+x.toFixed(2)+' °/s';
  const lo=Math.min(Math.abs(x),mag),hi=Math.max(Math.abs(x),mag);
  check(Number.isInteger(p.previous_session) && p.previous_session>0 && p.previous_session+1===p.session &&
    x*y>0 && lo>=minimum && hi<=60 && hi<=1.20001*lo && Math.abs(response-(x+y)/2)<.0001 &&
    Math.abs(response)>=minimum && Math.abs(response)<=60,both+' · 两次方向、幅值或会话不一致');
  if(short)check(p.previous_hz>=.7999 && p.previous_hz<=1.2001 && Math.abs(p.mean_hz-p.previous_hz)<=.05001 &&
    p.prediction_rms<=.20001*Math.abs(x),'两轮拍频或反序预测不一致');
  return {axis,trial,response,session:p.session,device_id:b.device_id,boot_id:b.boot_id,revision:p.stop_revision,
    previous:x,last:y,message:both+' · 相差 '+((hi/lo-1)*100).toFixed(1)+'% · 均值 '+response.toFixed(2)+' °/s'+
      (short?' · 反序预测误差 '+p.prediction_rms.toFixed(2)+' °/s':'')};
}

export function readExport(text,{allowEmpty=false}={}){
  const [header,...rows]=text.trim().split(/\r?\n/).map(line=>JSON.parse(line));
  check(header?.kind==='dumbo_board_movement_log' && header.schema===1 && !header.synthetic &&
    header.type==='header' && header.device_id && Number.isInteger(header.boot_id) &&
    header.sample_hz===50 && ['heading-cycle-20261218','heading-recovery-20261218','heading-recheck-20261218'].includes(header.yaw_controller_id) &&
    header.pwm_semantics==='commanded_pulse_us_not_measured_angle' &&
    Object.entries(archive).every(([k,v])=>header[k]===v),'日志版本、参考或设备不匹配');
  const sessions=new Map(),poolTrials=[];
  let next=header.sample_first;
  check(Number.isSafeInteger(next)&&next>0&&Number.isSafeInteger(header.sample_end)&&
    (header.sample_end>=next||(allowEmpty&&next===1&&header.sample_end===0)),
    '缺少导出序号范围');
  for(const row of rows){
    check(row.type==='event'||row.type==='sample','不支持拼接日志');
    if(row.type==='sample')check(row.seq===next++&&Number.isInteger(row.uptime_ms)&&
      Number.isInteger(row.session)&&row.session>0,'板载日志缺帧或错序');
    const fields=row.type==='event'?Object.fromEntries(row.detail.split(' ').map(x=>x.split('='))):{};
    if(row.type==='event'&&row.action==='pool_trial')poolTrials.push({...row,fields});
    const id=row.type==='event'?Number(fields.session):row.session;
    if(!Number.isInteger(id)||id<1)continue;
    if(!sessions.has(id))sessions.set(id,{id,events:[],samples:[]});
    const group=sessions.get(id);
    if(row.type==='event')group.events.push({...row,fields});
    else group.samples.push(row);
  }
  check(next===header.sample_end+1,'未完整导出板载日志');
  return {header,sessions,poolTrials};
}

export function runTimes(events,initial='motion_running'){
  // A later placement wait can still carry the last completed session ID.
  const states=events.filter(e=>e.action==='state').slice(0,3);
  check(states.length===3&&states.every(({result,fields:f,uptime_ms},i)=>result===0&&
    Number.isInteger(uptime_ms)&&f.reason===[initial,'motion_centering','motion_complete'][i]&&
    f.pwm===(i<2?'1':'0')&&f.motion===(i===0?'1':'0')),'未正常运行、回中和停机');
  return states.map(e=>e.uptime_ms);
}

export function recordSheet(data,axis){
  const trials=[...data.sessions.values()].filter(s=>s.samples.some(r=>r.identification_mode===1 &&
    r.yaw_eq_prior_enabled===(axis==='EQ') && r.yaw_dw_prior_enabled===(axis==='DW')));
  check(trials.length===9,'同一份日志需正好包含该通道的 9 次独立辨识');
  return {source:'pool',axis,device_id:data.header.device_id,boot_id:data.header.boot_id,
    fin:'R66',wrist:null,net_weight_n:null,calibration_id:null,assembly_unchanged:null,
    runs:trials.map(({id,events,samples},i)=>({
      session:id,revision:samples[0].revision,sign:sequence[i],
      state_events_ms:runTimes(events),
      start_ack_ms:null,stop_ack_ms:null,release_ms:null,clear_until_ms:null,video_id:null,
      video_release_s:null,alignment_error_ms:null,angles_checked:null,contact_free:null,
      depth_start_m:null,depth_end_m:null,depth_source:null
    }))};
}

function measure({events,samples},r,axis){
  const require=(ok,msg)=>check(ok,'会话 '+r.session+'：'+msg);
  const records=action=>events.filter(e=>e.action===action);
  const one=action=>{
    const hits=records(action);
    require(hits.length===1&&hits[0].result===0,action+' 事件不完整');
    return hits[0].fields;
  };
  const map=one('motion_mapping'),envelope=one('motion_envelope');
  require(map.ch==='1/0/4/3'&&map.dir==='-1/-1/-1/-1'&&map.span==='1000/1000/1000/1000'&&
    map.center==='1500/1500/0/1500/1500'&&Number(map.flap)===120,'非拆腕基准接线');
  require(Number(one('motion_config').rev)===r.revision && one('motion_load').adapt==='0' &&
    envelope.identification==='1' && envelope.shape==='locked' && envelope.feedback==='none' &&
    envelope.yaw==='off' && envelope.attitude==='off','反馈未隔离');
  const [start,center,stop]=runTimes(events);
  require([r.start_ack_ms,r.stop_ack_ms,r.release_ms,r.clear_until_ms,r.depth_start_m,r.depth_end_m,
    r.video_release_s,r.alignment_error_ms].every(finite)&&r.video_id&&r.depth_source&&
    r.video_release_s>=0&&r.angles_checked===true&&r.contact_free===true,'缺少独立放手、深度或带载证据');
  const release=r.release_ms-start,err=r.alignment_error_ms;
  require(err>=0&&err<=30&&release>=1000&&release<=2400&&r.clear_until_ms<=center&&
    Math.abs(r.start_ack_ms-start)<=100&&Math.abs(r.stop_ack_ms-stop)<=100&&
    Math.abs(center-start-6000)<=50&&Math.abs(stop-center-2000)<=50,'时序不符');
  require(samples.length>=2&&Math.abs(samples[0].uptime_ms-start)<=50&&
    Math.abs(samples.at(-1).uptime_ms-center)<=50,'日志截断');
  const shape=trialShape(axis,r.sign), rad=Math.PI/180;
  let turns=0,previous=null,first=null,end=null,freed=null,delta=0,integral=0;
  for(const [i,x] of samples.entries()){
    const last=samples[i-1],dt=last?(x.uptime_ms-last.uptime_ms)/1000:0;
    require(x.controller_id===3&&x.identification_mode===1&&x.revision===r.revision&&
      x.bench_force_frame===true&&x.heading_gate===false&&x.yaw_eq_prior_enabled===(axis==='EQ')&&
      x.yaw_dw_prior_enabled===(axis==='DW')&&x.missed_deadlines===0&&(x.flags&63)===39,'状态、配置或控制周期异常');
    require(finite(x.phase_rad)&&x.phase_rad>=0&&x.phase_rad<2*Math.PI&&
      (last?x.seq===last.seq+1&&dt>0&&dt<=.03:x.phase_rad<.4),'日志缺帧或相位无效');
    if(last){
      const d=wrap((x.phase_rad-last.phase_rad)/rad)/360;
      require(d>0&&Math.abs(d-dt)<.009,'拍频不一致');
      if(x.phase_rad<last.phase_rad)turns++;
    }
    if(x.uptime_ms<r.release_ms-err-30 || end)continue;
    require(vector(x.gait_parameters,12)&&shape.every((v,j)=>Math.abs(v-x.gait_parameters[j])<1e-4)&&
      x.allocation_flags===49152&&x.ramp?.[0]===1&&x.yaw_feedback?.[0]===0&&
      vector(x.target_wrench,5)&&x.target_wrench.every(v=>v===0)&&x.forward_request_n===0&&
      Math.abs(x.frequency_hz-1)<1e-4,'步态、渐入或分配不符');
    const angles=globalThis.UnifiedMotion.angles(shape,x.phase_rad);
    require([1,0,4,3].every((ch,j)=>finite(x.pwm_us?.[ch])&&
      Math.abs(x.pwm_us[ch]-1500+angles[j]*1000/(j%2?60:90))<=1.1),'PWM 轨迹不符');
    require(vector(x.rpy_deg,3)&&vector(x.rate_dps,3)&&vector(x.raw_gyro_dps,3)&&
      x.raw_gyro_dps.every(v=>Math.abs(v)<249)&&Math.abs(x.rpy_deg[1])<=30&&
      vector(x.imu_age_ms,1)&&x.imu_age_ms[0]>=0&&x.imu_age_ms[0]<=10,'IMU、俯仰或饱和异常');
    const [roll,pitch,yaw]=x.rpy_deg;
    const rate=(Math.sin(roll*rad)*x.rate_dps[1]+Math.cos(roll*rad)*x.rate_dps[2])/Math.cos(pitch*rad);
    if(previous){
      delta+=wrap(yaw-previous.yaw);
      integral+=.5*dt*(rate+previous.rate);
      require(Math.abs(integral-delta)<4,'航向与角速度不同步');
    }
    previous={rate,yaw,t:x.uptime_ms,delta,phase:x.phase_rad/rad};
    if(!freed&&x.uptime_ms>=r.release_ms)freed=previous;
    if(turns>=3){
      first??=previous;
      if(turns===5)end=previous;
    }
  }
  require(first&&end&&freed&&first.t>r.release_ms+err+300&&end.t+err<r.clear_until_ms&&
    Math.abs(end.t-first.t-2000)<=30&&Math.abs(r.depth_end_m-r.depth_start_m)<=.10,
    '第 4、5 拍无干扰窗或深度代价不合格');
  return {session:r.session,sign:r.sign,release,releaseRate:freed.rate,phase:freed.phase,
    depth:r.depth_start_m,start:Math.min(start,r.start_ack_ms),stop:Math.max(stop,r.stop_ack_ms),
    rate:(end.delta-first.delta)*1000/(end.t-first.t)};
}

export function register(data,sheet){
  const {header,sessions}=data,{axis,runs}=sheet;
  check(sheet.source==='pool'&&header.device_id===sheet.device_id&&header.boot_id===sheet.boot_id&&
    sheet.fin==='R66'&&sheet.wrist==='拆腕'&&sheet.calibration_id&&finite(sheet.net_weight_n)&&
    sheet.assembly_unchanged===true&&Object.hasOwn(levels,axis),'设备、开机、腕态或标定未确认');
  check(runs?.length===9&&new Set(runs.map(r=>r.session)).size===9,'需要九次独立启动');
  const rows=runs.map((r,i)=>{
    check(sessions.has(r.session)&&r.sign===sequence[i],'缺少会话或交错次序不符');
    return measure(sessions.get(r.session),r,axis);
  });
  check(rows.every((r,i)=>!i||r.start-rows[i-1].stop>=10000),'全停后间隔不足 10 秒');
  check(span(rows.map(r=>r.depth))<=.05&&span(rows.map(r=>r.releaseRate))<=10&&
    span(rows.map(r=>r.release))<=50&&span(rows.map(r=>wrap(r.phase-rows[0].phase)))<=20,'释放状态差异过大');
  const groups=[0,3,6].map(i=>rows.slice(i,i+3).sort((a,b)=>a.sign-b.sign).map(r=>r.rate));
  const threshold=Math.max(3,span(groups.map(g=>g[1])));
  const response=groups.map(([m,z,p])=>(p-m)/2).sort((a,b)=>a-b)[1], sign=Math.sign(response);
  check(Math.abs(response)<=60&&groups.every(([m,z,p])=>sign*p>0&&sign*m<0&&
    sign*(p-z)>threshold&&sign*(m-z)<-threshold),'未重复双向转动或不足以区分零漂');
  return {axis,response,threshold,groups,rows,device_id:header.device_id,boot_id:header.boot_id};
}
