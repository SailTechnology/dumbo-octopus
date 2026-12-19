import {readExport,runTimes} from './yaw-registration.js';

export const reasons=['','传感器或时序','运行边界','拍长','角速度积分不符','拍频范围','响应过弱或超限',
  '拟合或留出误差','双向响应不符','停机中断','超时','基线漂转','深度或倾角','反序预测不符'];
export const wrists={1:'收腕',2:'展腕'};
export const protocol='r66_wrist_k4b';
const recoveryGuard='r66_wrist_k4r';
const support='r66_wrist_k4s';
const yawGuard='r66_wrist_k4y';
const trim='r66_wrist_k4t';
const guarded='r66_wrist_k4g';
const legacy='r66_wrist_k3';
export const versions={[protocol]:'K4B',[recoveryGuard]:'K4R',[support]:'K4S',[yawGuard]:'K4Y',[trim]:'K4T',[guarded]:'K4G',r66_wrist_k4:'K4',[legacy]:'K3'};
const withRecovery=[protocol,recoveryGuard];
const withYawGuard=[...withRecovery,support,yawGuard];
const waterTrials=[10,11,12,13,14,15];
const headingTrial=trial=>trial===13||trial===15;
// water_direct_response(): nominal 1 Hz yaw rate from the K4B lift prior, not measured.
const fixedGain=7.4*.75*1.9222938;
// r66_water.h warning flags; compact live telemetry may omit allocation_flags.
export const waterWarning={depth:262144,heave:524288,course:1048576,weak:2097152,roll:4194304,pitch:8388608,rate:16777216};
export function probeReason(reason,mask,trial,pitchOnly=false){
  if(reason!==11&&reason!==12)return reasons[reason]||'状态异常';
  if(!Number.isInteger(mask)||mask<1||mask>(trial===14?63:31))return '基线或支撑不稳，缺少有效分项';
  const items=[trial===14?'单拍漂转 >3°/s':'两拍平均漂转 >3°/s','前两拍差 >3°/s','深差 >4 cm',
    pitchOnly?'俯仰 >15°':'倾角 >15°','升沉速度 >5 cm/s','拍频跨度 >0.15 Hz'];
  return items.filter((_,i)=>mask&(1<<i)).join('、');
}
export const clearance='c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550';
export const waterAmplitude=(wrist,id)=>wrists[wrist]?(wrist===1?45:35)-([12,13,14,15].includes(id)?1.25:0):null;
const prior='r66-cfd-1213-4b3dc31a986b';
const check=(ok,why)=>{if(!ok)throw Error(why);};
const inRange=(v,a,b)=>Number.isFinite(v)&&v>=a&&v<=b;
const near=(v,w,e=.0001)=>Number.isFinite(v)&&Math.abs(v-w)<=e;
const mean=xs=>xs.reduce((s,x)=>s+x,0)/xs.length;
const rms=xs=>Math.sqrt(mean(xs.map(x=>x*x)));
const peak=xs=>Math.max(...xs.map(Math.abs));
const scalar=a=>Array.isArray(a)&&a.length===1?a[0]:null;

function event(run,action){
  const matches=run.events.filter(e=>e.action===action);
  check(matches.length===1&&matches[0].result===0,'事件缺失或冲突：'+action);
  return matches[0].fields;
}

function taskSettings(run,envelope,trial,wrist,version){
  const events=run.events.filter(e=>e.action==='water_task');
  if(!events.length&&[undefined,'0'].includes(envelope.task))return null;
  check(version===protocol&&envelope.task==='1'&&[10,11,15].includes(trial)&&
    (wrist!==2||envelope.w4_extra_um==='680'),'任务标记、模式或腕态不符');
  const data=event(run,'water_task');
  const vector=(s,n)=>{
    const parts=s?.split('/');
    check(parts?.length===n&&parts.every(x=>/^\d+(\.\d+)?$/.test(x)),'任务数值缺失');
    return parts.map(Number);
  };
  const [min_hz,start_hz,max_hz]=vector(data.hz,3),[a_deg,b_deg]=vector(data.ab,2);
  const [depth_kp,depth_ki,depth_kd]=vector(data.z,3),[yaw_kp,yaw_kd,yaw_pct]=vector(data.yaw,3);
  const wait_ms=Number(data.wait),run_s=Number(data.run),forward_pct=Number(data.fwd);
  check(Number.isInteger(wait_ms)&&inRange(wait_ms,1000,60000)&&Number.isInteger(run_s)&&inRange(run_s,3,120)&&
    inRange(min_hz,.8,1.5)&&inRange(start_hz,min_hz,max_hz)&&max_hz<=1.5&&
    inRange(a_deg,trial===11?25:30,waterAmplitude(wrist,trial))&&inRange(b_deg,trial===11?20:40,40)&&
    depth_kp>0&&depth_kp<=3&&depth_ki<=1&&depth_kd<=4&&yaw_kp<=.2&&yaw_kd<=.15&&
    (trial!==15||yaw_kp>0)&&inRange(yaw_pct,1,100)&&inRange(forward_pct,1,100),'任务参数越界');
  return {min_hz,start_hz,max_hz,a_deg,b_deg,depth_kp,depth_ki,depth_kd,yaw_kp,yaw_kd,yaw_pct,forward_pct,wait_ms,run_s};
}

function checkEnvelope(rows,run,trial,wrist,version,task){
  const map=event(run,'motion_mapping'),center=map.center?.split('/').map(Number);
  check(map.ch==='1/0/4/3'&&map.dir==='-1/-1/-1/-1'&&map.span==='1000/1000/1000/1000'&&
    Number(map.flap)===120&&center?.length===5&&[0,1,3,4].every(i=>center[i]===1500),'通道标定不符');
  const limit=wrist===1?47.5:37.5,s2=rows[0].pwm_us?.[2];
  check(s2===null||Number.isInteger(s2)&&inRange(s2,500,2500),'S2 脉宽无效');
  for(const [i,r] of rows.entries()){
    const u=r.pwm_us,q=r.gait_parameters,prev=rows[i-1];
    check(r.water_id===trial&&r.water_wrist===wrist&&r.revision===rows[0].revision&&
      r.controller_id===3&&r.bench_force_frame===true&&r.identification_mode===0,'腕态、动作或修订中途变化');
    check(Number.isInteger(r.flags)&&(r.flags&119)===103,'传感器、运动或保护状态异常');
    check(!prev||(r.seq===prev.seq+1&&inRange(r.uptime_ms-prev.uptime_ms,1,35)&&r.control_ticks>prev.control_ticks),
      '采样间断或控制时钟停滞');
    check(u?.length===5&&u[2]===s2&&[1,0,4,3].every((j,k)=>Number.isInteger(u[j])&&
      Math.abs(1500-u[j])*(k%2?.06:.09)<=(k%2?40:limit)+.05),'PWM 超出腕态范围或 S2 变化');
    check(q?.length===12&&q.every(Number.isFinite)&&Number.isInteger(r.control_ticks),'步态记录不完整');
    if(!i&&r.control_ticks===0){
      check(scalar(r.ramp)===0&&[1,0,4,3].every(j=>u[j]===1500),'起始帧不在中位');
      continue;
    }
    const hz=r.frequency_hz,warp=trial!==11?0:-.2+(wrist===1?.14*Math.min(1,Math.max(0,(hz-1.3)/.2)):0);
    check(inRange(hz,(task?.min_hz??.8)-.00001,(task?.max_hz??1.5)+.00001)&&near(q[0],hz)&&
      near(q[1],warp*(task?.forward_pct??100)/100)&&near(q[8],task?.a_deg??waterAmplitude(wrist,trial))&&
      q[9]===-30&&near(q[10],task?.b_deg??40)&&[2,4,6,7,11].every(j=>q[j]===0),'拍频或步态超出本次指令域');
    const maxEq=[12,13,15].includes(trial)?3.75*(task?.yaw_pct??100)/100+.00001:0;
    check(near(q[3],-.02*q[5],.00001)&&Math.abs(q[5])<=maxEq,'EQ 与 DW 组合不符');
    const course=trial===11||trial===15||(trial===13&&withYawGuard.includes(version))?30:60;
    const normal=[10,11,15].includes(trial);
    const valid=(v,limit)=>normal?Number.isFinite(scalar(v)):inRange(scalar(v),-limit,limit);
    check(Number.isFinite(scalar(r.depth_integral_force_n))&&valid(r.depth_error_m,.08001)&&
      inRange(scalar(r.yaw_error_deg),normal?-180:-course,normal?180:course)&&valid(r.depth_rate_mps,.10001)&&
      Number.isInteger(r.allocation_flags)&&r.allocation_flags>=0,'深度、航向或限幅记录异常');
    if(trial===15)check(r.rpy_deg?.length===3&&r.rpy_deg.every(Number.isFinite)&&
      Math.abs(r.rpy_deg[0])<=180&&Math.abs(r.rpy_deg[1])<20,'倾角记录异常或俯仰达到 20° 保护阈值');
  }
  return rows[0].control_ticks===0?rows.slice(1):rows;
}

function probeStats(run,trial,revision,cycles){
  const p=event(run,'yaw_probe'),fit=event(run,'yaw_probe_fit'),win=event(run,'probe_window');
  const neutral=trial===14;
  check(p.axis==='K'&&p.reason==='0'&&p.state===(neutral?'6':'3')&&p.step===String(cycles)&&
    Number(win.trial)===trial&&Number(p.rev)===revision&&Number(p.stop)===revision+1,'K 试验记录不完整');
  const [previous,prevGain]=(p.prev||'').split('/').map(Number);
  const [min,max]=(fit.hz||'').split('..').map(Number);
  const probe={cycles,mean_hz:Number(win.mean_hz),baseline_dps:Number(win.zero),response_dps:Number(p.dps),
    previous_session:previous,previous_dps:prevGain,paired_dps:Number(p.pair),bias_dps:Number(fit.bias),
    lag_s:Number(fit.lag),train_rms:Number(fit.train),test_rms:Number(fit.test),prediction_rms:Number(win.prediction),
    peak_tilt_deg:Number(win.tilt),peak_pitch_deg:Number(win.pitch??win.tilt),
    peak_depth_m:Number(win.depth),peak_speed_mps:Number(win.speed)};
  check(Object.values(probe).every(Number.isFinite)&&Number.isInteger(previous)&&previous>=0&&
    inRange(min,.7999,1.5001)&&inRange(max,min,1.5001)&&inRange(probe.mean_hz,min,max)&&
    max-min<=(neutral?.151:.251)&&Math.abs(probe.baseline_dps)<=3&&
    inRange(probe.peak_tilt_deg,0,180)&&inRange(probe.peak_pitch_deg,0,neutral?15:20)&&
    inRange(probe.peak_depth_m,0,neutral?.04:.08)&&
    inRange(probe.peak_speed_mps,0,neutral?.05:.10),'辨识窗口的频带、基线或运动范围异常');
  if(neutral){
    check(fit.reverse==='0'&&!previous&&!prevGain&&!probe.paired_dps&&!probe.response_dps,'零差动携带非零辨识');
  }else{
    const mag=Math.abs(probe.response_dps);
    check(Number(fit.reverse)===(run.id%2)&&inRange(mag,6,60)&&inRange(probe.lag_s,.12,1.15)&&
      Math.abs(probe.bias_dps)<=.4501*mag&&inRange(probe.train_rms,0,.1801*mag)&&
      inRange(probe.test_rms,0,.2201*mag),'K 顺序、滞后、响应或拟合误差无效');
    check(!previous?!prevGain&&!probe.paired_dps:previous===run.id-1&&inRange(Math.abs(prevGain),6,60),
      '前轮会话或响应不符');
  }
  return probe;
}

function checkExcitation(rows,start,center,sign,cycles){
  const extended=cycles===10;
  const spans=[],why='K 组合未按顺序完成双向激励及归零';
  let step=0,boundary=0,beats=0;
  for(const [i,r] of rows.entries()){
    const eq=sign*r.gait_parameters[5],next=r.probe_step;
    check(Number.isInteger(next)&&next<cycles&&(next===step||next===step+1),why);
    // Baseline beat 1 can roll over. From beat 2, every step spans one full cycle.
    if(next!==step){
      if(step>=2)check(inRange(beats,.88,1.12),why);
      step=next;boundary=r.uptime_ms;beats=0;
    }
    if(step>=2)beats+=r.frequency_hz*((rows[i+1]?.uptime_ms??center)-r.uptime_ms)/1000;
    if(step<2||r.uptime_ms-start<7000||step===cycles-1)check(eq===0,why);
    if(step===3)check(eq>=3.749,why);
    if(step===5||(extended&&step===6))check(eq<=-3.749,why);
    // At 1.5 Hz a 0.60 s reversal plus a demand update can span a whole
    // beat. Detect the direction first; count full-scale samples separately.
    if(Math.abs(eq)>=3){
      const direction=Math.sign(eq);
      if(spans.at(-1)?.direction!==direction)spans.push({direction,step,full:0,frames:0});
      spans.at(-1).frames++;
      if(Math.abs(eq)>=3.749)spans.at(-1).full++;
    }
  }
  check(step===cycles-1&&center>boundary&&inRange(beats,.88,1.12)&&spans.length===(extended?3:2)&&
    spans[0].direction===1&&spans[0].step===2&&spans[0].full>=20&&
    spans[1].direction===-1&&spans[1].step===4&&spans[1].full>=20&&
    (!extended||(spans[2].direction===1&&spans[2].step===7&&spans[2].frames>=3)),why);
}

// The logger can sample the same pressure conversion many times. This is the
// observed refresh rate in the log, not a measurement of the sensor clock.
function pressureTrace(rows){
  let first=null,last=null,depth,count=0,gap=0;
  for(const r of rows){
    const age=scalar(r.depth_sample_age_ms),value=scalar(r.depth_m);
    if(!Number.isSafeInteger(age)||!inRange(age,0,250)||!Number.isSafeInteger(r.uptime_ms)||
       age>r.uptime_ms||!Number.isFinite(value))return null;
    const stamp=r.uptime_ms-age;
    if(last!==null&&stamp<last)return null;
    if(stamp===last){
      if(value!==depth)return null;
      continue;
    }
    if(r.flags&128)continue;
    if(last!==null)gap=Math.max(gap,stamp-last);
    first??=stamp;
    last=stamp;depth=value;count++;
  }
  if(count<2)return null;
  return {distinct:count,hz:1000*(count-1)/(last-first),max_gap_ms:gap};
}

// These are observations of recorded commands, not a second acceptance path.
// Keep the sign of depth error: a positive value means deeper than target.
function depthTrace(rows,task){
  if(!rows.length)return null;
  const end=rows.at(-1).uptime_ms,tail=rows.filter(r=>end-r.uptime_ms<1000);
  const recent=pressureTrace(tail);
  const pressure=recent?.distinct>=4&&recent.max_gap_ms<=250&&
    tail.length>=45&&end-tail[0].uptime_ms>=950&&tail.every(r=>{
    const d=scalar(r.depth_m),ref=scalar(r.depth_target_m);
    return !(r.flags&128)&&Number.isFinite(d)&&Number.isFinite(ref)&&
      near(ref,scalar(tail[0].depth_target_m))&&near(d-ref,scalar(r.depth_error_m));
  });
  const pct=fn=>100*rows.filter(fn).length/rows.length;
  const attitude=rows.every(r=>r.rpy_deg?.length===3&&r.rpy_deg.every(Number.isFinite));
  return {first_ms:rows[0].uptime_ms,last_ms:end,frames:rows.length,pressure:pressureTrace(rows),
    min_hz:Math.min(...rows.map(r=>r.frequency_hz)),max_hz:Math.max(...rows.map(r=>r.frequency_hz)),
    low_hz_pct:pct(r=>r.frequency_hz<=(task?.min_hz??.8)+.001),high_hz_pct:pct(r=>r.frequency_hz>=(task?.max_hz??1.5)-.001),
    limited_pct:pct(r=>r.allocation_flags&1024),isolated_frames:rows.filter(r=>r.flags&128).length,
    last_second_error_cm:pressure?100*mean(tail.map(r=>scalar(r.depth_error_m))):null,
    tilt_peak_deg:attitude?peak(rows.map(r=>Math.max(Math.abs(r.rpy_deg[0]),Math.abs(r.rpy_deg[1])))):null,
    roll_peak_deg:attitude?peak(rows.map(r=>r.rpy_deg[0])):null,
    pitch_peak_deg:attitude?peak(rows.map(r=>r.rpy_deg[1])):null};
}

// Diagnostic only. Deduplicate the pressure conversions before fitting the
// trend. Neither the trim state nor the frequency margin is measured thrust.
function supportTrace(rows,tail,run,version){
  const marked=r=>!!(r.allocation_flags&65536);
  const first=rows.findIndex(marked);
  const weak=first>=0;
  if(weak)check([...withRecovery,support].includes(version)&&run.wrist===2&&
    inRange(rows[first].uptime_ms-run.start_ms,1180,3560)&&rows.slice(first).every(marked),
    '支撑修正腕态、版本、介入时间或连续性异常');
  const recovery=rows.filter(r=>r.allocation_flags&131072);
  // A recovery flag can last until the next 1/10-beat allocation.
  if(recovery.length)check(withRecovery.includes(version)&&run.wrist===2&&[12,14].includes(run.trial)&&
    recovery.every(r=>inRange(r.uptime_ms-run.start_ms,2580,4970)&&r.gait_parameters[5]===0),
    '基线补偿腕态、动作或时间异常');
  const cap=r=>marked(r)?Math.min(40,.5*run.weight_mn):40;
  const trim=r=>1000*scalar(r.depth_integral_force_n);
  check(rows.every(r=>inRange(trim(r),-40.001,cap(r)+.001)),'配平超界');
  const hz=tail.map(r=>r.frequency_hz);
  const samples=new Map();
  for(const r of tail){
    const t=r.uptime_ms-scalar(r.depth_sample_age_ms);
    if(t>=run.center_ms-3000)samples.set(t,100*scalar(r.depth_error_m));
  }
  const t=[...samples.keys()],z=[...samples.values()];
  const rate=t.length>1?1000*(t.length-1)/(t.at(-1)-t[0]):0;
  const enough=t.length>=20&&rate>=8&&t.at(-1)-t[0]>=2500&&run.center_ms-t.at(-1)<=250;
  const tc=mean(t),zc=mean(z);
  const slope=enough?1000*mean(t.map((x,i)=>(x-tc)*(z[i]-zc)))/mean(t.map(x=>(x-tc)**2)):null;
  const pitch=tail.map(r=>r.rpy_deg?.[1]);
  return {engaged:weak,activation_s:weak?(rows[first].uptime_ms-run.start_ms)/1000:null,
    recovery_frames:recovery.length,recovery_first_s:recovery.length?(recovery[0].uptime_ms-run.start_ms)/1000:null,
    relative_end:weak?Math.min(1,1-run.tail_trim_mn/run.weight_mn):null,
    top_hz:(run.task?.max_hz??1.5)-Math.max(...hz),bottom_hz:Math.min(...hz)-(run.task?.min_hz??.8),
    at_limit_pct:100*mean(tail.map(r=>Number(trim(r)>=cap(r)-.01||trim(r)<=-39.99))),
    depth_slope_cm_s:slope,conversion_rms_cm:enough?rms(z):null,
    pitch_pp_deg:pitch.every(Number.isFinite)?Math.max(...pitch)-Math.min(...pitch):null};
}

function extraBound(envelope,wrist,version){
  if(![...withYawGuard,trim,guarded].includes(version))return null;
  const value=Number(envelope.w4_extra_um);
  check(Number.isInteger(value)&&String(value)===envelope.w4_extra_um&&
    (wrist===2?inRange(value,1,680):value===0),'板端开腕净空上界缺失或与腕态不符');
  return wrist===2?value:null;
}

function rejectedTrace(run,first,version){
  try{
    const envelope=event(run,'motion_envelope'),config=event(run,'motion_config');
    const task=taskSettings(run,envelope,first.water_id,first.water_wrist,version);
    const start=run.events.find(e=>e.action==='state'&&e.fields.reason==='pool_trial_running');
    if(first!==run.samples[0]||!start||!near(first.uptime_ms,start.uptime_ms,40)||
       Number(envelope.wrist)!==first.water_wrist||Number(envelope.water)!==first.water_id||
       envelope.map!==prior||Number(config.rev)!==first.revision||Number(config.fmax)!==(task?.max_hz??1.5)||
       ![10,11,12,13,14,15].includes(first.water_id)||!wrists[first.water_wrist])return null;
    extraBound(envelope,first.water_wrist,version);
    return depthTrace(checkEnvelope(run.samples,run,first.water_id,first.water_wrist,version,task),task);
  }catch{return null;}
}

function analyze(run,poolTrials,version){
  const samples=run.samples,initial=samples[0];
  const trial=initial.water_id,wrist=initial.water_wrist,revision=initial.revision;
  check([10,11,12,13,14,15].includes(trial)&&[1,2].includes(wrist)&&Number.isInteger(revision),'动作、腕态或修订缺失');
  const rejection=run.events.find(e=>e.action==='yaw_probe'&&e.fields.reason!=='0');
  if(rejection){
    const win=run.events.find(e=>e.action==='probe_window')?.fields;
    const stats=win?' · 均频 '+win.mean_hz+' Hz · 峰值深差 '+win.depth+' m · 基线 '+win.zero+' °/s':'';
    const reason=Number(rejection.fields.reason);
    throw Error('板端拒收：'+probeReason(reason,withRecovery.includes(version)?Number(win?.baseline_mask):null,trial,win?.pitch!==undefined)+stats);
  }
  const [start,center,stop]=runTimes(run.events,'pool_trial_running');
  const envelope=event(run,'motion_envelope'),config=event(run,'motion_config');
  const weight=Number(envelope.prior_mN);
  const task=taskSettings(run,envelope,trial,wrist,version);
  const pressureHz=[...withYawGuard,trim].includes(version)?Number(envelope.pressure_hz):null;
  if(pressureHz!==null)check([10,20,50].includes(pressureHz),'压力档位不符');
  check(Number(envelope.water)===trial&&Number(envelope.wrist)===wrist&&envelope.map===prior&&
    Number.isInteger(weight)&&inRange(weight,task?20:60,task?150:95)&&Number(config.rev)===revision&&Number(config.fmax)===(task?.max_hz??1.5),
    '动作包络、先验或参数事件不符');
  for(const [state,t] of [[2,start],[6,center],[3,stop]]){
    check(poolTrials.some(e=>Number(e.fields.trial)===trial&&Number(e.fields.state)===state&&e.result===0&&
      e.fields.depth_control==='1'&&near(e.uptime_ms,t,60)),'缺少板端执行或停止事件');
  }
  const duration=center-start,nominal=task?task.run_s*1000:{10:16000,11:8000,13:18000,15:60000}[trial];
  check(near(stop-center,2300,60)&&(nominal?near(duration,nominal,60):inRange(duration,10800,19060)),
    '主动段或回中时长不符');
  const rows=checkEnvelope(samples,run,trial,wrist,version,task);
  check(rows.length&&near(rows[0].uptime_ms,start,40)&&inRange(center-rows.at(-1).uptime_ms,0,40),'运动样本首尾缺失');
  const tail=rows.filter(r=>r.uptime_ms>=center-3000);
  check(tail.length>=140&&tail[0].uptime_ms<=center-2965&&!tail.some(r=>r.flags&128),'末 3 秒缺帧或压力隔离');
  const trace=depthTrace(rows,task),recent=pressureTrace(tail);
  check(trace.pressure&&recent?.distinct>=12&&recent.max_gap_ms<=250&&
    tail.every(r=>near(scalar(r.depth_target_m),scalar(tail[0].depth_target_m))&&
      near(scalar(r.depth_m)-scalar(r.depth_target_m),scalar(r.depth_error_m))),
    '压力时间戳或末 3 秒深差记录异常');
  const d=r=>100*r.depth_error_m[0],y=r=>r.yaw_error_deg[0],hz=rows.map(r=>r.frequency_hz);
  const out={session:run.id,trial,wrist,revision,task,pressure_hz:pressureHz,weight_mn:weight,w4_extra_um:extraBound(envelope,wrist,version),
    s2_us:initial.pwm_us[2]??0,start_ms:start,center_ms:center,stop_ms:stop,
    frames:rows.length,range_hz:[Math.min(...hz),Math.max(...hz)],tail_hz:mean(tail.map(r=>r.frequency_hz)),
    depth_peak_cm:peak(rows.map(d)),depth_tail_cm:rms(tail.map(d)),yaw_peak_deg:peak(rows.map(y)),yaw_tail_deg:rms(tail.map(y)),
    heave_peak_cm_s:100*peak(rows.map(r=>scalar(r.depth_rate_mps))),
    excursion_frames:rows.filter(r=>r.allocation_flags&0x3c0000).length,
    clipped_frames:rows.filter(r=>r.allocation_flags&128).length,
    isolated_frames:rows.filter(r=>r.flags&128).length,force_limited_pct:100*mean(rows.map(r=>Number(!!(r.allocation_flags&1024)))),
    tail_trim_mn:scalar(rows.at(-1).depth_integral_force_n)*1000,depth_trace:trace};
  if(withYawGuard.includes(version))out.support=supportTrace(rows,tail,out,version);
  const cycles=trial===14?6:version===legacy?8:10;
  if(trial===12||trial===14){
    if(withRecovery.includes(version))check(event(run,'probe_window').baseline_mask==='0','基线记录缺失或异常');
    out.probe=probeStats(run,trial,revision,cycles);
  }
  if(trial===12){
    checkExcitation(rows,start,center,run.id%2?-1:1,cycles);
  }
  if(headingTrial(trial)){
    const last=rows.at(-1),fixed=trial===15;
    if(fixed){
      check(event(run,'motion_load').adapt==='0'&&envelope.source==='0'&&envelope.ref_hz==='0'&&
        envelope.anchor==='0'&&Number(envelope.lag)===.4&&near(last.water_gain_dps,fixedGain)&&
        samples.every(r=>r.water_anchor_dps===0&&r.water_updates===0&&r.water_gain_dps===last.water_gain_dps),
        '固定参数锁航的来源、增益或更新记录异常');
    }else check(inRange(last.water_anchor_dps,6,60)&&near(last.water_anchor_dps,Number(envelope.anchor),.01)&&
      rows.every((r,i)=>r.water_anchor_dps===last.water_anchor_dps&&inRange(r.water_gain_dps,6,60)&&
        Number.isInteger(r.water_updates)&&r.water_updates>=(i?rows[i-1].water_updates:0)),'锁航锚点或更新记录无效');
    const enabled=rows.findIndex(r=>r.yaw_response_dps!==undefined);
    const firstMs=rows[enabled]?.uptime_ms-start;
    check((fixed?inRange(firstMs,690,1060):inRange(firstMs,3440,7060))&&
      rows.slice(enabled).every(r=>inRange(r.yaw_response_dps,6,60)&&Number.isFinite(r.yaw_bias_dps)&&
        (fixed?typeof r.yaw_lost==='boolean':r.yaw_lost===false)),'没有连续有效的锁航反馈');
    if(fixed)check(rows.slice(enabled).every(r=>r.yaw_response_dps===last.water_gain_dps&&
      r.yaw_bias_dps===0&&r.yaw_trim_updates===0&&r.yaw_autotrim===false&&scalar(r.ramp)===1),
      '固定参数锁航出现变增益、偏置或自动修正');
    const refHz=Number(envelope.ref_hz);
    const gap=fixed?null:peak(rows.slice(enabled).map(r=>r.frequency_hz-refHz));
    if(version===protocol){
      check(rows.slice(0,enabled).every(r=>r.gait_parameters[5]===0),'接管前存在纠偏指令');
      if(!fixed&&out.support.engaged)check(firstMs>=3960,'开腕弱支撑锁航过早');
    }
    out.lock={fixed,source_session:Number(envelope.source),ref_hz:refHz,lag_s:Number(envelope.lag),
      first_observed_s:firstMs/1000,peak_gap_hz:gap,
      anchor_dps:last.water_anchor_dps,gain_dps:last.water_gain_dps,
      bias_dps:last.yaw_bias_dps,updates:last.water_updates};
    if(fixed)out.disturbance={
      roll_frames:rows.filter(r=>(r.allocation_flags&waterWarning.roll)||Math.abs(r.rpy_deg[0])>=20).length,
      roll_peak_deg:peak(rows.map(r=>r.rpy_deg[0])),pitch_peak_deg:peak(rows.map(r=>r.rpy_deg[1])),
      depth_frames:rows.filter(r=>(r.allocation_flags&waterWarning.depth)||Math.abs(d(r))>8.001).length,
      heave_frames:rows.filter(r=>(r.allocation_flags&waterWarning.heave)||Math.abs(scalar(r.depth_rate_mps))>.10001).length,
      heave_peak_cm_s:100*peak(rows.map(r=>scalar(r.depth_rate_mps))),
      course_frames:rows.filter(r=>(r.allocation_flags&waterWarning.course)||Math.abs(y(r))>30).length,
      recovery_warning_frames:rows.filter(r=>(r.allocation_flags&waterWarning.weak)||r.yaw_lost||r.yaw_cycle_state===5).length};
  }
  return out;
}

function verifyLinks(r,previous,version){
  if(r.trial===15||(!r.probe?.paired_dps&&!r.lock))return;
  const same=previous&&!previous.error&&previous.trial===12&&previous.session+1===r.session&&
    previous.wrist===r.wrist&&previous.w4_extra_um===r.w4_extra_um&&
    previous.pressure_hz===r.pressure_hz&&
    previous.s2_us===r.s2_us&&previous.weight_mn===r.weight_mn&&previous.revision+3===r.revision&&
    inRange(r.start_ms-previous.stop_ms,29940,320060);
  check(same,'缺少同腕态、同净空上界、同先验、同压力档位的相邻 K 辨识，或间隔不符');
  const last=previous.probe;
  if(r.lock){
    check(r.lock.source_session===previous.session&&last.paired_dps>0&&near(last.paired_dps,r.lock.anchor_dps,.002)&&
      near(r.lock.ref_hz,last.paired_hz,.0011)&&near(r.lock.lag_s,last.paired_lag_s,.0006),
      '锁航锚点与双轮记录不一致');
    // Only the logged reference is rounded to four significant digits.
    // The board checks 0.15 Hz against the unrounded reference every tick.
    if(version===protocol)check(inRange(r.lock.ref_hz,.8,1.5)&&r.lock.peak_gap_hz<=.150501,
      '锁航样本超出双轮辨识频带');
    return;
  }
  const p=r.probe,a=p.response_dps,b=last.response_dps;
  check(p.previous_session===previous.session&&near(p.previous_dps,b,.002)&&a*b>0&&
    Math.max(Math.abs(a),Math.abs(b))<=1.2001*Math.min(Math.abs(a),Math.abs(b))&&
    near(p.paired_dps,(a+b)/2,.002)&&near(p.mean_hz,last.mean_hz,.051)&&
    inRange(p.prediction_rms,0,.2001*Math.abs(b)),'两轮符号、增益、均频或反序预测不一致');
  p.paired_hz=(p.mean_hz+last.mean_hz)/2;
  p.paired_lag_s=(p.lag_s+last.lag_s)/2;
}

// A 50 Hz log can contain repeated snapshots of a single IMU conversion.
// Never interpret the old independent-INS field as a live acceleration.
function accelerationTrace(rows){
  let count=0,peakNorm=0,peakZ=0,last=0,saturation=0,previous;
  for(const r of rows){
    const current=r.imu_saturation_events;
    if(Number.isInteger(current)){
      if(current>=previous)saturation+=current-previous;
      previous=current;
    }
    const a=r.linear_accel_world_mps2;
    if(!(r.flags&4)||!r.imu_calibrated||!Number.isSafeInteger(r.imu_sensor_time_us)||
       r.imu_sensor_time_us<=last||!inRange(scalar(r.imu_age_ms),0,20)||
       !Array.isArray(a)||a.length!==3||!a.every(Number.isFinite))continue;
    last=r.imu_sensor_time_us;
    count++;
    peakNorm=Math.max(peakNorm,Math.hypot(...a));
    peakZ=Math.max(peakZ,Math.abs(a[2]));
  }
  return {distinct:count,frames:rows.length,peak_mps2:count?peakNorm:null,
    vertical_peak_mps2:count?peakZ:null,saturation_increase:saturation};
}

export function readWaterLog(text){
  const {header:h,sessions,poolTrials}=readExport(text,{allowEmpty:true});
  check(Object.hasOwn(versions,h.water_protocol)&&h.water_clearance_sha256===clearance&&h.water_lift_prior===prior,
    '不是配套的 K4B、K4R、K4S、K4Y、K4T、K4G、K4 或 K3 运动日志，或净空校验不符');
  // Failure during placement has no new session ID and no corresponding samples.
  const interruptions=poolTrials.filter(e=>[10,11,12,13,14,15].includes(Number(e.fields.trial))&&
    ['4','5'].includes(e.fields.state)).map(e=>({trial:Number(e.fields.trial),uptime_ms:e.uptime_ms,
      state:e.fields.state==='4'?'failed':'cancelled',reason:e.fields.reason}));
  const report={kind:'r66_water_review_v1',device_id:h.device_id,boot_id:h.boot_id,protocol:h.water_protocol,clearance_sha256:clearance,interruptions,
    sample_first:h.sample_first,sample_end:h.sample_end,sample_capacity_wrapped:h.sample_capacity_wrapped,
    fixture:h.device_id==='test',runs:[]};
  for(const run of [...sessions.values()].sort((a,b)=>a.id-b.id)){
    const first=run.samples.find(x=>x.water_id);
    if(!first)continue;
    const imu=h.accel_source==='vqf_sensor_to_world_minus_gravity_z'?accelerationTrace(run.samples):null;
    try{
      const result=analyze(run,poolTrials,h.water_protocol);
      verifyLinks(result,report.runs.at(-1),h.water_protocol);
      report.runs.push({...result,imu});
    }catch(e){
      const state=run.events.find(x=>x.action==='state'&&x.fields.motion==='0'&&x.fields.pwm==='0');
      report.runs.push({session:run.id,trial:first.water_id,wrist:first.water_wrist,error:e.message,imu,
        stop_reason:state?.fields.reason||null,depth_trace:rejectedTrace(run,first,h.water_protocol)});
    }
  }
  check(report.runs.length||interruptions.length,'日志中没有双腕态运动样本');
  return {report,sessions};
}

export function noteEvidence(run,samples,note){
  check(!run.error&&[10,11,13,15].includes(run.trial)&&note?.video?.trim()&&note.contact_free===true,'缺少影像编号或无接触确认');
  const result={video:note.video.trim(),contact_free:true};
  if(run.trial===11){
    const {along_cm,drift_cm,error_cm}=note;
    check(Number.isFinite(along_cm)&&Number.isFinite(drift_cm)&&Number.isFinite(error_cm)&&error_cm>0&&
      note.same_interval===true,'需要等时、同向、已标定的位移和合计误差界');
    const net=along_cm-drift_cm;
    check(Number.isFinite(net),'净位移无效');
    return {...result,same_interval:true,along_cm,drift_cm,error_cm,net_cm:net,
      direction:net>error_cm?'前进':net< -error_cm?'后退':'未分辨'};
  }
  check(inRange(note.end_s,0,(run.center_ms-run.start_ms)/1000-1),'扰动结束时刻须在主动段且保留至少 1 秒');
  const heading=run.trial===13||run.trial===15;
  if(heading){
    check(Number.isFinite(note.begin_s)&&note.begin_s>(run.lock||run.direct)?.first_observed_s&&note.begin_s<note.end_s,
      '扰动开始必须晚于首个锁航样本，且早于扰动结束');
    result.begin_s=note.begin_s;
  }
  const t0=run.start_ms+1000*note.end_s;
  const after=samples.filter(r=>r.uptime_ms>=t0&&r.control_ticks>0);
  check(after.length&&after.every(r=>!(r.flags&128)),'扰动后压力有隔离帧');
  // First time from which all remaining samples are inside the band for at least one second.
  const last=after.findLastIndex(r=>Math.abs(r.depth_error_m[0])>.02||
    (heading&&Math.abs(r.yaw_error_deg[0])>5));
  const stable=after[last+1]?.uptime_ms;
  return {...result,end_s:note.end_s,observed_excursion:last>=0,
    recovery_s:last>=0&&stable<=run.center_ms-1000?(stable-t0)/1000:null};
}

export function verdict(run){
  if(run.error)return run.error+(run.stop_reason&&run.stop_reason!=='motion_complete'?' · '+run.stop_reason:'');
  const p=run.probe,e=run.evidence;
  if(run.trial===14){
    const s=run.support;
    if(run.depth_tail_cm>2||s?.conversion_rms_cm>2)return '零差动 · 末段深差超标';
    if(!s||s.depth_slope_cm_s===null||s.pitch_pp_deg===null)return '零差动完成 · 配平证据不足';
    if(Math.abs(s.depth_slope_cm_s)>.5)return s.depth_slope_cm_s>0?'零差动 · 仍在下沉':'零差动 · 仍在上浮';
    if(s.at_limit_pct>=50||Math.min(s.top_hz,s.bottom_hz)<=.00101)return '零差动 · 配平贴限';
    return '零差动稳定'+(Math.min(s.top_hz,s.bottom_hz)<.15?' · 频率余量小':'');
  }
  if(run.trial===12){
    if(p.response_dps<0)return '方向冲突';
    if(p.paired_dps>0)return '已记录双轮';
    return p.previous_session?'未配对':'仅单轮';
  }
  if(run.depth_tail_cm>(run.trial===11?3:2))return '深差超标';
  if([13,15].includes(run.trial)&&run.yaw_tail_deg>5)return '航向超标';
  if(run.trial===11)return e?e.direction+' · 净 '+e.net_cm.toFixed(1)+' cm':'深差达标，待核位移';
  return !e?'末段达标，未标扰动':!e.observed_excursion?'扰动结束后未观察到越界':
    e.recovery_s===null?'未持续回稳':'回稳 '+e.recovery_s.toFixed(2)+' s';
}
