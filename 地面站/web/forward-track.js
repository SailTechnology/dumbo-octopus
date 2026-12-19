import {runTimes} from './yaw-registration.js';

// Fixed pool coordinates only. Never infer speed from thrust, IMU or yaw.
const check=(ok,message)=>{if(!ok)throw Error(message);};
const finite=Number.isFinite;
const text=s=>typeof s==='string'&&s.trim().length>0;
const vector=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(finite);
const mean=a=>a.reduce((s,v)=>s+v,0)/a.length;
const rms=a=>Math.sqrt(mean(a.map(v=>v*v)));

// Sample fractions over precisely the camera interval, not the entire gear.
// Missing diagnostics on an older controller must not read as "zero losses".
function demandStats(rows,controller){
  const observed=rows.every(x=>finite(x.forward_fraction)&&x.forward_fraction>=0&&x.forward_fraction<=1);
  const recheck=controller==='heading-recheck-20261218';
  const current=recheck||controller==='heading-recovery-20261218';
  const signed=rows.some(x=>finite(x.yaw_response_dps)&&x.yaw_response_dps!==0);
  if(current)check(observed,'推进请求比例不完整');
  const stats={effective_request_mn:observed?1000*mean(rows.map(x=>x.forward_request_n*x.forward_fraction)):null,
    lost_pct:null,capped_pct:null,refined_pct:null};
  if(!current||!signed)return stats;
  check(rows.every(x=>x.yaw_response_dps===rows[0].yaw_response_dps&&
    ['yaw_recovery_enabled','yaw_lost','yaw_capped','cruise_refine_enabled','cruise_refined']
      .every(k=>typeof x[k]==='boolean')&&
    x.yaw_recovery_enabled===rows[0].yaw_recovery_enabled&&x.cruise_refine_enabled===rows[0].cruise_refine_enabled&&
    (x.yaw_recovery_enabled||!(x.yaw_lost||x.yaw_capped||x.cruise_refine_enabled))&&
    (!x.cruise_refined||x.cruise_refine_enabled)),'失航保护或寻优记录不完整');
  const pct=k=>100*mean(rows.map(x=>Number(x[k])));
  if(recheck){
    const enabled=rows[0].yaw_recheck_enabled;
    check(typeof enabled==='boolean'&&rows.every(x=>x.yaw_recheck_enabled===enabled&&(!enabled||(
      x.yaw_recovery_enabled&&Number.isInteger(x.yaw_recheck_state)&&x.yaw_recheck_state>=0&&x.yaw_recheck_state<=5&&
      Number.isInteger(x.yaw_recheck_step)&&x.yaw_recheck_step>=0&&x.yaw_recheck_step<=12&&
      Number.isInteger(x.yaw_recheck_reason)&&x.yaw_recheck_reason>=0&&x.yaw_recheck_reason<=7&&
      finite(x.yaw_recheck_ratio)&&x.yaw_recheck_ratio>=0&&x.yaw_recheck_ratio<=2&&
      finite(x.yaw_recheck_drive_dps)&&Math.abs(x.yaw_recheck_drive_dps)<=4
    ))),'主动复核记录不完整');
    stats.recheck_enabled=enabled;
    stats.recheck_pct=enabled?100*mean(rows.map(x=>Number(x.yaw_recheck_state===2))):null;
    stats.recheck_end_state=enabled?rows.at(-1).yaw_recheck_state:null;
    stats.recheck_end_reason=enabled?rows.at(-1).yaw_recheck_reason:null;
  }
  return {...stats,recovery_enabled:rows[0].yaw_recovery_enabled,refine_enabled:rows[0].cruise_refine_enabled,
    lost_pct:rows[0].yaw_recovery_enabled?pct('yaw_lost'):null,
    capped_pct:rows[0].yaw_recovery_enabled?pct('yaw_capped'):null,
    refined_pct:rows[0].cruise_refine_enabled?pct('cruise_refined'):null};
}

export function forwardSessions(data){
  return [...data.sessions.values()].filter(s=>s.samples.some(x=>x.identification_mode===0&&
    x.bench_force_frame&&x.forward_request_n>0)).map(s=>s.id);
}

export function trackSheet({header,sessions,poolTrials},session){
  const run=sessions.get(session);
  check(run,'没有选定双档前进记录');
  const [start,center,stop]=runTimes(run.events,'pool_trial_running');
  check(poolTrials.some(e=>e.fields.trial==='3'&&e.fields.reason==='running'&&
    e.fields.depth_control==='1'&&e.result===0&&Math.abs(e.uptime_ms-start)<100),'缺少池试 3 定深前进事件');
  const samples=run.samples,revision=samples[0]?.revision;
  check(Number.isInteger(revision)&&Math.abs(center-start-60000)<=100&&Math.abs(stop-center-2000)<=100&&
    Math.abs(samples[0]?.uptime_ms-start)<=60&&Math.abs(samples.at(-1)?.uptime_ms-center)<=60,
    '不是完整的 60 秒双档试验');
  // Exclude startup and the level change, including the 100 ms allocation cadence.
  const levels=[0,1].map(i=>{
    const lo=start+30000*i+2000,hi=start+30000*(i+1)-500;
    const rows=samples.filter(x=>x.uptime_ms>=lo&&x.uptime_ms<=hi);
    const force=rows[0]?.forward_request_n;
    check(finite(force)&&force>=0&&rows.every(x=>x.controller_id===3&&x.revision===revision&&
      x.identification_mode===0&&x.bench_force_frame===true&&Math.abs(x.forward_request_n-force)<1e-5),
      '档内配置或前进需求变化');
    return {request_n:force,window_ms:[lo,hi],contact_free:null,points:[]};
  });
  check(levels[1].request_n>levels[0].request_n,'前进档位不递增');
  return {kind:'r66_forward_track_v1',device_id:header.device_id,boot_id:header.boot_id,
    session,revision,fin:'R66',wrist:null,net_weight_n:null,video_id:null,calibration_id:null,
    fixed_camera:null,alignment_error_ms:null,position_error_m:null,target_xy:null,
    columns:['uptime_ms','x_m','y_m'],levels};
}

export function measureTrack(data,sheet){
  const ref=trackSheet(data,sheet.session);
  check(['kind','device_id','boot_id','revision','fin'].every(k=>sheet[k]===ref[k])&&
    sheet.wrist==='拆腕'&&finite(sheet.net_weight_n)&&text(sheet.video_id)&&text(sheet.calibration_id)&&
    sheet.fixed_camera===true&&JSON.stringify(sheet.columns)===JSON.stringify(ref.columns),
    '缺少本次拆腕装配或固定视角标定');
  const err=sheet.alignment_error_ms;
  check(finite(err)&&err>=0&&err<=30&&finite(sheet.position_error_m)&&sheet.position_error_m>0&&
    vector(sheet.target_xy,2)&&Math.hypot(...sheet.target_xy)>1e-8&&sheet.levels?.length===2,
    '对时、位置误差或目标方向无效');
  const [a,b]=sheet.target_xy.map(x=>x/Math.hypot(...sheet.target_xy));
  const {samples}=data.sessions.get(sheet.session);
  const levels=ref.levels.map(({request_n,window_ms:[lo,hi]},i)=>{
    const {points,contact_free,request_n:request}=sheet.levels[i];
    check(contact_free===true&&request===request_n&&Array.isArray(points)&&points.length>=11&&
      points.every((p,j)=>vector(p,3)&&p[0]>=lo+err&&p[0]<=hi-err&&(!j||
        (p[0]>points[j-1][0]&&p[0]-points[j-1][0]<=500))),'轨迹缺失、错档、接触或采样间隔超过 0.5 秒');
    const [t0,x0,y0]=points[0],[t1,x1,y1]=points.at(-1),dt=(t1-t0)/1000;
    check(dt>=5,'每档需至少 5 秒连续无接触轨迹');
    const rows=samples.filter(x=>x.uptime_ms>=t0&&x.uptime_ms<=t1);
    check(rows[0]?.uptime_ms-t0<=30&&t1-rows.at(-1)?.uptime_ms<=30&&
      rows.every((x,j)=>Number.isInteger(x.flags)&&(x.flags&247)===103&&
        vector(x.yaw_error_deg,1)&&vector(x.depth_error_m,1)&&
        (!j||(x.seq===rows[j-1].seq+1&&x.uptime_ms>rows[j-1].uptime_ms&&
          x.uptime_ms-rows[j-1].uptime_ms<=30))),'轨迹时段缺帧、保护或姿态深度异常');
    const cross=points.map(([,x,y])=>a*(y-y0)-b*(x-x0));
    const along=a*(x1-x0)+b*(y1-y0),bound=2*sheet.position_error_m;
    return {request_n,interval_ms:[t0,t1],points:points.length,duration_s:dt,
      ...demandStats(rows,data.header.yaw_controller_id),
      along_m:along,along_mps:along/dt,cross_mps:cross.at(-1)/dt,
      max_abs_cross_m:cross.reduce((max,x)=>Math.max(max,Math.abs(x)),0),
      direction:along>bound?'前进':along< -bound?'后退':'方向未分辨',
      yaw_rms_deg:rms(rows.map(x=>x.yaw_error_deg[0])),
      depth_rms_m:rms(rows.map(x=>x.depth_error_m[0])),
      limited_fraction:mean(rows.map(x=>(x.flags&8)?1:0))};
  });
  return {...ref,fixed_camera:true,wrist:sheet.wrist,video_id:sheet.video_id,calibration_id:sheet.calibration_id,
    net_weight_n:sheet.net_weight_n,alignment_error_ms:err,position_error_m:sheet.position_error_m,
    kind:'r66_forward_result_v1',target_xy:[a,b],levels};
}
