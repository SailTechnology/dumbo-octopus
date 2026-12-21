import {waterAmplitude,maneuverTrial} from './water-review.js';

export const schema='dumbo-water-task/v3';
export const fields={
  wait_s:['放置 / s',1,60,1,20],run_s:['提醒 / s',3,120,1,60],weight_mn:['净重先验 / mN',20,150,1,70],
  min_hz:['下限 / Hz',.8,1.5,.01,.8],start_hz:['起拍 / Hz',.8,1.5,.01,1],max_hz:['上限 / Hz',.8,1.5,.01,1.5],
  a_deg:['A 半幅上限 / °',25,45,.01,45],b_deg:['B 半幅 / °',20,40,.01,40],forward_pct:['推进比例 / %',1,100,1,100],
  depth_kp:['深度 Kp',.001,3,.001,.68],depth_ki:['深度 Ki',0,1,.001,.13],depth_kd:['深度 Kd',0,4,.001,.95],
  yaw_kp:['航向 Kp',.0001,.2,.0001,.054],yaw_kd:['航向 Kd',0,.15,.0001,.0233],yaw_pct:['差动上限 / %',1,100,1,100],
};

const exact=(obj,keys)=>obj && typeof obj==='object' && !Array.isArray(obj) &&
  Object.keys(obj).length===keys.length && keys.every(k=>Object.hasOwn(obj,k));

export function checkPackage(pkg){
  const legacy=pkg?.schema==='dumbo-water-task/v2';
  if(!exact(pkg,['schema','trial_id','wrist','weight_mn','water_task']) || (!legacy&&pkg.schema!==schema) ||
     ![10,11,15,16].includes(pkg.trial_id) || (legacy&&pkg.trial_id===16) || ![1,2].includes(pkg.wrist))throw Error('任务包版本、项目或腕态不正确');
  const coord=pkg.trial_id===16;
  const t=pkg.water_task;
  const keys=Object.keys(fields).filter(k=>k!=='weight_mn');
  if(t && Object.hasOwn(t,'maneuver')){
    if(typeof t.maneuver!=='boolean'||(t.maneuver&&(legacy||!maneuverTrial(pkg.trial_id))))
      throw Error('机动优先仅适用于 V3 定深锁航或协同控制，开关须为布尔值');
    keys.push('maneuver');
  }
  if(!exact(t,[...keys,'ballast_g','log_enabled']) || typeof t.log_enabled!=='boolean' ||
     !(t.ballast_g===null || (Number.isInteger(t.ballast_g)&&t.ballast_g>=0&&t.ballast_g<=5000)))
    throw Error('任务字段、日志开关或实物配重不正确');
  for(const [key,[name,min,max,step]] of Object.entries(fields)){
    const value=key==='weight_mn'?pkg.weight_mn:t[key];
    const lower=coord&&key==='forward_pct'?0:min;
    if(!Number.isFinite(value)||value<lower||value>max||Math.abs(value/step-Math.round(value/step))>1e-6)
      throw Error(name+' 超出范围或精度不符');
  }
  if(t.start_hz<t.min_hz||t.start_hz>t.max_hz)throw Error('起拍频率需在上下限之间');
  if(t.a_deg>waterAmplitude(pkg.wrist,pkg.trial_id,!legacy) ||
     (pkg.trial_id!==11 && (t.a_deg<30 || t.b_deg<(coord&&t.forward_pct>0?30:40))))
    throw Error('鳍幅超出当前腕态或项目范围');
  // Older boards enforce an exact key set, even for disabled options.
  if(t.maneuver===false){
    const {maneuver,...water_task}=t;
    return {...pkg,water_task};
  }
  return pkg;
}

export function matchesTask(board,pkg){
  const t=board?.task;
  return board?.id===pkg.trial_id && board.wrist===pkg.wrist && board.weight_mn===pkg.weight_mn &&
    (board.w4_extra_um??0)===(pkg.wrist===2?680:0) && exact(t,Object.keys(pkg.water_task)) &&
    Object.entries(pkg.water_task).every(([k,v])=>typeof v==='number'?
      Number.isFinite(t[k])&&Math.abs(t[k]-v)<=Math.abs(v)*1e-6:t[k]===v);
}
