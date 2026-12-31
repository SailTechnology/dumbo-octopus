import {checkRoute} from './water-route.js';
import {waterAmplitude,maneuverTrial} from './water-review.js';

export const schema='dumbo-water-task/v3';
export const wristAssistId='r66-wrist-v2';
export const wristAggressionId='r66-wrist-aggression-v1';
export const wristVariableId='r66-wrist-variable-v1';
export const wristGraspId='r66-wrist-grasp-v3';
export const contactFields={
  grasp_min_cm:['最少下沉 / cm',1,30,1,3],
  grasp_recent_ms:['下沉回看 / ms',300,5000,1,1500],
  grasp_down_mm_s:['下沉速度至少 / mm/s',3,100,1,16],
  grasp_stop_mm_s:['进入停滞速度上限 / mm/s',1,30,1,14],
  grasp_dwell_ms:['停滞确认 / ms',100,3000,1,100],
  grasp_band_mm:['期间最大偏移 / mm',1,20,1,5],
  grasp_drift_mm:['结束净偏移上限 / mm',1,15,1,4],
  grasp_break_mm_s:['期间速度上限 / mm/s',3,80,1,20],
  grasp_margin_cm:['比释放位置深至少 / cm',1,30,1,3],
};
export const graspFields={
  ...contactFields,
  grasp_release_cm:['释放深度 / cm',10,100,1,20],
  grasp_close_ms:['合拢时长 / ms',1000,6000,1,1200],
  grasp_travel_cm:['最大下沉 / cm',10,200,1,80],
};
const graspKeys=['wrist_grasp',...Object.keys(graspFields),'grasp_auto_release'];
const graspTaskKeys=[...graspKeys,'wrist_reverse'];

export function checkGrasp(t){
  if(t.wrist_grasp!==true||t.wrist_reverse!==false||typeof t.grasp_auto_release!=='boolean')
    throw Error('抓取须用本机方向（500 µs 展开、2500 µs 收拢），自动释放须为布尔值。旧任务请重新生成');
  for(const [k,[name,min,max]] of Object.entries(graspFields)){
    if(!Number.isInteger(t[k])||t[k]<min||t[k]>max)
      throw Error(name+' 须为 '+min+' 至 '+max+' 的整数');
  }
  if(Object.hasOwn(t,'grasp_lead_cm')&&(!t.grasp_auto_release||!Number.isInteger(t.grasp_lead_cm)||
     t.grasp_lead_cm<1||t.grasp_lead_cm>10||t.grasp_release_cm-t.grasp_lead_cm<5))
    throw Error('上浮余量须为 1–10 cm，临时目标深度至少 5 cm');
  if(t.grasp_min_cm>=t.grasp_travel_cm)throw Error('最少下沉必须小于最大下沉行程');
  if(t.grasp_stop_mm_s>=t.grasp_down_mm_s)throw Error('进入停滞速度上限必须低于下沉速度门槛');
  if(t.grasp_stop_mm_s>t.grasp_break_mm_s)throw Error('期间速度上限不能小于进入停滞速度上限');
  if(t.grasp_drift_mm>t.grasp_band_mm)throw Error('结束净偏移不能超过期间最大偏移');
}

export const wristFields={
  wrist_hz:['单拍内频率 / Hz',.2,1.5,.01,1],
  wrist_close_pct:['收拢 / %',10,70,1,20],
  wrist_hold_pct:['停留 / %',0,30,1,9],
  wrist_amp_pct:['幅度上限 / %',1,100,1,85],
};
const wristKeys=['wrist_assist',...Object.keys(wristFields),'wrist_reverse'];
export const wristDelayId='r66-wrist-delay-v1';
const wristOptions=['wrist_aggression','wrist_variable','wrist_delay_s'];
const wristTaskKeys=[...wristKeys,...wristOptions];

export function checkWrist(t){
  if(t.wrist_assist!==true||typeof t.wrist_reverse!=='boolean')
    throw Error('扑腕任务需完整的六项参数，启用值须为 true，反向须为布尔值');
  for(const [k,[name,min,max,step]] of Object.entries(wristFields)){
    const n=t[k];
    if(!Number.isFinite(n)||n<min||n>max||(step===1?!Number.isInteger(n):n!==Math.round(100*n)/100))
      throw Error(name+' 须为 '+min+' 至 '+max+'，步长 '+step);
  }
  if(t.wrist_close_pct+t.wrist_hold_pct>90)throw Error('收拢与停留之和不能超过 90%');
  if(Object.hasOwn(t,'wrist_aggression')&&(!Number.isInteger(t.wrist_aggression)||t.wrist_aggression<0||t.wrist_aggression>100))
    throw Error('腕部介入激进度须为 0 至 100 的整数');
  if(Object.hasOwn(t,'wrist_delay_s')&&(!Number.isInteger(t.wrist_delay_s)||t.wrist_delay_s<1||t.wrist_delay_s>15))
    throw Error('腕部启动不应期须为 1 至 15 的整数秒');
  if(Object.hasOwn(t,'wrist_variable')&&t.wrist_variable!==true)
    throw Error('无级收腕仅可为 true，固定收腕须省略此字段');
}

// Optional fast-stroke fields are not part of ordinary tasks or local drafts.
export const fastRatios={
  stroke_ratio:['快拍相位倍率',1,2,.05,1.5],
  lift_ratio:['上浮双程倍率',1,1.8,.05,1],
};
const ratioKeys=Object.keys(fastRatios);
const validRatio=(key,n)=>Number.isFinite(n)&&n>=fastRatios[key][1]&&n<=fastRatios[key][2];
export const fields={
  wait_s:['放置 / s',1,60,1,20],run_s:['提醒 / s',3,120,1,60],weight_mn:['净重先验 / mN',20,150,1,70],
  min_hz:['下限 / Hz',.2,1.5,.01,.2],start_hz:['起拍 / Hz',.8,1.5,.01,1],max_hz:['上限 / Hz',.8,1.5,.01,1.5],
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
  const c5=t&&Object.hasOwn(t,'w480_beta_pct');
  if(c5){
    if(legacy||pkg.wrist!==2||!Number.isInteger(t.w480_beta_pct)||t.w480_beta_pct<0||t.w480_beta_pct>100||
       t.log_enabled!==true||['wrist_assist','wrist_grasp','maneuver','fast_stroke'].some(k=>Object.hasOwn(t,k)))
      throw Error('W480 须从展腕启动、启用日志，爆发度 0 至 100%');
    keys.push('w480_beta_pct');
    if(Object.hasOwn(t,'route_kind')){
      checkRoute(t);
      if(!coord||(t.route_kind===1)!==Object.hasOwn(t,'w480_wrist_hz')||
         (t.route_kind===1&&!Object.hasOwn(t,'w480_delay_s')))throw Error('两潜两浮需整拍和不应期，近底前进需固定展腕');
      keys.push('route_kind','route_cm','route_yaw');
    }
    if(Object.hasOwn(t,'stop_at_end')){
      if(t.stop_at_end!==true)throw Error('到时停机仅接受 true 或省略');
      keys.push('stop_at_end');
    }
    if(Object.hasOwn(t,'w480_wrist_hz')){
      const hz=t.w480_wrist_hz;
      if(!coord||(!t.route_kind&&t.forward_pct!==0)||!Number.isFinite(hz)||hz<.2||hz>1||hz!==Math.round(hz*100)/100)
        throw Error('W480 整拍扑腕限 #16 零前推，腕频 0.20 至 1.00 Hz');
      keys.push('w480_wrist_hz');
      if(Object.hasOwn(t,'w480_delay_s')){
        if(!Number.isInteger(t.w480_delay_s)||t.w480_delay_s<1||t.w480_delay_s>15)
          throw Error('W480 腕部启动不应期须为 1 至 15 的整数秒');
        keys.push('w480_delay_s');
      }
    }
  }
  // Only wrist_reverse is shared. A partial grasp must never become an assist task.
  const grasp=t&&graspKeys.some(k=>Object.hasOwn(t,k));
  if(t && (grasp||wristTaskKeys.some(k=>Object.hasOwn(t,k)))){
    if(legacy||!coord||pkg.wrist!==2||t.forward_pct!==0||t.b_deg!==40||
       Object.hasOwn(t,'maneuver')||Object.hasOwn(t,'fast_stroke'))
      throw Error((grasp?'抓取':'扑腕')+'仅限 V3 #16 展腕、零前推、B 上限 40°，不可叠加机动或快拍');
    if(grasp){
      if(wristTaskKeys.some(k=>k!=='wrist_reverse'&&Object.hasOwn(t,k)))
        throw Error('抓取不可叠加腕助步态、无级收腕或介入激进度');
      checkGrasp(t);
      keys.push(...graspTaskKeys);
      if(Object.hasOwn(t,'grasp_lead_cm'))keys.push('grasp_lead_cm');
      if(Object.hasOwn(t,'grasp_c4_beta_pct')){
        const beta=t.grasp_c4_beta_pct;
        if(!Number.isInteger(beta)||beta<0||beta>100||t.log_enabled!==true||t.a_deg!==42||t.min_hz!==.2||t.max_hz!==1.5)
          throw Error('C4 抓取须记录日志，爆发度为 0–100 整数，拍频 0.2–1.5 Hz，鳍幅由网络分配');
        keys.push('grasp_c4_beta_pct');
      }
    }else{
      checkWrist(t);
      keys.push(...wristKeys,...wristOptions.filter(k=>Object.hasOwn(t,k)));
    }
  }
  if(t && (Object.hasOwn(t,'fast_stroke')||ratioKeys.some(k=>Object.hasOwn(t,k)))){
    if(t.fast_stroke!==true||legacy||pkg.wrist!==2||!maneuverTrial(pkg.trial_id)||t.maneuver!==true||t.log_enabled!==true)
      throw Error('快拍慢回仅可为 true，限 V3 展腕锁航任务，须开启机动优先和运动日志');
    for(const key of ratioKeys){
      const [name,min,max]=fastRatios[key];
      if(!validRatio(key,t[key]))throw Error('快拍慢回的'+name+'须为 '+min.toFixed(2)+' 至 '+max.toFixed(2)+' 的数值');
    }
    keys.push('fast_stroke',...ratioKeys);
  }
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
    const wide=c5&&(key==='a_deg'||key==='b_deg');
    const lower=wide?30:coord&&key==='forward_pct'?0:min;
    if(!Number.isFinite(value)||value<lower||value>(wide?54.9:max)||Math.abs(value/step-Math.round(value/step))>1e-6)
      throw Error(name+' 超出范围或精度不符');
  }
  if(t.start_hz<t.min_hz||t.start_hz>t.max_hz)throw Error('起拍频率需在上下限之间');
  if(c5)return pkg;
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
    t.w480_delay_s===pkg.water_task.w480_delay_s &&
    (!pkg.water_task.wrist_grasp||(t.b_deg===40&&t.grasp_c4_beta_pct===pkg.water_task.grasp_c4_beta_pct&&graspTaskKeys.every(k=>t[k]===pkg.water_task[k]))) &&
    (!pkg.water_task.wrist_assist||(t.b_deg===40&&wristTaskKeys.every(k=>t[k]===pkg.water_task[k]))) &&
    (!pkg.water_task.fast_stroke||ratioKeys.every(k=>validRatio(k,t[k]))) &&
    Object.entries(pkg.water_task).every(([k,v])=>Array.isArray(v)?
      Array.isArray(t[k])&&t[k].length===v.length&&v.every((x,i)=>t[k][i]===x):typeof v==='number'?
      Number.isFinite(t[k])&&Math.abs(t[k]-v)<=Math.abs(v)*1e-6:t[k]===v);
}
