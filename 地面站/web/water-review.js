import {readExport,runTimes} from './yaw-registration.js';
import {archive} from './fin-mapping.js';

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
const waterTrials=[10,11,12,13,14,15,16];
const headingTrial=trial=>trial===13||trial===15||trial===16;
export const coordMap='r66-coord-v1';
const networkMap='r66-pilot9-adaptive-v1';
export const c4Id='r66-c4-972-v1',c4Sha='538f9881866de7aa505bc2a99e50656cf301d54ebe8b8d4d997119855659923a';
export const c5Id='r66-c5-w480-v1';
export const c5Sha='7b30c96cc8a4b70b903be896d18f61a30f8cab3ec557ba26a0d8c709ade13ae4';
export const c5Proof='f13b7850c5d52d972e074542802d5071493c9c4df9636436d8d2ca9fa89595c9';
const oldC5Id='r66-c5-open-v1';
const oldC5Sha='f52843d8a2647c0b9de1bb971bb54b4fe2bdc68ef5d57c7719dbffe866183c0b';
const oldC5Proof='66afb371c70f1b1bd3d3f8984f339ac6ac2874ede5d429c21d80890f94293af7';
const isC5=model=>model===c5Id||model===oldC5Id;
const networkSha='016f844238b2fe0c7b393323f39b26a0d0545ba19c63527aeda175a86af11a9d';
export const maneuverId='r66-maneuver-v1';
export const fastStrokeId='r66-fast-v1';
const maneuverProvider='r66-zkr-v1',maneuverSource='bare_zkr_shape';
const pairedSha='f79804d470859a323b80af253c48483efabef12671f6be07748f63c410d1624f';
const maneuverEq=6;
export const maneuverTrial=id=>id===15||id===16;
export const maneuverFlags={maneuver:1<<25,turn:1<<26,brake:1<<27,boost:1<<28,depth_priority:1<<29,reverse_fallback:1<<30};
const maneuverMask=Object.values(maneuverFlags).reduce((mask,bit)=>mask|bit,0);
export const forwardTrial=run=>run?.trial===11||(run?.trial===16&&run.task?.forward_pct>0);
// Historical 1.2 fixed preset; 1.4 reports a control scale and no fitted gain.
const fixedGain=7.4*.75*1.9222938;
// 1.2 fixed preset only. 1.3 reused bits 20/21 for pitch/course.
export const waterWarning={depth:262144,heave:524288,course:1048576,weak:2097152,roll:4194304,pitch:8388608,rate:16777216};
const warningMask=Object.values(waterWarning).reduce((a,b)=>a|b,0);
export function probeReason(reason,mask,trial,pitchOnly=false){
  if(reason!==11&&reason!==12)return reasons[reason]||'状态异常';
  if(!Number.isInteger(mask)||mask<1||mask>(trial===14?63:31))return '基线或支撑不稳，缺少有效分项';
  const items=[trial===14?'单拍漂转 >3°/s':'两拍平均漂转 >3°/s','前两拍差 >3°/s','深差 >4 cm',
    pitchOnly?'俯仰 >15°':'倾角 >15°','升沉速度 >5 cm/s','拍频跨度 >0.15 Hz'];
  return items.filter((_,i)=>mask&(1<<i)).join('、');
}
export const clearance='c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550';
export const taskProof='23b5c808f1fbfc2dd1dbc26a7644c92ed38611e980f1599464b7b4aada21cc4f';
export const waterAmplitude=(wrist,id,online=false)=>online&&wrist===2&&[10,15,16].includes(id)?45:
  wrists[wrist]?(wrist===1?45:35)-([12,13,14,15].includes(id)?1.25:0):null;
const prior='r66-cfd-1213-4b3dc31a986b';
const effort='r66-effort-v1';
const cfdProvider='r66-cfd-first-v1';
const cfdSource='cfd_bare_plus_delta';
const cfdData='r66-cfd-first-v1-20261220';
const cfdDataSha='b8686aed78a16aafb4f59f88e4b4593975124348129ff16b2d7beed2ca74c9ba';
const cfdReference='geometric_center_v1';
const cfdReferenceSha='bc0776bfa7cc9f8187e1ddb3b5a8b1ba69b5c9920017d4b7ff29164b02f87797';
const cfdGeometrySha='33e2c9e6ab75e413e0b53c8639a290e1cf97c801626fe0d74da8fe1ddde315c6';
const cfdMotionSha='8d1ca8bc4c0b8886d01cc0d9880ea1bc9137d085fa02e42b7e276484642f0443';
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
  if(['motion_envelope','water_setup','water_task','water_route','water_grasp_lead','water_timing','water_wrist','water_grasp','water_contact','water_grasp_lift','water_folded','water_network',
      'coord_model','coord_data','coord_reference','coord_assets','maneuver_cfd'].includes(action)){
    // readExport maps pairs to an object, so check the original text for shadowed values.
    const pairs=matches[0].detail.split(' ').filter(Boolean).map(k=>k.split('='));
    check(pairs.every(p=>p.length===2&&p[0]&&p[1])&&new Set(pairs.map(p=>p[0])).size===pairs.length,
      '事件字段重复或格式不符：'+action);
  }
  return matches[0].fields;
}

const taskMap=task=>task?.network?networkMap:task?.maneuver?task.strategy:task?.model?coordMap:task?.online?effort:prior;

import {checkRoute} from './water-route.js';

function networkSettings(run,map){
  if(map!==networkMap){
    check(!run.events.some(e=>['water_network','water_grasp'].includes(e.action)),'网络或抓取事件与控制器不符');
    return null;
  }
  const n=event(run,'water_network');
  const c5=isC5(n.model),wide=n.model===c5Id;
  check(n.session===String(run.id)&&(c5||n.model===c4Id?
    Object.keys(n).length===4&&n.sha===(n.model===c4Id?c4Sha:wide?c5Sha:oldC5Sha)&&/^(0|[1-9]\d?|100)$/.test(n.beta):
    Object.keys(n).length===3&&n.model==='sq35-nine-v1'&&n.sha===networkSha),
    '九参数网络会话、模型或哈希不符');
  check(!run.events.some(e=>['coord_model','coord_data','coord_reference','coord_assets','maneuver_cfd','timing_cfd'].includes(e.action)),
    '九参数网络与旧模型事件冲突');
  return {controller:map,model:n.model,sha:n.sha,...(c5||n.model===c4Id?{beta_pct:Number(n.beta)}:{})};
}

function taskSettings(run,envelope,trial,wrist,version){
  const coord=trial===16;
  const network=networkSettings(run,envelope.map);
  const c5=isC5(network?.model);
  const setup=run.events.some(e=>e.action==='water_setup')?event(run,'water_setup'):null;
  const maneuver=setup?.maneuver==='1';
  const fast=setup?.strategy===fastStrokeId;
  const timing=fast?event(run,'water_timing'):null;
  check(timing?(network?timing.timing==='pilot9-rate-v1'&&timing.session===String(run.id)&&Object.keys(timing).length===4:
    timing.timing==='phase-v1'&&timing.us_per_60==='66000')&&
    inRange(Number(timing.stroke_ratio),1,2)&&inRange(Number(timing.lift_ratio),1,1.8):
    !run.events.some(e=>e.action==='water_timing'),'快拍时序或倍率不符');
  check(maneuver?maneuverTrial(trial)&&(network||envelope.map===setup.strategy)&&
    (fast?wrist===2&&setup.log==='1':setup.strategy===maneuverId):
    [undefined,'0'].includes(setup?.maneuver)&&setup?.strategy===undefined&&![maneuverId,fastStrokeId].includes(envelope.map)&&
      !run.events.some(e=>e.action==='maneuver_cfd'),
    '机动标记、策略或任务类型不符');
  const online=!!network||maneuver||envelope.map===(coord?coordMap:effort);
  if(!maneuver&&!coord)check(!run.events.some(e=>e.action==='coord_model'),'任务与模型来源不符');
  if(!network&&!maneuver&&!coord&&[undefined,'0'].includes(envelope.task)&&!run.events.some(e=>e.action==='water_task'))return null;
  let model;
  if(!network&&(coord||maneuver)){
    model=event(run,'coord_model');
    const valid='协同模型来源、数据集或腕态不符';
    check(online&&model.ref===archive.model_reference_sha256&&inRange(Number(model.sz),.01,10),valid);
    if(maneuver||model.provider===cfdProvider){
      const data=event(run,'coord_data'),ref=event(run,'coord_reference'),assets=event(run,'coord_assets');
      check((maneuver?model.provider===maneuverProvider&&model.source===maneuverSource:model.source===cfdSource)&&
        data.data===cfdData&&data.data_sha===cfdDataSha&&
        ref.cfd_ref===cfdReference&&ref.cfd_ref_sha===cfdReferenceSha&&
        assets.geometry===cfdGeometrySha&&assets.motion===cfdMotionSha,valid);
      model={...model,data:data.data,data_sha:data.data_sha,cfd_ref:ref.cfd_ref,cfd_ref_sha:ref.cfd_ref_sha,
        geometry:assets.geometry,motion:assets.motion};
      if(maneuver){
        const paired=event(run,'maneuver_cfd');
        check(Object.keys(paired).length===2&&paired.session===String(run.id)&&paired.paired_sha===pairedSha,
          '机动配对 CFD 会话或哈希不符');
        model.paired_sha=paired.paired_sha;
      }
    }else check(model.provider==='r66-bench-prior-v1'&&model.source===(wrist===1?'bare':'open8mm')&&
      !run.events.some(e=>['coord_data','coord_reference','coord_assets'].includes(e.action)),valid);
  }
  if(online||setup?.proof!==undefined){
    const proof=network?.model===oldC5Id?oldC5Proof:c5?c5Proof:taskProof;
    check(online&&setup?.proof===proof&&Number(setup.plan)>0&&
      event(run,'motion_load').adapt==='1','在线任务包络、配平模式或任务号不符');
  }
  check(version===protocol&&envelope.task==='1'&&[10,11,15,16].includes(trial)&&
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
  let wristTask,route;
  if(run.events.some(e=>e.action==='water_route')){
    const raw=event(run,'water_route'),kind=Number(raw.kind),n=kind===1?4:1;
    check(coord&&network?.model===c5Id&&raw.session===String(run.id)&&Object.keys(raw).length===4,'组合运动会话或网络不符');
    const series=s=>{
      const p=s?.split('/');
      check(p?.length===4&&p.every((x,i)=>/^-?\d+$/.test(x)&&(i<n||x==='0')),'航段记录不完整');
      return p.slice(0,n).map(Number);
    };
    route={route_kind:kind,route_cm:series(raw.cm),route_yaw:series(raw.yaw)};
    checkRoute({...route,forward_pct});
    check((kind===1)===run.events.some(e=>e.action==='water_wrist'),'组合运动腕部配置不符');
  }
  if(run.events.some(e=>e.action==='water_wrist')){
    const w=event(run,'water_wrist');
    const hz=Number(w.hz),close=Number(w.close),hold=Number(w.hold),amp=Number(w.amp);
    check(/^(?:[0-9]|1[0-5])$/.test(w.delay_s??'0'),'腕部启动不应期不符');
    const level=w.aggression??'50';
    check(['0','1'].includes(w.variable??'0'),'无级收腕标记不符');
    check(/^(?:100|[1-9]?[0-9])$/.test(level),'腕部介入激进度不符');
    check(coord&&online&&!maneuver&&wrist===2&&(route?Number(w.target_m)===route.route_cm[0]/100:forward_pct===0&&Number(w.target_m)===.20)&&
      w.session===String(run.id)&&inRange(hz,.2,1.5)&&[close,hold,amp].every(Number.isInteger)&&
      inRange(close,10,70)&&inRange(hold,0,30)&&close+hold<=90&&inRange(amp,1,100)&&
      ['0','1'].includes(w.reverse),'腕部步态、会话或定深目标不符');
    wristTask={wrist_assist:true,wrist_delay_s:Number(w.delay_s??0),wrist_hz:hz,wrist_close_pct:close,wrist_hold_pct:hold,
      wrist_amp_pct:amp,wrist_reverse:w.reverse==='1',wrist_aggression:Number(level),wrist_variable:w.variable==='1'};
    if(network?.model===c5Id){
      check(hz<=1&&close===32&&hold===10&&amp===100&&w.reverse==='0'&&inRange(Number(w.delay_s),1,15)&&w.variable==='1',
        'W480 整拍腕部参数不符');
      wristTask.w480_wrist_hz=hz;
      wristTask.w480_delay_s=Number(w.delay_s);
    }
  }
  if(run.events.some(e=>e.action==='water_grasp')){
    const g=event(run,'water_grasp');
    const integer=(s,lo,hi)=>/^[1-9]\d*$/.test(s)&&inRange(Number(s),lo,hi);
    check(network&&coord&&wrist===2&&forward_pct===0&&b_deg===40&&!wristTask&&!maneuver&&
      Object.keys(g).length===6&&g.session===String(run.id)&&['0','1'].includes(g.reverse)&&['0','1'].includes(g.auto)&&
      integer(g.release_cm,10,100)&&integer(g.close_ms,1000,6000)&&integer(g.travel_cm,10,200),
      '抓取任务、腕向、会话或参数不符');
    wristTask={wrist_grasp:true,wrist_reverse:g.reverse==='1',grasp_release_cm:Number(g.release_cm),
      grasp_close_ms:Number(g.close_ms),grasp_travel_cm:Number(g.travel_cm),grasp_auto_release:g.auto==='1'};
  }
  if(run.events.some(e=>e.action==='water_grasp_lead')){
    const f=event(run,'water_grasp_lead'),lead=Number(f.lead_cm);
    check(wristTask?.grasp_auto_release&&f.session===String(run.id)&&Number.isInteger(lead)&&
      inRange(lead,1,10)&&wristTask.grasp_release_cm-lead>=5,'抓持上浮余量无效');
    wristTask.grasp_lead_cm=lead;
  }
  if(run.events.some(e=>e.action==='water_contact')){
    const c=event(run,'water_contact');
    check(wristTask?.wrist_grasp&&c.session===String(run.id)&&Object.keys(c).length===10,'接触判定会话不符');
    for(const k of ['min_cm', 'recent_ms', 'down_mm_s', 'stop_mm_s', 'dwell_ms', 'band_mm', 'drift_mm', 'break_mm_s', 'margin_cm']){
      check(/^[1-9]\d*$/.test(c[k]),'接触判定参数无效');
      wristTask['grasp_'+k]=Number(c[k]);
    }
  }
  if(network?.model===c4Id){
    check(wristTask?.wrist_grasp&&!wristTask.wrist_reverse&&setup.log==='1'&&a_deg===42&&min_hz===.2&&max_hz===1.5,'C4 抓取任务不符');
    wristTask.grasp_c4_beta_pct=network.beta_pct;
    network.folded=true;
  }
  if(run.events.some(e=>e.action==='water_folded')){
    const f=event(run,'water_folded');
    check(network?.model===c5Id&&wristTask?.w480_wrist_hz&&f.session===String(run.id)&&
      f.model===c4Id&&f.sha===c4Sha,'整拍收腕模型不符');
    network.folded=true;
  }
  if(run.events.some(e=>e.action==='water_grasp_lift')){
    const lift=event(run,'water_grasp_lift');
    check(wristTask?.wrist_grasp&&!wristTask.wrist_reverse&&!c5&&!network?.folded&&setup?.log==='1'&&
      wristTask.grasp_dwell_ms&&a_deg<=42&&Object.keys(lift).length===4&&lift.session===String(run.id)&&
      lift.model===c5Id&&lift.sha===c5Sha&&/^(0|[1-9]\d?|100)$/.test(lift.beta),'W480 抓取上浮模型或参数不符');
    wristTask.grasp_w480_beta_pct=Number(lift.beta);
    network.lift={model:lift.model,sha:lift.sha};
  }
  check(Number.isInteger(wait_ms)&&inRange(wait_ms,1000,60000)&&Number.isInteger(run_s)&&inRange(run_s,3,120)&&
    inRange(min_hz,network?0.2:0.8,1.5)&&inRange(start_hz,Math.max(.8,min_hz),max_hz)&&max_hz<=1.5&&
    (c5?wrist===2&&(!wristTask||wristTask.w480_wrist_hz)&&!maneuver&&!timing&&setup.log==='1'&&inRange(a_deg,30,54.9)&&inRange(b_deg,30,54.9):
    inRange(a_deg,trial===11?25:30,waterAmplitude(wrist,trial,online))&&inRange(b_deg,trial===11?20:coord&&forward_pct>0?30:40,40))&&
    depth_kp>0&&depth_kp<=3&&depth_ki<=1&&depth_kd<=4&&yaw_kp<=.2&&yaw_kd<=.15&&
    (![15,16].includes(trial)||yaw_kp>0)&&inRange(yaw_pct,1,100)&&
    (inRange(forward_pct,1,100)||(coord&&forward_pct===0)),'任务参数越界');
  if(route?.route_kind===1)check(network.folded,'缺失收腕模型');
  return {online,...route,...wristTask,...(network?{network}:{}),...(network?.model===c5Id?{stop_at_end:setup.end!=='manual'}:{}),
    ...(model?{model}:{}),...(maneuver?{maneuver,strategy:setup.strategy}:{}),
    ...(fast?{fast_stroke:true}:{}),...(timing?{stroke_ratio:Number(timing.stroke_ratio),lift_ratio:Number(timing.lift_ratio)}:{}),
    min_hz,start_hz,max_hz,a_deg,b_deg,depth_kp,depth_ki,depth_kd,yaw_kp,yaw_kd,yaw_pct,forward_pct,wait_ms,run_s};
}

function checkStroke(q,t,limit){
  const [hz,w,br,dw,ar,eq,rb,fb,a,,b,da]=q,e=.0001;
  for(const side of [-1,1]){
    const amp=a+side*da,base=1+Math.abs(w-side*dw);
    check(inRange(amp,30-e,t.a_deg+e)&&Math.abs(eq+side*rb)+amp<=limit+e&&
      Math.abs(fb)+b<=40+e,'逐侧整拍包络越界');
    const ratio=globalThis.UnifiedMotion.strokeRatio(q,w-side*dw,t.stroke_ratio);
    check(base<=1.45001&&2*Math.PI*hz*Math.max(amp,b)*base<=450.01&&
      2*Math.PI*hz*Math.max(amp*(base+2*Math.abs(ar)),b*(base+2*Math.abs(br)))*ratio<=
      (t.fast_stroke?900.01:450.01),'整拍指令角速度越界');
  }
}

function checkCoordFrame(r,t,limit){
  const [hz,w,br,,ar,eq,rb,fb,a,ap,b,da]=r.gait_parameters,e=.0001;
  check(near(hz,r.frequency_hz)&&inRange(hz,t.min_hz-e,t.max_hz+e)&&inRange(ap,-45-e,-15+e)&&
    Math.abs(w)<=.30+e&&Math.max(Math.abs(ar),Math.abs(br))<=(t.fast_stroke?.4:.06)+e&&Math.abs(rb)<=4+e&&
    Math.abs(fb)<=3+e&&Math.abs(da)<=2+e&&inRange(b,30-e,t.b_deg+e),'协同步态超出本轮参数域');
  checkStroke(r.gait_parameters,t,limit);
  if(t.forward_pct===0)check(rb===0&&fb===0&&da===0&&b===40&&
    (t.maneuver||near(a,Math.min(t.a_deg,limit-Math.abs(eq)))),
    '零推进协同悬停族不符');
}

function checkAllocation(r,t,trial){
  const p=r.predicted_wrench,g=r.target_wrench,d=r.allocation_residual;
  check([[p,6],[g,5],[d,5],[r.rpy_deg,3],[r.adaptive_parameters,5]].every(([v,n])=>
    Array.isArray(v)&&v.length===n&&v.every(Number.isFinite))&&inRange(r.adaptive_parameters[3],.79999,1.20001)&&
    Number.isInteger(r.allocation_evaluations)&&inRange(r.allocation_evaluations,1,47)&&
    (r.allocation_flags&16385)===16385,'协同模型、求解次数或先验标记无效');
  const eq=r.gait_parameters[5];
  if(t.maneuver){
    check(near(r.yaw_channel_command,g[3],.00001)&&Math.abs(g[3])<=t.yaw_pct/100+.00001,
      '机动航向指令与目标或限幅不符');
    if(trial===15||t.forward_pct===0)check(r.forward_request_n===0&&r.forward_fraction===0,'无推进任务携带推进请求');
  }
  // Body-frame force is a model prior; only its upward projection receives the effort scale.
  const roll=r.rpy_deg[0]*Math.PI/180,pitch=r.rpy_deg[1]*Math.PI/180;
  const yz=p[1]*Math.sin(roll)+p[2]*Math.cos(roll);
  const y=[p[3],p[4],Number(t.model.sz)*(-p[0]*Math.sin(pitch)+yz*Math.cos(pitch)),
    eq/(t.maneuver?maneuverEq:3.75),p[0]*Math.cos(pitch)+yz*Math.sin(pitch)];
  check(inRange(r.forward_fraction,0,1)&&Number.isFinite(r.forward_request_n)&&r.forward_request_n>=0&&
    near(g[4],r.forward_request_n*r.forward_fraction,.00001)&&
    y.every((v,i)=>near(g[i]-v,d[i],.00002)),'协同目标、预测与残差不一致');
}

const unit=x=>Math.min(1,Math.max(0,x));
function maneuverDw(hz,w,eq){
  const boost=unit((Math.abs(eq)-3.75)/2.25)*unit((hz-1.25)*4)*.06;
  return -.02*eq-Math.sign(eq)*Math.max(0,boost-Math.abs(w));
}

function checkNetworkFrame(r,t,limit){
  // The V1 controller reuses the twelve log slots, not the EQ/DW gait convention.
  const [f,vr0,vrPi,vl0,vlPi,d,minusC,pad,a,phase,b,da]=r.gait_parameters,e=.00001;
  check(inRange(f,t.min_hz-e,t.max_hz+e)&&near(r.frequency_hz,f,e)&&
    [vr0,vrPi,vl0,vlPi].every(v=>v>0)&&pad===0&&phase===-30&&da===0&&
    Math.abs(a)<=t.a_deg+e&&inRange(b,0,t.b_deg+e)&&Math.abs(a)+Math.abs(minusC)+Math.abs(d)<=limit+e,
    '九参数网络拍频、步态或逐侧包络越界');
  const p=r.predicted_wrench,g=r.target_wrench,residual=r.allocation_residual;
  check([[p,6],[g,5],[residual,5],[r.rpy_deg,3],[r.adaptive_parameters,5]].every(([v,n])=>
    Array.isArray(v)&&v.length===n&&v.every(Number.isFinite))&&
    r.allocation_evaluations===1&&(r.allocation_flags&1)===1,'九参数网络记录、求值次数或外推标记无效');
  // Logged wrench: Fx,0,Fz,0,0,Mz. Target and residual: 0,0,Fz,Mz,Fx (N, Nm).
  check(g[0]===0&&g[1]===0&&p[1]===0&&p[3]===0&&p[4]===0&&
    [0,0,p[2],p[5],p[0]].every((v,i)=>near(g[i]-v,residual[i],.00002)),
    '九参数网络目标、预测与残差不一致');
}

function checkEnvelope(rows,run,trial,wrist,version,task){
  const fixedPreset=!task?.network&&trial===15&&Number(event(run,'motion_envelope').lag)===.4;
  const map=event(run,'motion_mapping'),center=map.center?.split('/').map(Number);
  check(map.ch==='1/0/4/3'&&map.dir==='-1/-1/-1/-1'&&map.span==='1000/1000/1000/1000'&&
    Number(map.flap)===120&&center?.length===5&&[0,1,3,4].every(i=>center[i]===1500),'通道标定不符');
  const movingWrist=task?.wrist_assist||task?.wrist_grasp;
  const c5=isC5(task?.network?.model);
  const limit=c5?54.9:movingWrist?42:wrist===1?47.5:task?.online&&trial!==11?46:37.5,s2=rows[0].pwm_us?.[2];
  check(c5?s2===500:s2===null||Number.isInteger(s2)&&inRange(s2,500,2500),'S2 脉宽无效');
  for(const [i,r] of rows.entries()){
    const u=r.pwm_us,q=r.gait_parameters,prev=rows[i-1];
    check(r.water_id===trial&&r.water_wrist===wrist&&r.revision===rows[0].revision&&
      r.controller_id===3&&r.bench_force_frame===true&&r.identification_mode===0,'腕态、动作或修订中途变化');
    check(Number.isInteger(r.flags)&&(r.flags&87)===71,'传感器、运动或保护状态异常');
    check(!prev||(r.seq===prev.seq+1&&inRange(r.uptime_ms-prev.uptime_ms,1,35)&&r.control_ticks>prev.control_ticks),
      '采样间断或控制时钟停滞');
    if(task?.network?.folded){
      check((r.allocation_flags>>>31)===Number(u?.[2]!==500),'C4 腕态与 S2 指令不符');
    }else if(r.allocation_flags>>>31)
      check(task?.network?.lift&&u?.[2]===2500,'W480 抓取上浮缺少网络绑定或闭合指令');
    if(task?.route_kind){
      const z=scalar(r.depth_target_m);
      check(task.route_cm.some(cm=>near(z,cm/100)),'航段目标深度不符');
    }
    if(task?.wrist_grasp){
      check(Number.isInteger(u?.[2])&&inRange(u[2],500,2500),'抓取 S2 脉宽无效');
    }else if(task?.wrist_assist){
      const stroke=task.wrist_reverse?2500-u?.[2]:u?.[2]-500;
      check(Number.isInteger(u?.[2])&&inRange(stroke,0,20*task.wrist_amp_pct)&&(task.route_kind||near(scalar(r.depth_target_m),.20)),
        '腕部定位脉宽或目标深度不符');
    }
    const sweep=task?.w480_wrist_hz&&u?.[2]!==500;
    check(u?.length===5&&(movingWrist||u[2]===s2)&&[1,0,4,3].every((j,k)=>Number.isInteger(u[j])&&
      (task?.network?.folded?Math.abs(1500-u[j])<=(k%2?1000:833):c5&&!sweep?Math.abs(1500-u[j])<=(k%2?915:610):
      Math.abs(1500-u[j])*(k%2?.06:.09)<=(k%2?40:sweep?42:limit)+.05)),'PWM 超出腕态范围或 S2 变化');
    check(q?.length===12&&q.every(Number.isFinite)&&Number.isInteger(r.control_ticks),'步态记录不完整');
    if(!i&&r.control_ticks===0){
      check(scalar(r.ramp)===0&&[1,0,4,3].every(j=>u[j]===1500),'起始帧不在中位');
      continue;
    }
    const course=trial===11||trial===15||(trial===13&&withYawGuard.includes(version))?30:60;
    const normal=[10,11,15,16].includes(trial);
    const valid=(v,limit)=>normal?Number.isFinite(scalar(v)):inRange(scalar(v),-limit,limit);
    check(Number.isFinite(scalar(r.depth_integral_force_n))&&valid(r.depth_error_m,.08001)&&
      inRange(scalar(r.yaw_error_deg),normal?-180:-course,normal?180:course)&&valid(r.depth_rate_mps,.10001)&&
      Number.isInteger(r.allocation_flags)&&r.allocation_flags>=0,'深度、航向或限幅记录异常');
    if(trial===15||trial===16)check(r.rpy_deg?.length===3&&r.rpy_deg.every(Number.isFinite)&&
      Math.abs(r.rpy_deg[0])<=180&&Math.abs(r.rpy_deg[1])<=90&&(!fixedPreset||Math.abs(r.rpy_deg[1])<20),
      '倾角记录异常或达到历史俯仰保护阈值');
    if(task?.network){
      if(task.network.folded)checkNetworkFrame(r,{...task,a_deg:75,b_deg:60},75);
      else checkNetworkFrame(r,task,sweep?42:limit);
      if(sweep&&!task.network.folded)check(q[10]<=40.00001,'收展期间 Flap 越界');
      if(task.wrist_grasp){
        check(inRange(r.target_wrench[2],-.32001,(r.allocation_flags>>>31) ? .48001 : .32001),'抓取竖推请求越界');
        const target=scalar(r.depth_target_m);
        check(Number.isFinite(target)&&Number.isFinite(scalar(r.depth_m))&&near(scalar(r.depth_m)-target,scalar(r.depth_error_m)),
          '抓取目标深度或深差记录异常');
      }
      continue;
    }
    const hz=r.frequency_hz,warp=trial!==11?0:-.2+(wrist===1?.14*Math.min(1,Math.max(0,(hz-1.3)/.2)):0);
    const maneuver=task?.maneuver===true;
    check(maneuver?(r.allocation_flags&maneuverFlags.maneuver)!==0:!(r.allocation_flags&maneuverMask),
      '机动分配标记与任务不一致');
    const maxEq=[12,13,15,16].includes(trial)?(maneuver?maneuverEq:3.75)*(task?.yaw_pct??100)/100+.00001:0;
    const dw=maneuver?maneuverDw(q[0],q[1],q[5]):-.02*q[5];
    check(near(q[3],dw,1e-5)&&Math.abs(q[5])<=maxEq,'EQ 与 DW 组合不符');
    if(maneuver){
      const cruise=trial===16&&task.forward_pct>0;
      check(q[9]===-30&&[6,7,11].every(j=>q[j]===0)&&q[2]===q[4]&&
        (task.fast_stroke?inRange(2*q[2],0,task.lift_ratio-1+.00001)&&
          2*q[2]+Math.abs(q[1])+Math.abs(q[3])<=.90001:q[2]===0)&&
        (cruise?inRange(q[1],-.30001,0):q[1]===0&&q[10]===40),'机动步态不属于 Z/K/R 族');
    }
    if(trial===16||maneuver){
      checkCoordFrame(r,task,limit);
      checkAllocation(r,task,trial);
    }else{
      const amplitude=task?.online?Math.min(task.a_deg,limit-Math.abs(q[5])):task?.a_deg??waterAmplitude(wrist,trial);
      check(inRange(hz,(task?.min_hz??.8)-.00001,(task?.max_hz??1.5)+.00001)&&near(q[0],hz)&&
        near(q[1],warp*(task?.forward_pct??100)/100)&&near(q[8],amplitude)&&
        q[9]===-30&&near(q[10],task?.b_deg??40)&&[2,4,6,7,11].every(j=>q[j]===0),'拍频或步态超出本次指令域');
    }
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
      (task?.wrist_grasp||task?.route_kind||near(ref,scalar(tail[0].depth_target_m)))&&near(d-ref,scalar(r.depth_error_m));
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

function depthSlope(t,z){
  const tc=mean(t),zc=mean(z);
  return 1000*mean(t.map((x,i)=>(x-tc)*(z[i]-zc)))/mean(t.map(x=>(x-tc)**2));
}

function pressureSlope(rows,fromMs){
  if(rows.some(r=>r.flags&128))return null;
  const samples=rows.filter(r=>r.uptime_ms-scalar(r.depth_sample_age_ms)>=fromMs);
  const pressure=pressureTrace(samples);
  if(!pressure || pressure.distinct<8 || pressure.max_gap_ms>250)return null;
  const points=new Map(samples.map(r=>[r.uptime_ms-scalar(r.depth_sample_age_ms),100*scalar(r.depth_m)]));
  return depthSlope([...points.keys()],[...points.values()]);
}

// Window times refer to the board's actual start, not placement or the first
// remaining frame in a wrapped buffer. Never use the window as a verdict.
export function reviewWindow(session,from_s,to_s){
  const starts=session.events.filter(e=>e.action==='state'&&e.fields.reason==='pool_trial_running');
  check(starts.length===1&&Number.isSafeInteger(starts[0].uptime_ms),'缺少唯一的起拍时间');
  check(Number.isFinite(from_s)&&Number.isFinite(to_s)&&from_s>=0&&to_s>from_s,'请核对区间起止时间');
  const start=starts[0].uptime_ms,from=start+from_s*1000,to=start+to_s*1000;
  const rows=session.samples.filter(r=>r.uptime_ms>=from&&r.uptime_ms<to);
  check(rows.length>1&&rows[0].uptime_ms-from<=40&&to-rows.at(-1).uptime_ms<=40&&
    rows.every((r,i)=>!i||r.seq===rows[i-1].seq+1&&inRange(r.uptime_ms-rows[i-1].uptime_ms,1,40)),
    '该区间没有连续的运动记录');
  const hz=rows.map(r=>r.frequency_hz);
  const angle=i=>rows.every(r=>Number.isFinite(r.rpy_deg?.[i]))?peak(rows.map(r=>r.rpy_deg[i])):null;
  const amplitude=rows.map(r=>r.gait_parameters?.[8]);
  // Four fin channels only. Pack voltage is not individual servo bus voltage.
  const watts=rows.map(r=>{
    const v=scalar(r.voltage_v),a=[0,1,3,4].map(i=>r.current_a?.[i]);
    return Number.isFinite(v)&&v>0&&a.every(Number.isFinite)?v*a.reduce((x,y)=>x+y,0):null;
  });
  const duration=rows.at(-1).uptime_ms-rows[0].uptime_ms;
  const power=watts.every(Number.isFinite)?watts.slice(1).reduce((sum,w,i)=>
    sum+(watts[i]+w)*.5*(rows[i+1].uptime_ms-rows[i].uptime_ms),0)/duration:null;
  return {from_s,to_s,frames:rows.length,range_hz:hz.every(Number.isFinite)?[Math.min(...hz),Math.max(...hz)]:null,
    mean_a_deg:amplitude.every(Number.isFinite)?mean(amplitude):null,estimated_fin_power_w:power,
    roll_peak_deg:angle(0),pitch_peak_deg:angle(1),depth_slope_cm_s:pressureSlope(rows,from)};
}

// Descriptive only, also for interrupted sessions. Do not bridge sample gaps
// or turn repeated logger snapshots into new pressure measurements.
function observations(rows,maxHz){
  let start=0,best=null,wraps=0,step=null;
  for(let i=0;i<rows.length;i++){
    const r=rows[i],prev=rows[i-1];
    const adjacent=prev && r.seq===prev.seq+1 && inRange(r.uptime_ms-prev.uptime_ms,1,40);
    if(adjacent && [r.rpy_deg?.[2],prev.rpy_deg?.[2],scalar(r.yaw_error_deg),scalar(prev.yaw_error_deg)].every(Number.isFinite)
       && Math.abs(r.rpy_deg[2]-prev.rpy_deg[2])>180){
      wraps++;
      step=Math.max(step??0,Math.abs(scalar(r.yaw_error_deg)-scalar(prev.yaw_error_deg)));
    }
    if(!adjacent)start=i;
    if(maxHz===null || !near(r.frequency_hz,maxHz,.001) || (r.flags&128)){start=i+1;continue;}
    const ms=r.uptime_ms-rows[start].uptime_ms;
    if(ms>=1000 && (!best || ms>best.ms))best={start,end:i,ms};
  }
  const slope=best?pressureSlope(rows.slice(best.start,best.end+1),rows[best.start].uptime_ms):null;
  const yaw=rows.map(r=>scalar(r.yaw_error_deg)).filter(Number.isFinite);
  const last=scalar(rows.at(-1).yaw_error_deg);
  return {frames:rows.length,span_s:(rows.at(-1).uptime_ms-rows[0].uptime_ms)/1000,
    yaw_peak_deg:yaw.length?peak(yaw):null,last_yaw_error_deg:Number.isFinite(last)?last:null,
    yaw_wraps:wraps,max_wrap_error_step_deg:step,max_hz:maxHz,
    longest_at_max_s:best?best.ms/1000:null,depth_slope_at_max_cm_s:slope};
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
  const cap=r=>run.trial===16?150-run.weight_mn:
    run.task?.online?70*run.task.max_hz**2-run.weight_mn:marked(r)?Math.min(40,.5*run.weight_mn):40;
  const bottom=run.trial===16?20-run.weight_mn:run.task?.online?70*run.task.min_hz**2-run.weight_mn:-40;
  const trim=r=>1000*scalar(r.depth_integral_force_n);
  check(rows.every(r=>inRange(trim(r),bottom-.001,cap(r)+.001)),'配平超界');
  const hz=tail.map(r=>r.frequency_hz);
  const samples=new Map();
  for(const r of tail){
    const t=r.uptime_ms-scalar(r.depth_sample_age_ms);
    if(t>=run.center_ms-3000)samples.set(t,100*scalar(r.depth_error_m));
  }
  const t=[...samples.keys()],z=[...samples.values()];
  const rate=t.length>1?1000*(t.length-1)/(t.at(-1)-t[0]):0;
  const enough=t.length>=20&&rate>=8&&t.at(-1)-t[0]>=2500&&run.center_ms-t.at(-1)<=250;
  const slope=enough?depthSlope(t,z):null;
  const pitch=tail.map(r=>r.rpy_deg?.[1]);
  return {engaged:weak,activation_s:weak?(rows[first].uptime_ms-run.start_ms)/1000:null,
    recovery_frames:recovery.length,recovery_first_s:recovery.length?(recovery[0].uptime_ms-run.start_ms)/1000:null,
    relative_end:weak?Math.min(1,1-run.tail_trim_mn/run.weight_mn):null,
    top_hz:(run.task?.max_hz??1.5)-Math.max(...hz),bottom_hz:Math.min(...hz)-(run.task?.min_hz??.8),
    at_limit_pct:100*mean(tail.map(r=>Number(trim(r)>=cap(r)-.01||trim(r)<=bottom+.01))),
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
       envelope.map!==taskMap(task)||Number(config.rev)!==first.revision||Number(config.fmax)!==(task?.max_hz??1.5)||
       !waterTrials.includes(first.water_id)||!wrists[first.water_wrist])return null;
    extraBound(envelope,first.water_wrist,version);
    return depthTrace(checkEnvelope(run.samples,run,first.water_id,first.water_wrist,version,task),task);
  }catch{return null;}
}

function waterTimes(run,poolTrials,trial,task){
  const manual=task?.online&&event(run,'water_setup').end==='manual';
  let start,center=null,stop,reason;
  if(manual){
    const [first,last]=run.events.filter(e=>e.action==='state');
    start=first?.uptime_ms;stop=last?.uptime_ms;reason=last?.fields.reason;
    check(first?.result===0&&first.fields.reason==='pool_trial_running'&&
      first.fields.pwm==='1'&&first.fields.motion==='1'&&last?.result===0&&
      ['manual_control_stop','pool_trial_manual_stop'].includes(reason)&&
      last.fields.pwm==='0'&&last.fields.motion==='0'&&
      Number.isInteger(start)&&Number.isInteger(stop)&&stop>start,'运行或人工急停未确认');
  }else{
    [start,center,stop]=runTimes(run.events,'pool_trial_running');
    const nominal=task?task.run_s*1000:{10:16000,11:8000,13:18000,15:60000}[trial];
    check(near(stop-center,task?.w480_wrist_hz?2600:2300,60)&&(nominal?near(center-start,nominal,60):inRange(center-start,10800,19060)),
      '主动段或回中时长不符');
  }
  const edges=manual?[[2,start],[5,stop]]:[[2,start],[6,center],[3,stop]];
  let endEvent;
  for(const [state,t] of edges){
    const matches=poolTrials.filter(e=>Number(e.fields.trial)===trial&&Number(e.fields.state)===state&&
      e.result===0&&e.fields.depth_control==='1'&&near(e.uptime_ms,t,60)&&
      (state!==5||e.fields.reason===reason));
    check(matches.length===1,'缺少板端执行或停止事件');
    endEvent=matches[0];
  }
  if(manual)check(!poolTrials.some(e=>e!==endEvent&&e.uptime_ms>=start&&e.uptime_ms<=stop&&
    ['3','4','5','6'].includes(e.fields.state)),'主动段内存在冲突的停止事件');
  return {start,center,stop,manual:!!manual,reason,endEvent};
}

function analyze(run,poolTrials,version,confirmedStops){
  const samples=run.samples,initial=samples[0];
  const trial=initial.water_id,wrist=initial.water_wrist,revision=initial.revision;
  check(waterTrials.includes(trial)&&[1,2].includes(wrist)&&Number.isInteger(revision),'动作、腕态或修订缺失');
  const rejection=run.events.find(e=>e.action==='yaw_probe'&&e.fields.reason!=='0');
  if(rejection){
    const win=run.events.find(e=>e.action==='probe_window')?.fields;
    const stats=win?' · 均频 '+win.mean_hz+' Hz · 峰值深差 '+win.depth+' m · 基线 '+win.zero+' °/s':'';
    const reason=Number(rejection.fields.reason);
    throw Error('板端拒收：'+probeReason(reason,withRecovery.includes(version)?Number(win?.baseline_mask):null,trial,win?.pitch!==undefined)+stats);
  }
  const envelope=event(run,'motion_envelope'),config=event(run,'motion_config');
  const weight=Number(envelope.prior_mN);
  const task=taskSettings(run,envelope,trial,wrist,version);
  const pressureHz=[...withYawGuard,trim].includes(version)?Number(envelope.pressure_hz):null;
  if(pressureHz!==null)check([10,20,50].includes(pressureHz),'压力档位不符');
  check(Number(envelope.water)===trial&&Number(envelope.wrist)===wrist&&envelope.map===taskMap(task)&&
    Number.isInteger(weight)&&inRange(weight,task?20:60,task?150:95)&&Number(config.rev)===revision&&Number(config.fmax)===(task?.max_hz??1.5),
    '动作包络、先验或参数事件不符');
  const {start,center,stop,manual,reason,endEvent}=waterTimes(run,poolTrials,trial,task);
  const activeEnd=center??stop;
  const rows=checkEnvelope(samples,run,trial,wrist,version,task);
  check(rows.length&&near(rows[0].uptime_ms,start,40)&&inRange(activeEnd-rows.at(-1).uptime_ms,0,40),'运动样本首尾缺失');
  const tail=rows.filter(r=>r.uptime_ms>=activeEnd-3000);
  check(tail.length>=140&&tail[0].uptime_ms<=activeEnd-2965&&!tail.some(r=>r.flags&128),'末 3 秒缺帧或压力隔离');
  const trace=depthTrace(rows,task),recent=pressureTrace(tail);
  check(trace.pressure&&recent?.distinct>=12&&recent.max_gap_ms<=250&&
    tail.every(r=>(task?.wrist_grasp||task?.route_kind||near(scalar(r.depth_target_m),scalar(tail[0].depth_target_m)))&&
      near(scalar(r.depth_m)-scalar(r.depth_target_m),scalar(r.depth_error_m))),
    '压力时间戳或末 3 秒深差记录异常');
  const d=r=>100*r.depth_error_m[0],y=r=>r.yaw_error_deg[0],hz=rows.map(r=>r.frequency_hz);
  const out={session:run.id,trial,wrist,revision,task,pressure_hz:pressureHz,weight_mn:weight,w4_extra_um:extraBound(envelope,wrist,version),
    s2_us:initial.pwm_us[2]??0,start_ms:start,center_ms:center,stop_ms:stop,
    manual_stop:manual,active_ms:activeEnd-start,stop_reason:reason,
    frames:rows.length,range_hz:[Math.min(...hz),Math.max(...hz)],tail_hz:mean(tail.map(r=>r.frequency_hz)),
    depth_peak_cm:peak(rows.map(d)),depth_tail_cm:rms(tail.map(d)),yaw_peak_deg:peak(rows.map(y)),yaw_tail_deg:rms(tail.map(y)),
    heave_peak_cm_s:100*peak(rows.map(r=>scalar(r.depth_rate_mps))),
    excursion_frames:rows.filter(r=>r.allocation_flags&warningMask).length,
    clipped_frames:rows.filter(r=>r.allocation_flags&128).length,
    isolated_frames:rows.filter(r=>r.flags&128).length,force_limited_pct:100*mean(rows.map(r=>Number(!!(r.allocation_flags&1024)))),
    tail_trim_mn:scalar(rows.at(-1).depth_integral_force_n)*1000,depth_trace:trace};
  if(task?.wrist_assist||task?.wrist_grasp){
    const s2=rows.map(r=>r.pwm_us[2]);
    out.wrist_range_us=[Math.min(...s2),Math.max(...s2)];
    if(task.wrist_grasp){
      const targets=rows.map(r=>100*scalar(r.depth_target_m));
      out.grasp={...(task.network?.folded?{c4_folded_frames:rows.filter(r=>r.allocation_flags>>>31).length}:{}),...(task.network?.lift?{w480_frames:rows.filter(r=>r.allocation_flags>>>31).length}:{}),
        target_range_cm:[Math.min(...targets),Math.max(...targets)],last_target_cm:targets.at(-1),
        last_depth_cm:100*scalar(rows.at(-1).depth_m),last_s2_us:s2.at(-1)};
    }else{
      const entry=rows.find(r=>Math.abs(d(r))<=2);
      out.wrist_entry_s=entry?(entry.uptime_ms-start)/1000:null;
    }
  }
  const setup=run.events.find(e=>e.action==='water_setup')?.fields;
  if(setup){
    check(setup.log==='1'&&Number(setup.prior_mN)===weight&&Number.isInteger(Number(setup.ballast_g))&&
      inRange(Number(setup.ballast_g),-1,5000),'任务配重或日志模式不符');
    out.ballast_g=setup.ballast_g==='-1'?null:Number(setup.ballast_g);
    out.plan_id=Number(setup.plan);
    if(task?.online){
      const a=rows.map(r=>r.gait_parameters[8]);
      out.online={proof:setup.proof,a_range_deg:[Math.min(...a),Math.max(...a)],
        balance_hz:task.network||task.model?null:Math.sqrt(Math.max(0,weight+out.tail_trim_mn)/70)};
    }
  }
  if(!task?.network&&withYawGuard.includes(version))out.support=supportTrace(rows,tail,out,version);
  if(task?.maneuver&&!task.network)out.maneuver=Object.fromEntries(Object.entries(maneuverFlags).map(([name,bit])=>
    [name+'_frames',rows.filter(r=>r.allocation_flags&bit).length]));
  const cycles=trial===14?6:version===legacy?8:10;
  if(trial===12||trial===14){
    if(withRecovery.includes(version))check(event(run,'probe_window').baseline_mask==='0','基线记录缺失或异常');
    out.probe=probeStats(run,trial,revision,cycles);
  }
  if(trial===12){
    checkExcitation(rows,start,center,run.id%2?-1:1,cycles);
  }
  if(task?.network||task?.model){
    const range=xs=>[Math.min(...xs),Math.max(...xs)];
    const metrics={peak_evaluations:Math.max(...rows.map(r=>r.allocation_evaluations)),
      b_range_deg:range(rows.map(r=>r.gait_parameters[10])),
      predicted_forward_mn:range(rows.map(r=>1000*(task.network?r.predicted_wrench[0]:r.target_wrench[4]-r.allocation_residual[4]))),
      tail_z_residual_mn:1000*rms(tail.map(r=>r.allocation_residual[2]))};
    if(task.network)out.network={...metrics,negative_a_frames:rows.filter(r=>r.gait_parameters[8]<0).length};
    else out.coord={source:task.model.source,provider:task.model.provider,...metrics};
  }
  if(task?.network&&headingTrial(trial)){
    out.lock={online:true,network:true,first_observed_s:(rows[0].uptime_ms-start)/1000};
  }else if(task?.online&&[15,16].includes(trial)){
    const last=rows.at(-1);
    check(envelope.source==='0'&&Number(envelope.anchor)===0&&Number(envelope.lag)===0&&
      rows.every((r,i)=>r.yaw_autotrim===true&&inRange(r.yaw_response_dps,12,18)&&
        inRange(r.yaw_bias_dps,-3,3)&&r.water_anchor_dps===0&&
        Number.isInteger(r.water_updates)&&Number.isInteger(r.yaw_trim_updates)&&
        r.water_updates>=(i?rows[i-1].water_updates:0)&&r.yaw_trim_updates>=(i?rows[i-1].yaw_trim_updates:0)&&
        (r.water_updates?near(r.water_gain_dps,r.yaw_response_dps):r.water_gain_dps===0&&r.yaw_response_dps===15)),
      '在线锁航状态或来源不符');
    out.lock={online:true,first_observed_s:(rows[0].uptime_ms-start)/1000,
      gain_dps:last.yaw_response_dps,updates:last.water_updates,bias_dps:last.yaw_bias_dps,
      trim_updates:last.yaw_trim_updates};
  }else if(headingTrial(trial)){
    const last=rows.at(-1),fixed=trial===15;
    const pd=fixed && (setup!==undefined || (envelope.lag==='0' && last.water_gain_dps===0));
    if(fixed){
      if(pd && !task)check(wrist===2&&weight===70&&out.w4_extra_um===680,'展腕固定预设不符');
      check(event(run,'motion_load').adapt==='0'&&envelope.source==='0'&&envelope.ref_hz==='0'&&
        envelope.anchor==='0'&&(pd?Number(envelope.lag)===0&&last.water_gain_dps===0:
          Number(envelope.lag)===.4&&near(last.water_gain_dps,fixedGain))&&
        samples.every(r=>r.water_anchor_dps===0&&r.water_updates===0&&r.water_gain_dps===last.water_gain_dps),
        '固定参数锁航的来源、增益或更新记录异常');
    }else check(inRange(last.water_anchor_dps,6,60)&&near(last.water_anchor_dps,Number(envelope.anchor),.01)&&
      rows.every((r,i)=>r.water_anchor_dps===last.water_anchor_dps&&inRange(r.water_gain_dps,6,60)&&
        Number.isInteger(r.water_updates)&&r.water_updates>=(i?rows[i-1].water_updates:0)),'锁航锚点或更新记录无效');
    const enabled=rows.findIndex(r=>r.yaw_response_dps!==undefined);
    const firstMs=rows[enabled]?.uptime_ms-start;
    check((pd?inRange(firstMs,0,60):fixed?inRange(firstMs,690,1060):inRange(firstMs,3440,7060))&&
      rows.slice(enabled).every(r=>inRange(r.yaw_response_dps,6,60)&&Number.isFinite(r.yaw_bias_dps)&&
        (fixed?typeof r.yaw_lost==='boolean':r.yaw_lost===false)),'没有连续有效的锁航反馈');
    if(fixed)check(rows.slice(enabled).every(r=>r.yaw_response_dps===(pd?15:last.water_gain_dps)&&
      r.yaw_bias_dps===0&&r.yaw_trim_updates===0&&r.yaw_autotrim===false&&(pd?inRange(scalar(r.ramp),0,1):scalar(r.ramp)===1)),
      '固定参数锁航出现变增益、偏置或自动修正');
    const refHz=Number(envelope.ref_hz);
    const gap=fixed?null:peak(rows.slice(enabled).map(r=>r.frequency_hz-refHz));
    if(version===protocol){
      check(rows.slice(0,enabled).every(r=>r.gait_parameters[5]===0),'接管前存在纠偏指令');
      if(!fixed&&out.support.engaged)check(firstMs>=3960,'开腕弱支撑锁航过早');
    }
    out.lock={fixed,scale_dps:pd?15:null,source_session:Number(envelope.source),ref_hz:refHz,lag_s:Number(envelope.lag),
      first_observed_s:firstMs/1000,peak_gap_hz:gap,
      anchor_dps:last.water_anchor_dps,gain_dps:last.water_gain_dps,
      bias_dps:last.yaw_bias_dps,updates:last.water_updates};
    if(fixed&&!pd)out.disturbance={
      roll_frames:rows.filter(r=>(r.allocation_flags&waterWarning.roll)||Math.abs(r.rpy_deg[0])>=20).length,
      roll_peak_deg:peak(rows.map(r=>r.rpy_deg[0])),pitch_peak_deg:peak(rows.map(r=>r.rpy_deg[1])),
      depth_frames:rows.filter(r=>(r.allocation_flags&waterWarning.depth)||Math.abs(d(r))>8.001).length,
      heave_frames:rows.filter(r=>(r.allocation_flags&waterWarning.heave)||Math.abs(scalar(r.depth_rate_mps))>.10001).length,
      heave_peak_cm_s:100*peak(rows.map(r=>scalar(r.depth_rate_mps))),
      course_frames:rows.filter(r=>(r.allocation_flags&waterWarning.course)||Math.abs(y(r))>30).length,
      recovery_warning_frames:rows.filter(r=>(r.allocation_flags&waterWarning.weak)||r.yaw_lost||r.yaw_cycle_state===5).length};
  }
  if(manual)confirmedStops.add(endEvent);
  return out;
}

function verifyLinks(r,previous,version){
  if([15,16].includes(r.trial)||(!r.probe?.paired_dps&&!r.lock))return;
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

// Use the synchronized sensor quaternion (w,x,y,z), not the mounted body angles.
// Keep the JSONL untouched, including missing and uncalibrated samples.
export function worldAcceleration(row){
  const q=row.attitude_quaternion_wxyz,a=row.accel_mps2,g=scalar(row.gravity_mps2);
  if(!row.imu_calibrated || !(Number.isFinite(g)&&g>0) ||
     !Array.isArray(q)||q.length!==4||!q.every(Number.isFinite)||Math.abs(Math.hypot(...q)-1)>.001 ||
     !Array.isArray(a)||a.length!==3||!a.every(Number.isFinite))return null;
  const [w,x,y,z]=q,[ax,ay,az]=a;
  const tx=2*(y*az-z*ay),ty=2*(z*ax-x*az),tz=2*(x*ay-y*ax);
  return [ax+w*tx+y*tz-z*ty,ay+w*ty+z*tx-x*tz,az+w*tz+x*ty-y*tx-g];
}

// A 50 Hz log can contain repeated snapshots of a single IMU conversion.
// Never interpret the old independent-INS field as a live acceleration.
function accelerationTrace(rows,source){
  let maxAge=null,ratePeak=null;
  let count=0,peakNorm=0,peakZ=0,last=0,saturation=0,previous;
  for(const r of rows){
    const current=r.imu_saturation_events;
    if(Number.isInteger(current)){
      if(current>=previous)saturation+=current-previous;
      previous=current;
    }
    const age=scalar(r.imu_age_ms);
    if(Number.isFinite(age))maxAge=Math.max(maxAge??0,age);
    if(Array.isArray(r.raw_gyro_dps)&&r.raw_gyro_dps.length===3&&r.raw_gyro_dps.every(Number.isFinite))
      ratePeak=Math.max(ratePeak??0,Math.hypot(...r.raw_gyro_dps));
    const a=source==='imu_accel_and_vqf_wxyz'?worldAcceleration(r):r.linear_accel_world_mps2;
    if(!(r.flags&4)||!r.imu_calibrated||!Number.isSafeInteger(r.imu_sensor_time_us)||
       r.imu_sensor_time_us<=last||!inRange(scalar(r.imu_age_ms),0,20)||
       !Array.isArray(a)||a.length!==3||!a.every(Number.isFinite))continue;
    last=r.imu_sensor_time_us;
    count++;
    peakNorm=Math.max(peakNorm,Math.hypot(...a));
    peakZ=Math.max(peakZ,Math.abs(a[2]));
  }
  const lastAge=scalar(rows.at(-1).imu_age_ms);
  return {distinct:count,frames:rows.length,max_age_ms:maxAge,last_age_ms:Number.isFinite(lastAge)?lastAge:null,
    rate_peak_dps:ratePeak,peak_mps2:count?peakNorm:null,
    vertical_peak_mps2:count?peakZ:null,saturation_increase:saturation};
}

export function readWaterLog(text){
  const {header:h,sessions,poolTrials}=readExport(text,{allowEmpty:true});
  check(Object.hasOwn(versions,h.water_protocol)&&h.water_clearance_sha256===clearance&&h.water_lift_prior===prior,
    '不是配套的 K4B、K4R、K4S、K4Y、K4T、K4G、K4 或 K3 运动日志，或净空校验不符');
  // Failure during placement has no new session ID and no corresponding samples.
  const interruptions=[],confirmedStops=new Set();
  const report={kind:'r66_water_review_v1',device_id:h.device_id,boot_id:h.boot_id,protocol:h.water_protocol,clearance_sha256:clearance,interruptions,
    sample_first:h.sample_first,sample_end:h.sample_end,sample_capacity_wrapped:h.sample_capacity_wrapped,
    fixture:h.device_id==='test',runs:[]};
  for(const run of [...sessions.values()].sort((a,b)=>a.id-b.id)){
    const first=run.samples.find(x=>x.water_id);
    const setup=run.events.find(e=>e.action==='water_setup')?.fields;
    if(!first && setup?.log==='0'){
      const env=event(run,'motion_envelope');
      const trial=Number(env.water),wrist=Number(env.wrist);
      const task=taskSettings(run,env,trial,wrist,h.water_protocol);
      report.runs.push({session:run.id,trial,wrist,task,frames:0,log_enabled:false,
        plan_id:Number(setup.plan),ballast_g:setup.ballast_g==='-1'?null:Number(setup.ballast_g),
        weight_mn:Number(setup.prior_mN),stop_reason:run.events.find(e=>e.action==='state'&&e.fields.pwm==='0')?.fields.reason});
      continue;
    }
    if(!first)continue;
    const maximum=Number(run.events.find(e=>e.action==='motion_config')?.fields.fmax);
    const observed=observations(run.samples,inRange(maximum,.8,1.5)?maximum:null);
    const imu=['imu_accel_and_vqf_wxyz','vqf_sensor_to_world_minus_gravity_z'].includes(h.accel_source)?
      accelerationTrace(run.samples,h.accel_source):null;
    try{
      const result=analyze(run,poolTrials,h.water_protocol,confirmedStops);
      verifyLinks(result,report.runs.at(-1),h.water_protocol);
      report.runs.push({...result,imu,observed});
    }catch(e){
      const state=run.events.find(x=>x.action==='state'&&x.fields.motion==='0'&&x.fields.pwm==='0');
      report.runs.push({session:run.id,trial:first.water_id,wrist:first.water_wrist,error:e.message,imu,observed,
        ...(setup?{plan_id:Number(setup.plan),weight_mn:Number(setup.prior_mN),
          ballast_g:setup.ballast_g==='-1'?null:Number(setup.ballast_g)}:{}),
        stop_reason:state?.fields.reason||null,depth_trace:rejectedTrace(run,first,h.water_protocol)});
    }
  }
  for(const e of poolTrials){
    if(waterTrials.includes(Number(e.fields.trial))&&['4','5'].includes(e.fields.state)&&!confirmedStops.has(e))
      interruptions.push({trial:Number(e.fields.trial),uptime_ms:e.uptime_ms,
        state:e.fields.state==='4'?'failed':'cancelled',reason:e.fields.reason});
  }
  check(report.runs.length||interruptions.length,'日志中没有双腕态运动样本');
  return {report,sessions};
}

export function noteEvidence(run,samples,note){
  check(!run.task?.wrist_grasp,'抓取任务不适用无接触扰动核算');
  check(!run.error&&[10,11,13,15,16].includes(run.trial)&&note?.video?.trim()&&note.contact_free===true,'缺少影像编号或无接触确认');
  const result={video:note.video.trim(),contact_free:true};
  if(forwardTrial(run)){
    const {along_cm,drift_cm,error_cm}=note;
    check(Number.isFinite(along_cm)&&Number.isFinite(drift_cm)&&Number.isFinite(error_cm)&&error_cm>0&&
      note.same_interval===true,'需要等时、同向、已标定的位移和合计误差界');
    const net=along_cm-drift_cm;
    check(Number.isFinite(net),'净位移无效');
    return {...result,same_interval:true,along_cm,drift_cm,error_cm,net_cm:net,
      direction:net>error_cm?'前进':net< -error_cm?'后退':'未分辨'};
  }
  check(inRange(note.end_s,0,(run.center_ms-run.start_ms)/1000-1),'扰动结束时刻须在主动段且保留至少 1 秒');
  const heading=headingTrial(run.trial);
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
  if(run.log_enabled===false)return '运动日志关闭 · 仅有事件记录';
  if(run.error)return run.error+(run.stop_reason&&run.stop_reason!=='motion_complete'?' · '+run.stop_reason:'');
  if(run.grasp){
    const s2=run.grasp.last_s2_us;
    return '抓取演示 · 末帧'+(s2===(run.task.wrist_reverse?500:2500)?'闭合':s2===(run.task.wrist_reverse?2500:500)?'展开':'中间位置')+'指令 · 不能确认接触或抓牢';
  }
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
  if(headingTrial(run.trial)&&run.yaw_tail_deg>5)return '航向超标';
  if(forwardTrial(run))return e?e.direction+' · 净 '+e.net_cm.toFixed(1)+' cm':(run.trial===16?'深差与航向达标，待核位移':'深差达标，待核位移');
  return !e?'末段达标，未标扰动':!e.observed_excursion?'扰动结束后未观察到越界':
    e.recovery_s===null?'未持续回稳':'回稳 '+e.recovery_s.toFixed(2)+' s';
}
