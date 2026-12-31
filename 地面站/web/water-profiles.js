import {checkPackage,fields,graspFields,schema} from './water-package.js';

// Each field task has exactly one controller contract. Keep the 1.9.6
// wire format so existing boards do not need flashing to use the station.
export const profiles={
  hold:{label:'定深锁航',id:15},
  forward:{label:'锁航前进',id:16,forward:50},
  rise:{label:'整拍起浮',id:16,delay:5},
  grasp:{label:'抓取上浮',id:16,grasp:true},
  cycle:{label:'两潜两浮',id:16,route:1,delay:1,forward:15},
  cruise:{label:'近底前进',id:16,route:2,forward:25},
  hover:{label:'悬停抗扰',id:10},
  straight:{label:'前进（不锁航）',id:11,forward:50}
};

function defaults(spec){
  return Object.fromEntries(Object.entries(spec).map(([key,def])=>[key,def[4]]));
}

export function fieldPackage(name){
  const p=profiles[name];
  const {weight_mn,...t}=defaults(fields);
  Object.assign(t,{log_enabled:true,ballast_g:null,forward_pct:p.forward??(p.id===16?0:100)});
  if(p.grasp){
    // Pool session S3. This is an explicit preset, not a cached release flag.
    Object.assign(t,defaults(graspFields),{wait_s:30,a_deg:42,depth_kp:2.6,depth_ki:.2,depth_kd:2.8,
      wrist_grasp:true,wrist_reverse:false,grasp_c4_beta_pct:50,grasp_travel_cm:100,
      grasp_auto_release:true,grasp_lead_cm:5});
  }else{
    Object.assign(t,{a_deg:54.9,b_deg:54.9,w480_beta_pct:50,yaw_kp:.08,yaw_kd:.035,
      depth_kp:1.8,depth_ki:.04,depth_kd:4});
    if(p.delay||p.route)Object.assign(t,{depth_kp:2.2,depth_ki:.08,depth_kd:2.8});
    if(p.delay)Object.assign(t,{w480_wrist_hz:1,w480_delay_s:p.delay});
    if(p.route===1)Object.assign(t,{route_kind:1,route_cm:[70,10,80,10],route_yaw:[0,15,-15,0],run_s:120});
    if(p.route===2)Object.assign(t,{route_kind:2,route_cm:[80],route_yaw:[0]});
    if(p.id===10||p.id===11)t.run_s=p.id===10?16:8;
  }
  return checkPackage({schema,trial_id:p.id,wrist:2,weight_mn,water_task:t});
}

export function fieldProfile(pkg){
  const {trial_id,water_task:t}=checkPackage(pkg);
  if(t.wrist_grasp&&Number.isInteger(t.grasp_c4_beta_pct))return 'grasp';
  if(!Number.isInteger(t.w480_beta_pct))throw Error('旧模型任务不可上传，请选择当前任务重新配置');
  const key=Object.keys(profiles).find(k=>{
    const p=profiles[k];
    return !p.grasp&&trial_id===p.id&&p.route===t.route_kind&&!!p.delay===!!t.w480_wrist_hz;
  });
  if(!key)throw Error('任务与当前网络不匹配');
  return key;
}
