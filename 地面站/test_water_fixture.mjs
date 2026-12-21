import {archive} from './web/fin-mapping.js';
import {clearance,taskProof,readWaterLog} from './web/water-review.js';

// Standalone synthetic first session, with no previous K probe or anchor.
export function directFixture(wrist,count=3000){
  const map='r66-cfd-1213-4b3dc31a986b',gain=10.66873;
  const header={...archive,type:'header',kind:'dumbo_board_movement_log',schema:1,device_id:'test',
    boot_id:9,sample_first:1,sample_end:count,sample_hz:50,yaw_controller_id:'heading-recheck-20261218',
    pwm_semantics:'commanded_pulse_us_not_measured_angle',water_protocol:'r66_wrist_k4b',
    water_clearance_sha256:clearance,water_lift_prior:map};
  const events=[];
  const emit=(action,detail,uptime_ms=20000)=>events.push({type:'event',action,detail,uptime_ms,result:0});
  emit('motion_load','session=1 adapt=0');
  emit('motion_config','session=1 rev=2 fmax=1.5');
  emit('motion_mapping','session=1 ch=1/0/4/3 dir=-1/-1/-1/-1 span=1000/1000/1000/1000 center=1500/1500/0/1500/1500 flap=120');
  emit('motion_envelope','session=1 water=15 wrist='+wrist+' w4_extra_um='+(wrist===2?680:0)+
    ' map='+map+' prior_mN=70 pressure_hz=50 source=0 ref_hz=0 lag=0.4 anchor=0');
  for(const [state,t,reason] of [[2,20000,'pool_trial_running'],[6,80000,'motion_centering'],[3,82300,'motion_complete']]){
    emit('pool_trial','trial=15 state='+state+' depth_control=1',t);
    emit('state','session=1 pwm='+Number(state!==3)+' motion='+Number(state===2)+' reason='+reason,t);
  }
  const frames=Array.from({length:count},(_,i)=>{
    const t=20*i+10,eq=t>=4000&&t<5000?1:0;
    return {type:'sample',seq:i+1,uptime_ms:20000+t,session:1,revision:2,control_ticks:t/5,
      water_id:15,water_wrist:wrist,water_anchor_dps:0,water_updates:0,water_gain_dps:gain,
      controller_id:3,bench_force_frame:true,identification_mode:0,flags:103,allocation_flags:0,
      pwm_us:[1500,1500,null,1500,1500],frequency_hz:1,ramp:[Math.min(1,t/750)],
      gait_parameters:[1,0,0,-.02*eq,0,eq,0,0,wrist===2?33.75:43.75,-30,40,0],
      depth_sample_age_ms:[0],depth_target_m:[.2],depth_m:[.2],depth_integral_force_n:[.005],
      depth_error_m:[0],depth_rate_mps:[0],yaw_error_deg:[eq*8],rpy_deg:[0,0,-eq*8],
      ...(t>750?{yaw_response_dps:gain,yaw_bias_dps:0,yaw_trim_updates:0,yaw_autotrim:false,yaw_lost:false}:{})};
  });
  return {header,events,frames};
}

// Short, manually stopped 50 Hz session. No external fixture or board required.
export function onlineFixture(id,forward=0,maneuver=true,wrist=2){
  const {header,events,frames}=directFixture(wrist,150);
  const coord=id===16,eq=maneuver?4.8:3,amp=maneuver?38:43;
  const emit=(action,detail,uptime_ms=20000)=>events.push({type:'event',action,detail,uptime_ms,result:0});
  events.splice(3);
  events[0].detail='session=1 adapt=1';
  const map=maneuver?'r66-maneuver-v1':coord?'r66-coord-v1':'r66-effort-v1';
  emit('motion_envelope','session=1 water='+id+' wrist='+wrist+' w4_extra_um='+(wrist===2?680:0)+' map='+map+
    ' prior_mN=70 pressure_hz=50 source=0 ref_hz=0 lag=0 anchor=0 task=1');
  if(maneuver){
    emit('coord_model','session=1 provider=r66-zkr-v1 source=bare_zkr_shape sz=1.2 ref='+archive.model_reference_sha256);
    emit('coord_data','session=1 data=r66-cfd-first-v1-20261220 data_sha=b8686aed78a16aafb4f59f88e4b4593975124348129ff16b2d7beed2ca74c9ba');
    emit('coord_reference','session=1 cfd_ref=geometric_center_v1 cfd_ref_sha=bc0776bfa7cc9f8187e1ddb3b5a8b1ba69b5c9920017d4b7ff29164b02f87797');
    emit('coord_assets','session=1 geometry=33e2c9e6ab75e413e0b53c8639a290e1cf97c801626fe0d74da8fe1ddde315c6 motion=8d1ca8bc4c0b8886d01cc0d9880ea1bc9137d085fa02e42b7e276484642f0443');
    emit('maneuver_cfd','session=1 paired_sha=f79804d470859a323b80af253c48483efabef12671f6be07748f63c410d1624f');
  }else if(coord)emit('coord_model','session=1 provider=r66-bench-prior-v1 source='+(wrist===2?'open8mm':'bare')+' sz=1 ref='+archive.model_reference_sha256);
  emit('water_task','session=1 wait=20000 run=3 hz=0.8/1/1.5 ab='+(wrist===2?45:43.75)+'/40 z=0.68/0.13/0.95 yaw=0.085/0.0233/80 fwd='+(coord?forward:100));
  emit('water_setup','session=1 plan=8 log=1 ballast_g=30 prior_mN=70 proof='+taskProof+' end=manual'+
    (maneuver?' maneuver=1 strategy=r66-maneuver-v1':''));
  for(const [state,t,reason] of [[2,20000,'pool_trial_running'],[5,23000,'manual_control_stop']]){
    emit('pool_trial','trial='+id+' state='+state+' depth_control=1 reason='+reason,t);
    emit('state','session=1 pwm='+Number(state===2)+' motion='+Number(state===2)+' reason='+reason,t);
  }
  for(const [i,row] of frames.entries()){
    row.gait_parameters=[1,forward?-.16:0,0,-.02*eq,0,eq,0,0,amp,-30,40,0];
    // EQ 4.8 at 1.5 Hz gives 0.028 extra DW, less 0.01 for the cruise warp.
    if(maneuver&&i>=100){
      row.frequency_hz=row.gait_parameters[0]=1.5;
      row.gait_parameters[1]=forward?-.01:0;
      row.gait_parameters[3]=forward?-.114:-.124;
    }
    Object.assign(row,{water_id:id,water_gain_dps:0,yaw_response_dps:15,yaw_bias_dps:0,yaw_trim_updates:0,
      yaw_autotrim:true,allocation_flags:(coord||maneuver?16385:0)|(maneuver?(1<<25)|(i<5?1<<(26+i):0):0)});
    // Independent 30/30 degree projection of (20,4,60) mN: 36.73205 up and
    // 44.30127 forward. Maneuver uses sz=1.2 only for the upward component.
    if(coord||maneuver)Object.assign(row,{rpy_deg:[30,30,0],predicted_wrench:[.02,.004,.06,.0002,-.0001,.001],
      yaw_channel_command:.6,target_wrench:[0,0,.07,.6,forward/1000],
      allocation_residual:[-.0002,.0001,maneuver?.025921539:.033267949,-.2,forward/1000-.044301270],
      forward_fraction:forward/100,forward_request_n:forward?.1:0,
      allocation_evaluations:6,adaptive_parameters:[0,0,1,1,.07]});
  }
  const jsonl=()=>[header,...events,...frames].map(JSON.stringify).join('\n');
  const read=()=>readWaterLog(jsonl()).report.runs[0];
  const mutate=change=>{
    const saved=frames[50];
    change(frames[50]=structuredClone(saved));
    const result=read();frames[50]=saved;return result;
  };
  return {read,mutate,events,jsonl};
}
