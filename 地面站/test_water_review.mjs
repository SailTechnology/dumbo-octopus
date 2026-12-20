import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {readWaterLog,reviewWindow,noteEvidence,verdict,probeReason,clearance,worldAcceleration,waterWarning} from './web/water-review.js';
import {archive} from './web/fin-mapping.js';
import {stopReason} from './web/components/water.js';
import {checkPackage,matchesTask} from './web/water-package.js';

test('ground station rotates synchronized IMU samples, but not invalid or stale INS values',()=>{
  const row={imu_calibrated:true,gravity_mps2:[9.8],accel_mps2:[1.25,0,9.8],
    attitude_quaternion_wxyz:[Math.SQRT1_2,0,0,Math.SQRT1_2],linear_accel_world_mps2:[999,0,0]};
  const [x,y,z]=worldAcceleration(row);
  assert.ok(Math.abs(x)<1e-6&&Math.abs(y-1.25)<1e-6&&Math.abs(z)<1e-6);
  assert.equal(worldAcceleration({...row,imu_calibrated:false}),null);
  assert.equal(worldAcceleration({...row,accel_mps2:[0,null,1]}),null);
  assert.equal(worldAcceleration({...row,attitude_quaternion_wxyz:[0,0,0,0]}),null);
  assert.deepEqual(Object.values(waterWarning),[18,19,20,21,22,23,24].map(bit=>1<<bit));
});

test('portable draft is data only; readback includes physical ballast and log mode',()=>{
  const pkg=checkPackage(JSON.parse(readFileSync(new URL('./examples/water-hold-60s.json',import.meta.url))));
  assert.throws(()=>checkPackage({...pkg,action:'start'}));
  assert.equal(pkg.water_task.a_deg,45);
  assert.throws(()=>checkPackage({...pkg,schema:'dumbo-water-task/v2'}));
  for(const patch of [{ballast_g:-1},{log_enabled:0},{a_deg:46},{b_deg:42},{run_s:121},{max_hz:.85}]){
    assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,...patch}}));
  }
  const board={id:15,wrist:2,weight_mn:70,w4_extra_um:680,task:{...pkg.water_task}};
  assert.ok(matchesTask(board,pkg));
  board.task.ballast_g=0;
  assert.ok(!matchesTask(board,pkg));
  board.task.ballast_g=null;board.task.log_enabled=false;
  assert.ok(!matchesTask(board,pkg));
});

test('coordinated V3 accepts a full B hover or bounded cruise, not old single-step tasks',()=>{
  const base=JSON.parse(readFileSync(new URL('./examples/water-hold-60s.json',import.meta.url)));
  for(const wrist of [1,2]){
    const pkg={...base,wrist,trial_id:16,water_task:{...base.water_task,forward_pct:0}};
    assert.equal(checkPackage(pkg),pkg);
    assert.throws(()=>checkPackage({...pkg,schema:'dumbo-water-task/v2'}));
    assert.throws(()=>checkPackage({...pkg,trial_id:15}));
    for(const patch of [{b_deg:39},{a_deg:29},{yaw_kp:0},{forward_pct:80,b_deg:29},{forward_pct:.5}])
      assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,...patch}}));
    const cruise={...pkg,water_task:{...pkg.water_task,forward_pct:85,b_deg:30}};
    assert.equal(checkPackage(cruise),cruise);
  }
});

test('historical stop records remain readable',()=>{
  assert.match(stopReason({pool_trial_reason:'water_tilt',reason:'idle'}),/20°.*water_tilt/);
  assert.match(stopReason({reason:'water_pitch'}),/^俯仰达到 20°.*water_pitch/);
  assert.match(stopReason({reason:'water_rate'}),/航向速率超限或无效/);
  assert.match(stopReason({reason:'water_sensor'}),/采样异常/);
  assert.match(stopReason({reason:'idle'}),/未取得/);
});

// Standalone synthetic first session, with no previous K probe or anchor.
function directFixture(wrist){
  const map='r66-cfd-1213-4b3dc31a986b',gain=10.66873;
  const header={...archive,type:'header',kind:'dumbo_board_movement_log',schema:1,device_id:'test',
    boot_id:9,sample_first:1,sample_end:3000,sample_hz:50,yaw_controller_id:'heading-recheck-20261218',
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
  const frames=Array.from({length:3000},(_,i)=>{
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

test('fixed 60 s heading is independent of paired heading and rejects interrupted or adaptive logs',()=>{
  for(const wrist of [1,2]){
    const {header,events,frames}=directFixture(wrist);
    const read=()=>readWaterLog([header,...events,...frames].map(r=>JSON.stringify(r)).join('\n')).report.runs[0];
    const run=read();
    assert.equal(run.error,undefined);
    assert.equal(run.lock.fixed,true);
    assert.equal(run.lock.first_observed_s,.77);
    assert.equal(run.frames,3000);
    assert.match(verdict(run),/末段达标/);
    assert.match(verdict({...run,yaw_tail_deg:5.1}),/航向超标/);
    assert.match(verdict({...run,depth_tail_cm:2.1}),/深差超标/);
    const mark={video:'fixture',contact_free:true,begin_s:3,end_s:4};
    assert.ok(noteEvidence(run,frames,mark).observed_excursion);
    assert.throws(()=>noteEvidence(run,frames,{...mark,begin_s:.5}),/锁航样本/);
    if(wrist===1)continue;
    const prior=frames[500];
    frames[500]={...prior,depth_error_m:[.12],depth_m:[.32],depth_rate_mps:[-.22],yaw_error_deg:[180],yaw_lost:true,rpy_deg:[-42,19,0]};
    assert.deepEqual(read().disturbance,{depth_frames:1,heave_frames:1,heave_peak_cm_s:22,course_frames:1,recovery_warning_frames:1,
      roll_frames:1,roll_peak_deg:42,pitch_peak_deg:19});
    frames[500]={...prior,allocation_flags:262144|524288|1048576|2097152|4194304};
    assert.deepEqual(read().disturbance,{depth_frames:1,heave_frames:1,heave_peak_cm_s:0,course_frames:1,recovery_warning_frames:1,
      roll_frames:1,roll_peak_deg:0,pitch_peak_deg:0});
    frames[500]=prior;
    for(const [patch,reason] of [[{water_updates:1},/固定参数/],[{water_anchor_dps:10},/固定参数/],
      [{water_gain_dps:9},/固定参数/],[{yaw_autotrim:true},/固定参数/],[{yaw_trim_updates:1},/固定参数/],
      [{yaw_response_dps:undefined},/反馈/],[{yaw_error_deg:[180.1]},/航向/],[{rpy_deg:[0,20,0]},/倾角/],
      [{rpy_deg:[0,-20,0]},/俯仰/],[{rpy_deg:[null,0,0]},/倾角/],
      [{depth_error_m:[null]},/深度/],[{depth_rate_mps:[null]},/深度/]]){
      const old=frames[500];
      frames[500]={...old,...patch};
      assert.match(read().error,reason);
      frames[500]=old;
    }
    for(const e of events)if(e.uptime_ms>=80000)e.uptime_ms-=42000;
    assert.match(read().error,/时长/);
  }
});

test('fixed PD leaves large motions to offline analysis',()=>{
  const {header,events,frames}=directFixture(2);
  const env=events.find(e=>e.action==='motion_envelope');
  env.detail=env.detail.replace('lag=0.4','lag=0')+' task=1';
  events.splice(3,0,{...env,action:'water_setup',detail:'session=1 plan=8 log=1 ballast_g=45 prior_mN=70'},
    {...env,action:'water_task',detail:'session=1 wait=20000 run=60 hz=0.8/1/1.5 ab=33.75/40 z=0.68/0.13/0.95 yaw=0.054/0.0233/100 fwd=100'});
  for(const row of frames)Object.assign(row,{water_gain_dps:0,yaw_response_dps:15,yaw_bias_dps:0,
    yaw_trim_updates:0,yaw_autotrim:false,yaw_lost:false});
  frames[500].rpy_deg=[120,35,179];frames[500].yaw_error_deg=[-64.50];
  frames[501].rpy_deg=[0,0,-179];frames[501].yaw_error_deg=[-66.54];
  for(let i=800;i<1100;i++){
    frames[i].frequency_hz=frames[i].gait_parameters[0]=1.5;
    frames[i].depth_m=[.2+(i-800)*.0002];
    frames[i].depth_error_m=[(i-800)*.0002];
  }
  const run=readWaterLog([header,...events,...frames].map(r=>JSON.stringify(r)).join('\n')).report.runs[0];
  assert.equal(run.error,undefined);
  assert.equal(run.lock.scale_dps,15);assert.equal(run.excursion_frames,0);
  assert.equal(run.disturbance,undefined);
  assert.equal(run.observed.yaw_wraps,1);
  assert.ok(Math.abs(run.observed.max_wrap_error_step_deg-2.04)<.001);
  assert.equal(run.observed.longest_at_max_s,5.98);
  assert.ok(Math.abs(run.observed.depth_slope_at_max_cm_s-1)<.0001);
  assert.equal(run.depth_trace.pitch_peak_deg,35);
  assert.equal(run.depth_trace.roll_peak_deg,120);
  assert.equal(run.ballast_g,45);assert.equal(run.weight_mn,70);assert.equal(run.plan_id,8);
});

test('interrupted session: offline window follows start event and distinct pressure conversions',()=>{
  const {header,events,frames}=directFixture(2);
  header.accel_source='imu_accel_and_vqf_wxyz';
  header.sample_end=1500;
  const rows=frames.slice(0,1500);
  for(const [i,r] of rows.entries()){
    r.frequency_hz=1.5;
    r.depth_sample_age_ms=[20*(i%5)];
    r.depth_m=[.2+.00094*Math.floor(i/5)];
    r.voltage_v=[8];r.current_a=[.1,.2,5,.3,.4];
    r.rpy_deg=[-5.46,4.30,0];
  }
  rows[1200].yaw_error_deg=[-85.59];
  rows.at(-1).yaw_error_deg=[4.04];
  rows.at(-1).imu_age_ms=[13];
  const {report,sessions}=readWaterLog([header,...events.filter(e=>e.uptime_ms<50000),...rows].map(JSON.stringify).join('\n'));
  const r=report.runs[0],session=sessions.get(1);
  assert.ok(r.error);
  assert.equal(r.imu.last_age_ms,13);
  assert.equal(r.observed.last_yaw_error_deg,4.04);
  assert.equal(r.observed.yaw_peak_deg,85.59);
  const w=reviewWindow(session,24,30);
  assert.equal(w.frames,300);
  assert.deepEqual(w.range_hz,[1.5,1.5]);
  assert.equal(w.roll_peak_deg,5.46);
  assert.equal(w.pitch_peak_deg,4.30);
  assert.equal(w.mean_a_deg,33.75);
  assert.equal(w.estimated_fin_power_w,8);
  session.samples[1234].current_a[0]=null;
  assert.equal(reviewWindow(session,24,30).estimated_fin_power_w,null);
  assert.ok(Math.abs(w.depth_slope_cm_s-.94)<1e-6);
  assert.throws(()=>reviewWindow(session,24,31),/连续/);
  assert.throws(()=>reviewWindow(session,30,24),/时间/);
  session.samples[1300].flags|=128;
  assert.equal(reviewWindow(session,24,30).depth_slope_cm_s,null);
  session.samples.splice(1350,1);
  assert.throws(()=>reviewWindow(session,24,30),/连续/);
  assert.throws(()=>reviewWindow({...session,events:[]},1,2),/起拍/);
});

// Use the logger emitted by test_movement_log.c, never a live log.
if(process.argv[2]==='--board-pages'&&process.argv[3]==='DIRECT'){
  const input=readFileSync(0,'utf8');
  test('direct open hold: review the first session without previous trials',()=>{
    const {report,sessions}=readWaterLog(input);
    assert.equal(report.runs.length,1);
    const r=report.runs[0];
    assert.equal(r.error,undefined);
    assert.equal(r.trial,15);
    assert.equal(r.wrist,2);
    assert.equal(r.w4_extra_um,680);
    assert.equal(r.imu.distinct,3000);
    assert.ok(r.lock.online&&r.lock.first_observed_s<=.04&&!r.probe);
    assert.equal(r.online.a_range_deg[1],45);
    assert.ok(r.online.a_range_deg[0]>=42.25&&r.online.a_range_deg[0]<45);
    assert.ok(readWaterLog(input.replace('proof=','proof=wrong')).report.runs[0].error);
    const altered=input.trim().split('\n').map(line=>JSON.parse(line));
    const short=altered.find(row=>row.gait_parameters?.[8]>42&&row.gait_parameters[8]<44.99);
    short.gait_parameters[8]=45;
    assert.match(readWaterLog(altered.map(JSON.stringify).join('\n')).report.runs[0].error,/步态/);
    assert.ok(r.yaw_peak_deg>5&&r.yaw_tail_deg<1&&r.depth_peak_cm>2.99);
    r.evidence=noteEvidence(r,sessions.get(r.session).samples,
      {video:'direct',contact_free:true,begin_s:5,end_s:6});
    assert.match(verdict(r),/回稳/);
    assert.ok(readWaterLog(input.replace('w4_extra_um=680','w4_extra_um=520')).report.runs[0].error);
  });
}else if(process.argv[2]==='--board-pages'&&process.argv[3]==='NOLOG'){
  const input=readFileSync(0,'utf8');
  test('event-only task cannot masquerade as a measured trial',()=>{
    const r=readWaterLog(input).report.runs[0];
    assert.equal(r.log_enabled,false);assert.equal(r.frames,0);assert.equal(r.ballast_g,45);
    assert.match(verdict(r),/仅有事件/);
  });
}else if(process.argv[2]==='--board-pages'&&['COORD1','COORD2'].includes(process.argv[3])){
  const input=readFileSync(0,'utf8'),wrist=Number(process.argv[3].at(-1));
  test('coordinated controller to replay W'+wrist,()=>{
    const {runs}=readWaterLog(input).report;
    assert.equal(runs.length,1);
    const r=runs[0];
    assert.equal(r.error,undefined);
    assert.equal(r.trial,16);
    assert.equal(r.wrist,wrist);
    assert.equal(r.task.run_s,9);
    assert.equal(r.task.forward_pct,wrist===1?0:85);
    assert.equal(r.coord.source,'cfd_bare_plus_delta');
    assert.ok(r.lock.online&&r.coord.peak_evaluations<=47&&r.online.balance_hz===null);
    assert.equal(r.imu.distinct,450);
    const wrong=input.replace('source='+r.coord.source,'source='+(wrist===1?'open8mm':'bare'));
    assert.match(readWaterLog(wrong).report.runs[0].error,/模型来源/);
    const lines=input.trimEnd().split('\n');
    const index=lines.findIndex(line=>JSON.parse(line).control_ticks>100);
    assert.ok(index>=0);
    const mutate=fn=>{
      const copy=lines.slice(),row=JSON.parse(copy[index]);
      fn(row);copy[index]=JSON.stringify(row);
      return readWaterLog(copy.join('\n')).report.runs[0];
    };
    assert.match(mutate(f=>{f.gait_parameters[8]=45;f.gait_parameters[6]=4;}).error,/逐侧整拍/);
    assert.match(mutate(f=>{f.allocation_residual[4]+=.01;}).error,/残差/);
    assert.equal(mutate(f=>{f.depth_integral_force_n=[-.060];}).error,undefined);
    assert.match(mutate(f=>{f.depth_integral_force_n=[.071];}).error,/配平超界/);
  });
}else if(process.argv[2]==='--board-pages'&&process.argv[3]==='TASK'){
  const input=readFileSync(0,'utf8');
  test('tuned folded hold with per-session envelope and no probe',()=>{
    const r=readWaterLog(input).report.runs[0];
    assert.equal(r.error,undefined);
    assert.equal(r.wrist,1);
    assert.equal(r.imu.distinct,450);
    assert.equal(r.task.max_hz,1.25);
    assert.equal(r.task.wait_ms,12000);
    assert.equal(r.task.a_deg,32);
    assert.ok(r.excursion_frames===0&&r.depth_peak_cm>19.9&&r.heave_peak_cm_s>18);
    assert.ok(readWaterLog(input.replace('run=9 ','run=60 ')).report.runs[0].error);
    assert.ok(readWaterLog(input.replace('water_task','removed_task')).report.runs[0].error);
  });
}else if(process.argv[2]==='--board-pages'){
  const input=readFileSync(0,'utf8'),wrist=Number(process.argv[3].slice(1));
  const {report,sessions}=readWaterLog(input);
  const mutate=(match,callback)=>{
    const lines=input.trimEnd().split('\n');
    const i=lines.findIndex(line=>match(JSON.parse(line)));
    assert.ok(i>=0);
    const row=JSON.parse(lines[i]);
    callback(row);lines[i]=JSON.stringify(row);
    return readWaterLog(lines.join('\n')).report.runs;
  };
  const frame=id=>r=>r.type==='sample'&&r.session===id&&r.control_ticks>=20;
  test('W'+wrist+' complete C controller to review',()=>{
    assert.equal(report.fixture,true);
    assert.deepEqual(report.runs.map(r=>r.trial),[14,10,11,12,12,13]);
    for(const r of report.runs){
      assert.equal(r.error,undefined);
      assert.equal(r.wrist,wrist);
      assert.equal(r.w4_extra_um,wrist===2?520:null);
      assert.ok(r.depth_trace.frames>300);
      assert.ok(r.depth_trace.last_second_error_cm!==null);
      assert.ok(r.range_hz[0]>=.79999&&r.range_hz[1]<=1.50001);
      assert.equal(r.stop_ms-r.center_ms,2300);
    }
    const [zero,hold,forward,a,b,lock]=report.runs;
    const roll=mutate(r=>r.action==='probe_window',r=>r.detail=r.detail.replace(/tilt=\S+/,'tilt=120'))[0];
    assert.equal(roll.error,undefined);
    assert.equal(roll.probe.peak_tilt_deg,120);
    assert.ok(mutate(r=>r.action==='probe_window',r=>r.detail=r.detail.replace(/pitch=\S+/,'pitch=16'))[0].error);
    assert.equal(report.protocol,'r66_wrist_k4b');
    assert.ok(hold.imu.distinct>=750 && hold.imu.peak_mps2>.29 && hold.imu.peak_mps2<.31);
    assert.equal(hold.imu.saturation_increase,0);
    assert.ok(hold.imu.vertical_peak_mps2<.00001);
    const withoutSource=input.replace('imu_accel_and_vqf_wxyz','legacy');
    assert.equal(readWaterLog(withoutSource).report.runs[1].imu,null);
    assert.equal(zero.support.engaged,false);
    assert.ok(zero.support.top_hz>=0&&zero.support.bottom_hz>=0);
    const before=readWaterLog(input.replaceAll('r66_wrist_k4b','r66_wrist_k4r')).report;
    assert.ok(before.runs.every(r=>!r.error&&!r.support.engaged));
    assert.equal(zero.support.recovery_frames,0);
    assert.match(probeReason(11,12,12),/深差.*倾角/);
    assert.match(probeReason(11,12,12,true),/深差.*俯仰/);
    assert.match(probeReason(12,63,14),/单拍漂转.*前两拍差.*深差.*倾角.*升沉.*跨度/);
    assert.match(probeReason(11,32,12),/缺少有效分项/);
    assert.match(mutate(frame(1),r=>r.allocation_flags|=131072)[0].error,/基线补偿/);
    assert.match(mutate(r=>r.action==='probe_window',r=>r.detail=r.detail.replace('baseline_mask=0','baseline_mask=4'))[0].error,/基线记录/);
    assert.match(mutate(frame(1),r=>r.allocation_flags|=65536)[0].error,/支撑修正/);
    const warning=info=>verdict({...zero,support:{...zero.support,...info}});
    assert.match(warning({depth_slope_cm_s:.55}),/下沉/);
    assert.match(warning({depth_slope_cm_s:-.55}),/上浮/);
    assert.match(warning({at_limit_pct:51}),/贴限/);
    assert.deepEqual([zero,a,b].map(r=>r.probe.cycles),[6,10,10]);
    assert.match(verdict(zero),/稳定/);
    assert.ok(hold.depth_peak_cm>2.99&&hold.depth_tail_cm===0);
    assert.match(verdict(hold),/未标扰动/);
    assert.match(verdict(forward),/待核位移/);
    assert.match(verdict(a),/仅单轮/);
    assert.match(verdict(b),/双轮/);
    assert.ok(Math.abs(b.probe.paired_dps-10)<.1);
    assert.equal(lock.lock.source_session,b.session);
    assert.ok(lock.yaw_peak_deg>5&&lock.yaw_tail_deg<5&&!lock.lock.updates);
    const obs={video:'fixture',contact_free:true,end_s:6};
    assert.ok(lock.lock.first_observed_s>=3.49&&lock.lock.first_observed_s<4);
    assert.ok(lock.lock.peak_gap_hz<=.150501);
    const marked=begin_s=>noteEvidence(lock,sessions.get(6).samples,{...obs,begin_s});
    for(const t of [undefined,NaN,2,lock.lock.first_observed_s,6,7])
      assert.throws(()=>marked(t),/锁航样本/);
    assert.equal(marked(5).begin_s,5);
    const outside=mutate(r=>frame(6)(r)&&r.yaw_response_dps!==undefined,
      r=>r.frequency_hz=r.gait_parameters[0]=lock.lock.ref_hz>1.15?.8:1.5);
    assert.match(outside[5].error,/辨识频带/);
    const premature=mutate(frame(6),r=>{r.gait_parameters[5]=1;r.gait_parameters[3]=-.02;});
    assert.match(premature[5].error,/接管前/);
    const response=noteEvidence(hold,sessions.get(2).samples,obs);
    assert.equal(response.recovery_s,wrist===1?.40:.34);
    const quiet=noteEvidence(hold,sessions.get(2).samples,{...obs,end_s:10});
    assert.equal(quiet.recovery_s,null);
    assert.match(verdict({...hold,evidence:quiet}),/未观察到越界/);
    assert.throws(()=>noteEvidence(hold,sessions.get(2).samples,{...obs,end_s:16}));
    const pos={...obs,along_cm:11,drift_cm:5,error_cm:1,same_interval:true};
    const calc=note=>noteEvidence(forward,sessions.get(3).samples,note);
    assert.equal(calc(pos).net_cm,6);
    assert.equal(calc({...pos,along_cm:4}).direction,'未分辨');
    assert.equal(calc({...pos,along_cm:2}).direction,'后退');
    assert.throws(()=>calc({...pos,drift_cm:NaN}));
    assert.throws(()=>calc({...pos,same_interval:false}));
    assert.throws(()=>calc({...pos,contact_free:false}));
  });
  test('failed placement is visible even without a sample or session ID',()=>{
    const header={...JSON.parse(input.split('\n',1)[0]),sample_first:1,sample_end:0};
    const aborted={type:'event',seq:1,action:'pool_trial',uptime_ms:900,
      detail:'trial=14 state=5 stage=0 reason=cancelled reference_m=0 target_m=0 depth_control=1',result:0};
    const events=readWaterLog(JSON.stringify(header)+'\n'+JSON.stringify(aborted)).report;
    assert.equal(events.runs.length,0);
    assert.equal(events.interruptions[0].state,'cancelled');
    aborted.detail=aborted.detail.replace('state=5','state=4');
    const mixed=readWaterLog(input.trimEnd()+'\n'+JSON.stringify(aborted)).report;
    assert.equal(mixed.interruptions[0].state,'failed');
    assert.equal(mixed.runs.length,6);
  });
  test('pressure conversions are distinct from log frames and stale data cannot pass',()=>{
    const zero=report.runs[0],a=report.runs[3];
    assert.ok(zero.depth_trace.pressure.distinct<=zero.frames);
    assert.equal(zero.depth_trace.pressure.hz,wrist===1?10:50);
    assert.equal(zero.pressure_hz,zero.depth_trace.pressure.hz);
    const held=input.trimEnd().split('\n').map(line=>{
      const r=JSON.parse(line);
      if(r.type!=='sample'||r.session!==1)return line;
      r.depth_sample_age_ms=[(r.uptime_ms-zero.start_ms)%100];
      return JSON.stringify(r);
    });
    const slower=readWaterLog(held.join('\n')).report.runs[0];
    assert.equal(slower.error,undefined);
    assert.equal(slower.depth_trace.pressure.hz,10);
    assert.equal(slower.depth_trace.pressure.max_gap_ms,100);
    assert.ok(slower.depth_trace.pressure.distinct<slower.frames/4);
    const late=r=>frame(4)(r)&&r.uptime_ms>a.center_ms-800&&r.depth_sample_age_ms[0]===80*(wrist===1);
    for(const change of [r=>delete r.depth_sample_age_ms,r=>r.depth_sample_age_ms=[251],
                         r=>r.depth_sample_age_ms=[150],r=>r.depth_error_m=[.01]]){
      const bad=mutate(late,change);
      assert.match(bad[3].error,/压力/);
      assert.equal(bad[3].depth_trace.last_second_error_cm,null);
      assert.match(bad[4].error,/相邻/);
      assert.match(bad[5].error,/相邻/);
    }
    assert.match(mutate(late,r=>{r.depth_sample_age_ms=[wrist===1?80:20];r.depth_m=[1.001];r.depth_error_m=[.001];})[3].error,/压力/);
  });
  test('rejected probe retains signed diagnostics but cannot authorize a lock',()=>{
    const scenario=(cm,isolated=false)=>{
      const lines=input.trimEnd().split('\n').map(line=>{
        const r=JSON.parse(line);
        if(r.action==='yaw_probe'&&r.detail.startsWith('session=5 ')){
          r.detail=r.detail.replace('reason=0','reason=7');
        }else if(r.type==='sample'&&r.session===5&&r.control_ticks>0){
          r.depth_error_m=[cm/100];
          r.depth_m=[r.depth_target_m[0]+cm/100];
          r.frequency_hz=r.gait_parameters[0]=cm>0?1.5:.8;
          if(isolated)r.flags|=128;
        }else return line;
        return JSON.stringify(r);
      });
      const runs=readWaterLog(lines.join('\n')).report.runs;
      assert.match(runs[4].error,/板端拒收/);
      assert.match(runs[5].error,/相邻/);
      return runs[4].depth_trace;
    };
    const high=scenario(2),low=scenario(-2);
    assert.ok(high.high_hz_pct===100&&Math.abs(high.last_second_error_cm-2)<1e-6);
    assert.ok(low.low_hz_pct===100&&Math.abs(low.last_second_error_cm+2)<1e-6);
    assert.equal(scenario(-2,true).last_second_error_cm,null);
  });
  test('guarded log requires board clearance and matching adjacent K rounds',()=>{
    const envelope=r=>r.action==='motion_envelope'&&r.detail.startsWith('session=5 ');
    assert.match(mutate(envelope,r=>r.detail=r.detail.replace(/pressure_hz=\d+/,'pressure_hz=5'))[4].error,/压力/);
    assert.match(mutate(envelope,r=>r.detail=r.detail.replace(/pressure_hz=\d+/,'pressure_hz=20'))[4].error,/相邻/);
    assert.match(mutate(frame(6),r=>r.yaw_error_deg=[30.01])[5].error,/航向/);
    const trim=input.replaceAll('r66_wrist_k4b','r66_wrist_k4t');
    assert.ok(readWaterLog(trim).report.runs.every(r=>!r.error&&r.pressure_hz===(wrist===1?10:50)));
    const old=input.replaceAll('r66_wrist_k4b','r66_wrist_k4g').replaceAll(/ pressure_hz=\d+/g,'');
    const previous=readWaterLog(old).report;
    assert.ok(previous.runs.every(r=>!r.error&&r.pressure_hz===null&&r.w4_extra_um===(wrist===2?520:null)));
    assert.match(readWaterLog(old.replace(/w4_extra_um=\d+/,'w4_extra_um=681')).report.runs[0].error,/净空/);
    for(const value of ['', 'w4_extra_um=681', 'w4_extra_um=0.52',wrist===2?'w4_extra_um=0':'w4_extra_um=520']){
      const bad=mutate(envelope,r=>r.detail=r.detail.replace(/w4_extra_um=\S+/,value));
      assert.match(bad[4].error,/净空/);
      assert.equal(bad[4].depth_trace,null);
      assert.match(bad[5].error,/相邻/);
    }
    if(wrist===2)assert.match(mutate(envelope,r=>r.detail=r.detail.replace('w4_extra_um=520','w4_extra_um=521'))[4].error,/相邻/);
  });
  test('incomplete or wrong files cannot qualify',()=>{
    assert.throws(()=>mutate(r=>r.type==='header',r=>r.water_clearance_sha256='bad'),/净空/);
    assert.throws(()=>mutate(r=>r.type==='header',r=>r.water_protocol='r66_wrist_k2'),/配套/);
    assert.match(mutate(r=>r.type==='header',r=>r.water_protocol='r66_wrist_k3')[3].error,/不完整/);
    assert.match(mutate(r=>r.action==='yaw_probe'&&r.detail.startsWith('session=4 '),
      r=>r.detail=r.detail.replace('step=10','step=8'))[3].error,/不完整/);
    assert.match(mutate(r=>frame(4)(r)&&r.probe_step===7,r=>r.probe_step=9)[3].error,/双向激励/);
    const missingBrake=input.trimEnd().split('\n').map(line=>{
      const r=JSON.parse(line);
      if(frame(5)(r)&&r.probe_step>=7&&r.gait_parameters[5]<0){
        r.gait_parameters[3]=r.gait_parameters[5]=0;
        return JSON.stringify(r);
      }
      return line;
    });
    const rejected=readWaterLog(missingBrake.join('\n')).report.runs;
    assert.match(rejected[4].error,/双向激励/);
    assert.match(rejected[5].error,/相邻/);
    const oneFrame=missingBrake.findIndex(line=>{
      const r=JSON.parse(line);
      return frame(5)(r)&&r.probe_step===7&&r.gait_parameters[5]===0;
    });
    assert.ok(oneFrame>=0);
    const spike=JSON.parse(missingBrake[oneFrame]);
    spike.gait_parameters[3]=.075;spike.gait_parameters[5]=-3.75;
    missingBrake[oneFrame]=JSON.stringify(spike);
    assert.match(readWaterLog(missingBrake.join('\n')).report.runs[4].error,/双向激励/);
    assert.throws(()=>mutate(frame(2),r=>r.seq++),/缺帧/);
    assert.throws(()=>readWaterLog(input+input));
    assert.match(mutate(frame(2),r=>r.water_wrist=3-wrist)[1].error,/腕态/);
    assert.match(mutate(frame(2),r=>r.pwm_us[1]=2200)[1].error,/PWM/);
    assert.match(mutate(frame(2),r=>r.pwm_us[2]=1700)[1].error,/PWM/);
    assert.match(mutate(frame(2),r=>r.frequency_hz=1.51)[1].error,/拍频/);
    assert.match(mutate(frame(2),r=>r.uptime_ms+=80)[1].error,/采样/);
    assert.match(mutate(frame(2),r=>r.gait_parameters[3]=.05)[1].error,/EQ/);
    assert.match(mutate(r=>frame(4)(r)&&r.gait_parameters[5]===3.75,r=>{
      r.gait_parameters[3]*=-1;r.gait_parameters[5]*=-1;
    })[3].error,/双向激励/);
    assert.match(mutate(frame(2),r=>r.flags|=16)[1].error,/保护/);
    assert.match(mutate(r=>frame(2)(r)&&r.uptime_ms>86500,r=>r.flags|=128)[1].error,/隔离/);
    assert.match(mutate(r=>frame(2)(r)&&r.uptime_ms>86500,r=>r.depth_error_m=[null])[1].error,/深度/);
    const bad=mutate(r=>r.action==='state'&&r.detail.includes('session=5 reason=motion_complete'),
      r=>r.detail=r.detail.replace('motion_complete','manual_stop'));
    assert.match(bad[4].error,/停机/);assert.match(bad[5].error,/相邻/);
    assert.equal(bad[4].stop_reason,'manual_stop');
    assert.match(mutate(r=>r.action==='probe_window'&&r.detail.startsWith('session=5 '),
      r=>r.detail=r.detail.replace(/prediction=\S+/,'prediction=20'))[4].error,/预测/);
    assert.match(mutate(r=>r.action==='yaw_probe'&&r.detail.startsWith('session=5 '),
      r=>r.detail=r.detail.replace('reason=0','reason=7'))[4].error,/拟合/);
    assert.match(mutate(r=>r.action==='motion_envelope'&&r.detail.startsWith('session=6 '),
      r=>r.detail=r.detail.replace('source=5','source=1'))[5].error,/锚点/);
    assert.match(mutate(r=>r.action==='motion_envelope'&&r.detail.startsWith('session=6 '),
      r=>r.detail=r.detail.replace(/ref_hz=\S+/,'ref_hz=1.4'))[5].error,/锚点/);
    assert.match(mutate(r=>r.action==='yaw_probe_fit'&&r.detail.startsWith('session=4 '),
      r=>r.detail=r.detail.replace(/test=\S+/,'test=3'))[3].error,/拟合/);
    assert.match(mutate(r=>frame(6)(r)&&r.uptime_ms>296000,r=>delete r.yaw_bias_dps)[5].error,/反馈/);
  });
}
