import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {archive} from './web/fin-mapping.js';
import {forwardFixture} from './test_forward_fixture.mjs';
import {forwardSessions,measureTrack} from './web/forward-track.js';
import {sequence,trialDraft,trialShape,probeDraft,probeResult,readExport,recordSheet,register} from './web/yaw-registration.js';

test('trial 5 requires a stopped adjacent reversed pair and valid readback',()=>{
  for(const axis of ['EQ','DW']){
    const c=probeDraft({unified_depth_kp:.8,unified_frequency_max_hz:1.5},axis);
    assert.equal(c.unified_identification_mode,2);assert.equal(c.unified_yaw_response_dps,0);
    assert.equal(c.unified_yaw_disable_eq,axis==='DW');assert.equal(c.unified_yaw_disable_dw,axis==='EQ');
    assert.ok(c.autonomous&&c.depth_hold&&!c.inertial_assist&&!c.unified_adaptation&&!c.forward_force_n);
    const p={state:3,step:19,reason:0,current:true,axis,session:8,previous_session:7,reverse:false,
      revision:9,stop_revision:10,response_dps:-10,previous_response_dps:-11,paired_response_dps:-10.5,
      lag_s:.28,bias_dps:1,test_rms:.8,train_rms:.6,min_hz:.94,max_hz:1.02,rest_ms:0};
    const b={yaw_controller_id:'heading-recheck-20261218',yaw_probe_protocol:'r66_probe_v1',boot_id:3,
      device_id:'mock',session_id:8,parameter_revision:10,active:false,pwm_enabled:false,
      pool_trial_id:5,pool_trial_state:'complete',yaw_probe:p};
    assert.equal(probeResult(b,axis).response,-10.5);
    for(const change of [{session_id:10},{yaw_probe_protocol:null},{active:true},{pwm_enabled:true},{parameter_revision:11}])
      assert.throws(()=>probeResult({...b,...change},axis));
    for(const change of [{reason:5},{state:4},{test_rms:3},{min_hz:NaN},{previous_session:5},{reverse:true},
        {current:false},{previous_response_dps:11},{paired_response_dps:10.5},{stop_revision:0},{step:18}])
      assert.throws(()=>probeResult({...b,yaw_probe:{...p,...change}},axis));
    assert.ok(!probeResult({...b,pool_trial_state:'centering'},axis).response);
    assert.ok(!probeResult({...b,yaw_probe:{...p,previous_session:0,previous_response_dps:0,paired_response_dps:0}},axis).response);
  }
});

test('short window requires a reverse prediction, matching frequency and its own pair',()=>{
  const p={state:3,step:8,cycles:8,reason:0,current:true,axis:'DW',session:7,previous_session:6,
    reverse:true,revision:9,stop_revision:10,response_dps:10,previous_response_dps:11,paired_response_dps:10.5,
    lag_s:.28,bias_dps:1,test_rms:.8,train_rms:.6,min_hz:.94,max_hz:1.02,rest_ms:0,
    baseline_dps:-2,mean_hz:1,peak_depth_m:.03,peak_tilt_deg:13,peak_speed_mps:.042,previous_hz:1.02,prediction_rms:2};
  const b={yaw_controller_id:'heading-recheck-20261218',yaw_probe_protocol:'r66_probe_v1',
    yaw_window_protocol:'r66_window_v1',boot_id:3,device_id:'mock',session_id:7,parameter_revision:10,
    active:false,pwm_enabled:false,pool_trial_id:6,pool_trial_state:'complete',yaw_probe:p};
  const read=change=>probeResult({...b,yaw_probe:{...p,...change}},'DW',6);
  assert.equal(read({}).response,10.5);
  assert.throws(()=>probeResult(b,'DW',5));
  assert.throws(()=>probeResult({...b,yaw_window_protocol:null},'DW',6));
  const first={previous_session:0,previous_response_dps:0,paired_response_dps:0,prediction_rms:0,previous_hz:0};
  assert.match(read(first).message,/待反序/);
  for(const change of [{cycles:19},{step:6},{prediction_rms:null},{prediction_rms:2.21},{prediction_rms:-1},
        {previous_hz:.94},{mean_hz:1.08},{baseline_dps:3.1},{...first,response_dps:5.9},
        {previous_response_dps:-11},{previous_session:5},{state:6},{peak_depth_m:.081},{peak_speed_mps:NaN}])
    assert.throws(()=>read(change));
  assert.throws(()=>read({step:2,state:4,reason:11}),/未施加差动/);
  assert.throws(()=>read({state:4,reason:13}),/反序预测/);
  const neutral={...p,...first,step:6,cycles:6,state:6,reverse:false,response_dps:0};
  const support=change=>probeResult({...b,pool_trial_id:7,yaw_probe:{...neutral,...change}},'DW',7);
  assert.match(support({}).message,/零差动检查通过/);
  assert.equal(support({}).response,undefined);
  assert.match(support({peak_tilt_deg:120,peak_pitch_deg:4}).message,/零差动检查通过/);
  assert.throws(()=>support({peak_tilt_deg:120,peak_pitch_deg:16}));
  for(const change of [{state:3},{reverse:true},{response_dps:1},{previous_session:6},{paired_response_dps:1},
        {peak_tilt_deg:16},{peak_depth_m:.041},{peak_speed_mps:.051},{min_hz:.83},{baseline_dps:3.2}])
    assert.throws(()=>support(change));
});

function fixture(axis,response){
  const header={...archive,type:'header',kind:'dumbo_board_movement_log',schema:1,device_id:'mock',boot_id:7,
    sample_hz:50,sample_first:1,sample_end:2700,
    pwm_semantics:'commanded_pulse_us_not_measured_angle',yaw_controller_id:'heading-cycle-20261218'};
  const rows=[header];
  for(const [i,sign] of sequence.entries()){
    const session=i+1,base=session*20000;
    const event=(at,action,detail)=>rows.push({type:'event',action,result:0,uptime_ms:base+at,detail:'session='+session+' '+detail});
    event(0,'motion_config','rev='+session);
    event(0,'motion_load','adapt=0');
    event(0,'motion_mapping','ch=1/0/4/3 dir=-1/-1/-1/-1 center=1500/1500/0/1500/1500 flap=120.0 span=1000/1000/1000/1000');
    event(0,'motion_envelope','identification=1 shape=locked feedback=none attitude=off yaw=off');
    event(0,'state','pwm=1 motion=1 reason=motion_running');
    event(6000,'state','pwm=1 motion=0 reason=motion_centering');
    event(8000,'state','pwm=0 motion=0 reason=motion_complete');
    for(let j=0;j<300;j++){
      const phase_rad=(j%50)/50*2*Math.PI, gait_parameters=trialShape(axis,sign);
      const angles=globalThis.UnifiedMotion.angles(gait_parameters,phase_rad);
      const pwm_us=Array(5).fill(null);
      [1,0,4,3].forEach((ch,j)=>pwm_us[ch]=Math.round(1500-1000*angles[j]/(j%2?60:90)));
      const r=1+sign*response, t=Math.max(0,j-100)/50;
      rows.push({type:'sample',uptime_ms:base+20*j,seq:i*300+j+1,session,revision:session,
        controller_id:3,identification_mode:1,bench_force_frame:true,heading_gate:false,flags:39,
        yaw_eq_prior_enabled:axis==='EQ',yaw_dw_prior_enabled:axis==='DW',missed_deadlines:0,
        phase_rad,gait_parameters,pwm_us,allocation_flags:49152,frequency_hz:1,forward_request_n:0,
        ramp:[1],yaw_feedback:[0],target_wrench:[0,0,0,0,0],imu_age_ms:[4],
        rate_dps:[0,0,t?r:0],rpy_deg:[0,0,(539+r*t)%360-180],raw_gyro_dps:[0,0,t?r:0]});
    }
  }
  return withObservations(readExport(rows.map(x=>JSON.stringify(x)).join('\n')),axis);
}
function withObservations(data,axis){
  const sheet=recordSheet(data,axis);
  Object.assign(sheet,{assembly_unchanged:true,calibration_id:'fixture',net_weight_n:.08,wrist:'拆腕'});
  for(const run of sheet.runs){
    const start=run.state_events_ms[0];
    Object.assign(run,{start_ack_ms:start,stop_ack_ms:start+8000,release_ms:start+1500,clear_until_ms:start+5800,
      depth_start_m:1,depth_end_m:1.03,video_release_s:1.5,alignment_error_ms:10,contact_free:true,
      angles_checked:true,depth_source:'fixture',video_id:'fixture'});
  }
  return {data,sheet};
}
// Optional stdin from test_yaw_pipeline.py. Never write a simulated pool log.
if(process.argv[2]==='--board-pages'){
  const input=readFileSync(0,'utf8'),axis=process.argv[3];
  test('production firmware pages and station export: '+axis,()=>{
    const {data,sheet}=withObservations(readExport(input),axis);
    assert.equal(data.header.device_id,'test');
    assert.equal(data.header.sample_end,2700);
    const result=register(data,sheet);
    assert.ok(Math.abs(result.response-(axis==='EQ'?8:-11))<1e-3);
  });
}
test('single-channel drafts do not modify installation or arm an adaptive loop',()=>{
  const c={direction:[-1,-1,-1,-1],unified_yaw_response_dps:10};
  const draft=trialDraft(c,'DW',-1);
  assert.equal(draft.unified_identification_gait[3],-.02);
  assert.equal(draft.unified_yaw_response_dps,0);
  assert.equal(draft.unified_yaw_disable_eq,true);
  assert.deepEqual(c,{direction:[-1,-1,-1,-1],unified_yaw_response_dps:10});
});
test('fixed trials cannot inherit recovery, only known controller exports pass',()=>{
  const c={unified_yaw_recovery:true,unified_cruise_refine:true,unified_yaw_recheck:true};
  const draft=trialDraft(c,'EQ',1);
  assert.equal(draft.unified_yaw_recovery,false);
  assert.equal(draft.unified_yaw_recheck,false);
  assert.equal(draft.unified_cruise_refine,false);
  const {log}=forwardFixture();
  assert.equal(forwardSessions(readExport(log.replace('heading-cycle-','heading-recovery-')))[0],9);
  assert.equal(forwardSessions(readExport(log.replace('heading-cycle-','heading-recheck-')))[0],9);
  assert.throws(()=>readExport(log.replace('heading-cycle-','unknown-')));
});
test('forward diagnostics use the same camera interval and never fill old data with zeros',()=>{
  const {data,sheet}=forwardFixture(true);
  const [a,b]=measureTrack(data,sheet).levels;
  assert.ok(Math.abs(a.effective_request_mn-120)<1e-6);
  assert.equal(a.lost_pct,0);
  assert.equal(b.capped_pct,100);
  assert.equal(b.refined_pct,null);
  assert.equal(b.lost_pct,100*(100/251));
  assert.ok(Math.abs(b.effective_request_mn-135*151/251)<1e-6);
  delete data.sessions.get(9).samples[1600+60].yaw_lost;
  assert.throws(()=>measureTrack(data,sheet),/记录不完整/);
});
test('recheck frames are distinct from losses and align with camera frames',()=>{
  const {data,sheet}=forwardFixture(true);
  data.header.yaw_controller_id='heading-recheck-20261218';
  const samples=data.sessions.get(9).samples;
  for(const r of samples)Object.assign(r,{yaw_recheck_enabled:true,yaw_recheck_state:r.yaw_lost?2:0,
    yaw_recheck_step:0,yaw_recheck_reason:0,yaw_recheck_ratio:0,yaw_recheck_drive_dps:r.yaw_lost?4:0});
  const [low,high]=measureTrack(data,sheet).levels;
  assert.equal(low.recheck_pct,0);assert.equal(high.recheck_pct,100*(100/251));
  delete samples[1700].yaw_recheck_reason;
  assert.throws(()=>measureTrack(data,sheet),/主动复核记录不完整/);
});
test('fixed camera track preserves backward travel, cross track and aligned depth and yaw',()=>{
  const {data,sheet}=forwardFixture();
  assert.deepEqual(forwardSessions(data),[9]);
  const [slow,fast]=measureTrack(data,sheet).levels;
  assert.equal(fast.lost_pct,null);
  assert.equal(fast.effective_request_mn,null);
  assert.equal(slow.along_mps,.1);
  assert.equal(fast.along_mps,-.2);
  assert.equal(fast.direction,'后退');
  assert.equal(slow.yaw_rms_deg,6);
  assert.ok(Math.abs(fast.depth_rms_m-.03)<1e-6);
  assert.ok(Math.abs(fast.cross_mps-.02)<1e-6);
  assert.ok(Math.abs(slow.max_abs_cross_m-.1)<1e-6);
  sheet.position_error_m=.26;
  assert.equal(measureTrack(data,sheet).levels[0].direction,'方向未分辨');
});
test('reject misaligned, uncalibrated, mixed or incomplete forward data',()=>{
  const {data,sheet,log}=forwardFixture();
  assert.throws(()=>readExport(log.slice(0,log.lastIndexOf('\n'))),/完整导出/);
  for(const mutation of [{boot_id:8},{wrist:'带腕'},{target_xy:[0,0]},{fixed_camera:false},
    {alignment_error_ms:31},{position_error_m:null},{session:10},{calibration_id:''}])
    assert.throws(()=>measureTrack(data,{...sheet,...mutation}));
  for(const mutation of [{contact_free:false},{points:sheet.levels[0].points},
    {points:sheet.levels[1].points.filter((_,i)=>i<7||i>10)}]){
    const broken=structuredClone(sheet);Object.assign(broken.levels[1],mutation);
    assert.throws(()=>measureTrack(data,broken));
  }
  for(const mutation of [{flags:119},{depth_error_m:[null]},{seq:0},{revision:55}]){
    const broken=structuredClone(data);Object.assign(broken.sessions.get(9).samples[202],mutation);
    assert.throws(()=>measureTrack(broken,sheet));
  }
});
test('opposite signs survive yaw wrap, interleaving and common drift',()=>{
  for(const [axis,response] of [['DW',-11],['EQ',8]]){
    const {data,sheet}=fixture(axis,response);
    const result=register(data,sheet);
    assert.ok(Math.abs(result.response-response)<1e-6);
  }
});
test('reject weak, clipped, unsynchronized, repeated or contaminated measurements',()=>{
  const weak=fixture('EQ',2);
  assert.throws(()=>register(weak.data,weak.sheet),/零漂/);
  const {data,sheet}=fixture('DW',8);
  for(const mutation of [{boot_id:8},{wrist:'带腕'},{source:'synthetic'}])
    assert.throws(()=>register(data,{...sheet,...mutation}));
  for(const mutation of [{contact_free:false},{session:2},{release_ms:22000},{depth_end_m:1.5},{stop_ack_ms:37000}]){
    const bad=structuredClone(sheet);Object.assign(bad.runs[0],mutation);
    assert.throws(()=>register(data,bad));
  }
  for(const mutation of [{flags:47},{imu_age_ms:[11]},{seq:0},{pwm_us:[0,0,0,0,0]},{raw_gyro_dps:[0,0,250]}]){
    const bad=structuredClone(data);Object.assign(bad.sessions.get(4).samples[210],mutation);
    assert.throws(()=>register(bad,sheet));
  }
});
