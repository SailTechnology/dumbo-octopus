// stdin is an unmodified station export of the host logger, never a live board.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {readWaterLog,forwardTrial} from './web/water-review.js';

const cases={
  PILOT16F:{trial:16,wrist:2,forward:80},
  GRASP16:{trial:16,wrist:2,forward:0},
  WRIST16:{trial:16,wrist:2,forward:0},
  VARIABLE16:{trial:16,wrist:2,forward:0},
  MNV15:  {trial:15,wrist:2,forward:100},
  MNV16:  {trial:16,wrist:1,forward:0},
  MNV16F: {trial:16,wrist:2,forward:80},
  FAST15: {trial:15,wrist:2,forward:100},
  FAST16F:{trial:16,wrist:2,forward:80},
};

function checkReview(name,input){
  const {trial,wrist,forward}=cases[name];
  const fast=name.startsWith('FAST'),strategy=fast?'r66-fast-v1':'r66-maneuver-v1';
  const cruise=trial===16&&forward>0;
  const {report,sessions}=readWaterLog(input);
  assert.equal(report.fixture,true);
  assert.equal(report.runs.length,1);
  const [run]=report.runs;
  assert.equal(run.error,undefined);
  assert.deepEqual(report.interruptions,[]);
  assert.equal(run.trial,trial);
  assert.equal(run.wrist,wrist);
  assert.equal(run.task.forward_pct,forward);
  assert.equal(forwardTrial(run),cruise);
  assert.equal(run.plan_id,17);
  if(name==='PILOT16F'){
    assert.equal(run.task.network.controller,'r66-pilot9-adaptive-v1');
    assert.equal(run.task.strategy,'r66-fast-v1');
    assert.equal(run.task.fast_stroke,true);
    assert.deepEqual([run.task.stroke_ratio,run.task.lift_ratio],[2,1.5]);
    assert.equal(run.coord,undefined);
    assert.equal(run.network.peak_evaluations,1);
    for(const tag of ['timing=pilot9-rate-v1','stroke_ratio=2','lift_ratio=1.5']){
      assert.ok(readWaterLog(input.replace(tag,tag+'bad')).report.runs[0].error);
    }
    console.log('PASS',name,run.frames,'network maneuver frames');
    return;
  }
  if(name==='GRASP16'){
    const t=run.task,{samples}=sessions.get(run.session);
    assert.equal(t.network.controller,'r66-pilot9-adaptive-v1');
    assert.equal(t.network.model,'sq35-nine-v1');
    assert.equal(t.min_hz,.2);
    assert.equal(t.wrist_grasp,true);
    const legacy=t.grasp_dwell_ms===undefined;
    assert.equal(t.wrist_reverse,legacy);
    if(!legacy)assert.ok([100,800].includes(t.grasp_dwell_ms));
    const [openUs,closedUs]=legacy?[2500,500]:[500,2500];
    assert.equal(t.wrist_assist,undefined);
    assert.equal(t.maneuver,undefined);
    assert.deepEqual([t.grasp_release_cm,t.grasp_close_ms,t.grasp_travel_cm,t.grasp_auto_release],[20,t.grasp_dwell_ms===100?1200:2000,80,false]);
    assert.equal(run.manual_stop,true);
    assert.deepEqual(run.wrist_range_us,[500,2500]);
    const rows=samples.filter(r=>r.control_ticks>0);
    const closed=rows.findIndex(r=>r.pwm_us[2]===closedUs);
    assert.ok(closed>0&&closed<rows.length-1);
    assert.equal(rows[0].pwm_us[2],openUs);
    assert.ok(rows.slice(0,closed).some(r=>r.pwm_us[2]!==openUs),'missing slow close');
    assert.ok(rows.slice(closed).every(r=>r.pwm_us[2]===closedUs),'unexpected release');
    assert.ok(rows.slice(0,closed).some(r=>r.gait_parameters[8]<0),'missing signed downstroke');
    assert.ok(rows[0].depth_target_m[0]>.2);
    assert.ok(Math.abs(rows.at(-1).depth_target_m[0]-.2)<.0001);
    for(const tag of ['water_network','water_grasp',legacy?'reverse=1':'reverse=0','auto=0']){
      assert.ok(readWaterLog(input.replace(tag,'missing')).report.runs[0].error,tag);
    }
    console.log('PASS',name,run.frames,'network grasp frames');
    return;
  }
  if(name==='WRIST16'||name==='VARIABLE16'){
    assert.equal(run.task.wrist_assist,true);
    assert.equal(run.task.wrist_hz,1);
    assert.equal(run.task.wrist_delay_s,name==='VARIABLE16'?3:1);
    assert.equal(run.task.wrist_aggression,75);
    assert.equal(run.task.wrist_variable,name==='VARIABLE16');
    if(run.task.wrist_variable){
      assert.equal(run.wrist_range_us[0],500);
      assert.ok(run.wrist_range_us[1]>500&&run.wrist_range_us[1]<2200);
    }else assert.deepEqual(run.wrist_range_us,[500,2200]);
    assert.equal(run.wrist_entry_s,null);
    assert.equal(run.manual_stop,true);
    assert.ok(readWaterLog(input.replace('water_wrist','missing')).report.runs[0].error);
    console.log('PASS',name,run.frames,'wrist frames');
    return;
  }
  assert.equal(run.task.maneuver,true);
  assert.equal(run.task.strategy,strategy);
  assert.equal(run.task.fast_stroke,fast?true:undefined);
  if(fast){
    assert.equal(run.task.stroke_ratio,2);
    assert.equal(run.task.lift_ratio,1.5);
  }
  assert.equal(run.coord.provider,'r66-zkr-v1');
  assert.equal(run.coord.source,'bare_zkr_shape');
  assert.equal(run.lock.online,true);
  assert.equal(run.online.balance_hz,null);
  assert.equal(run.manual_stop,true);
  assert.equal(run.stop_reason,'manual_control_stop');
  assert.equal(run.active_ms,9000);
  assert.equal(run.imu.distinct,450);
  assert.equal(run.pressure_hz,wrist===1?10:50);
  assert.equal(run.depth_trace.pressure.hz,run.pressure_hz);

  const {events,samples}=sessions.get(run.session);
  assert.equal(events.find(e=>e.action==='motion_envelope').fields.map,strategy);
  const paired=events.filter(e=>e.action==='maneuver_cfd');
  assert.equal(paired.length,1);
  assert.equal(paired[0].result,0);
  assert.equal(paired[0].fields.paired_sha,'f79804d470859a323b80af253c48483efabef12671f6be07748f63c410d1624f');
  assert.equal(run.task.model.paired_sha,paired[0].fields.paired_sha);
  assert.equal(samples.length,450);
  assert.equal(samples[0].control_ticks,0);
  const rows=samples.slice(1);
  assert.equal(run.frames,rows.length);
  assert.equal(run.maneuver.maneuver_frames,rows.length);
  for(const [key,bit] of [['turn',26],['brake',27],['boost',28],['depth_priority',29],['reverse_fallback',30]]){
    const count=rows.filter(r=>r.allocation_flags&(1<<bit)).length;
    assert.equal(run.maneuver[key+'_frames'],count);
    if(key!=='reverse_fallback')assert.ok(count>0,key);
  }
  assert.ok(rows.some(r=>r.gait_parameters[5]>0.5)&&rows.some(r=>r.gait_parameters[5]<-0.5));
  assert.ok(rows.some(r=>Math.abs(r.gait_parameters[5])>3.75));
  for(const r of rows){
    const {gait_parameters:q,target_wrench:target,allocation_residual:residual}=r;
    assert.ok(r.allocation_flags&(1<<25));
    const eqRamp=Math.max(0,Math.min(1,(Math.abs(q[5])-3.75)/2.25));
    const hzRamp=Math.max(0,Math.min(1,(r.frequency_hz-1.25)/.25));
    const extra=Math.max(0,.06*eqRamp*hzRamp-Math.abs(q[1]));
    assert.ok(Math.abs(q[3]+.02*q[5]+Math.sign(q[5])*extra)<=1e-5,'DW at seq '+r.seq);
    if(fast && !(r.allocation_flags&128)){
      const angles=globalThis.UnifiedMotion.angles(q,r.phase_rad,run.task.stroke_ratio);
      for(const [i,ch] of [1,0,4,3].entries()){
        const pwm=1500-angles[i]*r.ramp[0]/(i%2?.06:.09);
        assert.ok(Math.abs(pwm-r.pwm_us[ch])<.51,'PWM at '+r.seq+' ch='+ch+' '+pwm+' vs '+r.pwm_us[ch]);
      }
    }
    assert.ok(Math.abs(target[3]-q[5]/6-residual[3])<1e-5);
    assert.ok(Math.abs(target[4]-r.forward_request_n*r.forward_fraction)<1e-5);
    if(!cruise)assert.deepEqual([q[1],r.forward_request_n,r.forward_fraction],[0,0,0]);
  }
  if(cruise){
    assert.ok(rows.some(r=>r.gait_parameters[1]<0&&r.target_wrench[4]>0));
    assert.ok(rows.some(r=>r.forward_request_n>0&&r.forward_fraction===0));
  }

  // Corrupt a real nonzero post-slew sample, not the initial neutral frame.
  const lines=input.trimEnd().split('\n');
  const index=lines.findIndex(line=>Math.abs(JSON.parse(line).gait_parameters?.[5])>3.75);
  assert.ok(index>0);
  const reject=change=>{
    const row=JSON.parse(lines[index]),copy=lines.slice();
    change(row);copy[index]=JSON.stringify(row);
    assert.ok(readWaterLog(copy.join('\n')).report.runs[0].error);
  };
  reject(r=>{r.allocation_residual[3]=r.target_wrench[3]-r.gait_parameters[5]/3.75;});
  reject(r=>{r.gait_parameters[3]*=-1;});
  reject(r=>{r.allocation_flags&=~(1<<25);});
  if(fast){
    reject(r=>{r.gait_parameters[2]=r.gait_parameters[4]=.34;});
    if(!cruise)assert.ok(rows.some(r=>r.gait_parameters[2]>.015));
    for(const [from,to] of [['stroke_ratio=2','stroke_ratio=2.1'],['lift_ratio=1.5','lift_ratio=1.9'],
        ['timing=phase-v1','timing=other'],['water_timing','missing']]){
      assert.ok(readWaterLog(input.replace(from,to)).report.runs[0].error);
    }
  }
  for(const [from,to] of [['map='+strategy,trial===15?'map=r66-effort-v1':'map=r66-coord-v1'],
                          ['strategy='+strategy,fast?'strategy=r66-maneuver-v1':'strategy=r66-fast-v1'],
                          ['paired_sha=','paired_sha=bad'],
                          ['provider=r66-zkr-v1','provider=r66-cfd-first-v1']]){
    assert.ok(readWaterLog(input.replace(from,to)).report.runs[0].error);
  }
  console.log('PASS',name,JSON.parse(lines[0]).sample_transfer,run.frames,'maneuver frames');
}

if(process.argv[2]==='--board-pages')checkReview(process.argv[3],readFileSync(0,'utf8'));
