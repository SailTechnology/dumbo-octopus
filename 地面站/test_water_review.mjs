import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {execFileSync} from 'node:child_process';
import {readWaterLog,reviewWindow,noteEvidence,verdict,probeReason,worldAcceleration,waterWarning} from './web/water-review.js';
import {directFixture,onlineFixture} from './test_water_fixture.mjs';
import {stopReason} from './web/components/water.js';
import {checkPackage,matchesTask,fields} from './web/water-package.js';
import {c4Id,c4Sha,c5Id,c5Proof,c5Sha} from './web/water-review.js';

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

test('C5 accepts only the fixed open-wrist wide envelope and keeps beta explicit',()=>{
  const base=checkPackage(JSON.parse(readFileSync(new URL('./examples/water-hold-60s.json',import.meta.url))));
  const pkg={...base,trial_id:15,wrist:2,water_task:{
    ...base.water_task,a_deg:54.9,b_deg:54.9,w480_beta_pct:50,log_enabled:true
  }};
  assert.equal(checkPackage(pkg),pkg);
  assert.ok(matchesTask({id:15,wrist:2,weight_mn:70,w4_extra_um:680,task:{...pkg.water_task}},pkg));
  for(const patch of [
    {a_deg:55},{b_deg:55},{w480_beta_pct:101},{log_enabled:false},
    {c5_up_mn:319},{c5_up_mn:481},{c5_up_mn:undefined},{c5_up_mn:399.5},
    {maneuver:true},{wrist_assist:true}
  ])assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,...patch}}));
  assert.throws(()=>checkPackage({...pkg,wrist:1}));
  assert.throws(()=>checkPackage({...pkg,schema:'dumbo-water-task/v2'}));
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

test('maneuver examples round-trip; false is omitted and true requires V3 #15 or #16',()=>{
  for(const id of [15,16]){
    const pkg=checkPackage(JSON.parse(readFileSync(new URL('./examples/water-maneuver-'+id+'.json',import.meta.url))));
    const t=pkg.water_task;
    assert.deepEqual([pkg.trial_id,pkg.wrist,pkg.weight_mn,t.maneuver,t.ballast_g,t.min_hz,t.start_hz,t.max_hz,t.a_deg,t.b_deg],
      [id,2,70,true,30,.8,1,1.5,45,40]);
    assert.equal(id===15?t.yaw_kp:t.forward_pct,id===15?.085:80);
    const board={id,wrist:2,weight_mn:70,w4_extra_um:680,task:t};
    assert.ok(matchesTask(board,pkg));
    const off=checkPackage({...pkg,water_task:{...t,maneuver:false}});
    assert.ok(!Object.hasOwn(off.water_task,'maneuver'));
    assert.ok(matchesTask({...board,task:off.water_task},off));
    assert.ok(!matchesTask({...board,task:off.water_task},pkg));
    assert.ok(!matchesTask(board,off));
    for(const maneuver of [false,1,0,'true',null]){
      const task={...t,maneuver};
      assert.ok(!matchesTask({...board,task},pkg));
      if(maneuver!==false)assert.throws(()=>checkPackage({...pkg,water_task:task}),/机动/);
    }
    for(const trial_id of [10,11])assert.throws(()=>checkPackage({...pkg,trial_id,water_task:{...t,a_deg:30}}),/机动/);
    assert.throws(()=>checkPackage({...pkg,water_task:{...t,extra:true}}));
    const old={...pkg,schema:'dumbo-water-task/v2',trial_id:15,water_task:{...off.water_task,a_deg:33.75}};
    assert.equal(checkPackage(old),old);
    assert.throws(()=>checkPackage({...old,water_task:{...old.water_task,maneuver:true}}),/机动/);
  }
});

test('only the tagged V1 lift task accepts the logged S2 travel and absolute depth',()=>{
  for(const reverse of [0,1]){
    const {events,jsonl}=onlineFixture(16,0,false,2);
    const record={type:'event',action:'water_wrist',uptime_ms:20000,result:0,
      detail:'session=1 target_m=0.20 hz=1.00 close=20 hold=9 amp=85 reverse='+reverse};
    events.splice(7,0,record);
    const lines=jsonl().split('\n').map(s=>JSON.parse(s));
    const rows=lines.filter(e=>e.type==='sample');
    for(const r of rows){
      r.gait_parameters[8]=39;
      r.pwm_us[2]=reverse?2500:500;
    }
    const read=()=>readWaterLog(lines.map(o=>JSON.stringify(o)).join('\n')).report.runs[0];
    rows[42].pwm_us[2]=reverse?800:2200;
    const result=read();
    assert.equal(result.error,undefined);
    assert.equal(result.task.wrist_reverse,!!reverse);
    assert.equal(result.task.wrist_aggression,50);
    assert.equal(result.task.wrist_variable,false);
    const wrist=lines.find(e=>e.action==='water_wrist');
    wrist.detail=record.detail+' variable=1';
    assert.equal(read().task.wrist_variable,true);
    wrist.detail=record.detail+' variable=2';
    assert.match(read().error,/无级收腕/);
    wrist.detail=record.detail+' aggression=101';
    assert.match(read().error,/激进度/);
    wrist.detail=record.detail+' aggression=0';
    assert.equal(read().task.wrist_aggression,0);
    assert.deepEqual(result.wrist_range_us,reverse?[800,2500]:[500,2200]);
    rows[42].pwm_us[2]+=reverse?-1:1;
    assert.match(read().error,/脉宽/);
    rows[42].pwm_us[2]=1500;
    rows[42].depth_target_m=[1.05];
    assert.match(read().error,/目标/);
    rows[42].depth_target_m=[.20];
    for(const r of rows)r.gait_parameters[8]=43;
    lines.splice(lines.findIndex(e=>e.action==='water_wrist'),1);
    assert.match(read().error,/S2/);
  }
});

const networkMap='r66-pilot9-adaptive-v1';
const networkDetail='session=1 model=sq35-nine-v1 sha=016f844238b2fe0c7b393323f39b26a0d0545ba19c63527aeda175a86af11a9d';
const graspDetail='session=1 release_cm=20 close_ms=2000 travel_cm=80 auto=0 reverse=1';
const assistDetail='session=1 target_m=0.20 hz=1 close=20 hold=9 amp=85 reverse=1 aggression=75';

function networkFixture(id=16,wrist=2,forward=0){
  const lines=onlineFixture(id,forward,false,wrist).jsonl().split('\n').map(s=>JSON.parse(s))
    .filter(e=>e.action!=='coord_model');
  const rows=lines.filter(e=>e.type==='sample');
  const event=action=>lines.find(e=>e.action===action);
  const add=(action,detail)=>{
    const e={type:'event',action,detail,result:0,uptime_ms:20000};
    lines.splice(lines.indexOf(rows[0]),0,e);
    return e;
  };
  const env=event('motion_envelope'),task=event('water_task'),setup=event('water_setup');
  env.detail=env.detail.replace(/map=\S+/,'map='+networkMap);
  task.detail=task.detail.replace('hz=0.8','hz=0.2').replace(/ab=\S+/,'ab='+(id===11?35:42)+'/40');
  setup.detail=setup.detail.replace('plan=8','plan=17')+' maneuver=0';
  const network=add('water_network',networkDetail);
  for(const r of rows)Object.assign(r,{
    gait_parameters:[1,1.31,.71,1.18,.82,5,-3,0,-22,-30,12,0],allocation_flags:1,allocation_evaluations:1,
    target_wrench:[0,0,-.06,.004,.02],predicted_wrench:[.015,0,-.05,0,0,-.003],
    allocation_residual:[0,0,-.01,.007,.005],adaptive_parameters:[0,0,0,0,0],depth_integral_force_n:[-.12],
  });
  const jsonl=()=>lines.map(JSON.stringify).join('\n');
  const read=()=>readWaterLog(jsonl()).report.runs[0];
  return {rows,env,config:event('motion_config'),task,setup,network,add,jsonl,read};
}

test('C5 log requires the wide proof, fixed S2, exact pulse caps and beta',()=>{
  const {task,rows,network,setup,read}=networkFixture();
  task.detail=task.detail.replace('ab=42/40','ab=54.9/54.9');
  network.detail=`session=1 model=${c5Id} sha=${c5Sha} beta=100`;
  setup.detail=setup.detail.replace(/proof=\S+/,'proof='+c5Proof);
  for(const r of rows)r.pwm_us[2]=500;
  const p=rows[12].pwm_us;
  p[0]=2415;p[1]=890;
  const run=read();
  assert.equal(run.error,undefined);
  assert.equal(run.task.network.beta_pct,100);
  p[0]++;assert.match(read().error,/PWM/);p[0]--;
  p[1]--;assert.match(read().error,/PWM/);p[1]++;
  for(const r of rows)r.pwm_us[2]=1500;
  assert.match(read().error,/S2/);
  for(const r of rows)r.pwm_us[2]=500;
  setup.detail=setup.detail.replace(c5Proof,'wrong');
  assert.match(read().error,/包络/);
  network.detail='session=1 model=r66-c5-open-v1 sha=f52843d8a2647c0b9de1bb971bb54b4fe2bdc68ef5d57c7719dbffe866183c0b beta=100';
  setup.detail=setup.detail.replace('wrong','66afb371c70f1b1bd3d3f8984f339ac6ac2874ede5d429c21d80890f94293af7');
  assert.equal(read().task.network.beta_pct,100);
});

test('network #10/11/15/16 lower only min_hz; legacy logs retain the 0.8 Hz floor',()=>{
  assert.deepEqual([fields.min_hz[1],fields.min_hz[4],fields.start_hz[1],fields.max_hz[1]],[.2,.2,.8,.8]);
  for(const id of [10,11,15,16])for(const wrist of [1,2]){
    const {task,rows,config,read}=networkFixture(id,wrist,id===16?80:0);
    const r=rows[12],q=r.gait_parameters,limit=wrist===1?47.5:id===11?37.5:46;
    r.frequency_hz=q[0]=.2;
    q[8]=-30;q[5]=2;q[6]=32-limit;
    const run=read();
    assert.equal(run.error,undefined,id+'/'+wrist);
    assert.equal(run.task.network.controller,networkMap);
    assert.equal(run.task.min_hz,.2);
    assert.equal(run.online.balance_hz,null);
    assert.equal(run.support,undefined);
    assert.equal(run.coord,undefined);
    assert.deepEqual(run.network.predicted_forward_mn,[15,15]);
    assert.ok(Math.abs(run.network.tail_z_residual_mn-10)<1e-9);
    q[6]-=.01;assert.match(read().error,/包络/);q[6]=0;
    r.frequency_hz=q[0]=.19;assert.match(read().error,/拍频/);
    r.frequency_hz=q[0]=1;
    const detail=task.detail;
    for(const hz of ['0.19/1/1.5','0.2/0.79/1.5','0.2/0.79/0.79','0.9/0.8/1','0.2/1/1.51']){
      task.detail=detail.replace('0.2/1/1.5',hz);assert.match(read().error,/参数越界/);
    }
    task.detail=detail.replace('0.2/1/1.5','0.8/0.8/1.5');assert.equal(read().error,undefined);
    task.detail=detail.replace('0.2/1/1.5','0.2/0.8/0.8');
    config.detail=config.detail.replace('fmax=1.5','fmax=0.8');
    for(const row of rows)row.frequency_hz=row.gait_parameters[0]=.8;
    assert.equal(read().error,undefined);
  }
  const old=onlineFixture(16,0,false);
  const task=old.events.find(e=>e.action==='water_task');
  task.detail=task.detail.replace('hz=0.8','hz=0.2');
  assert.match(old.read().error,/参数越界/);
});

test('network model provenance and signed V1 wrench layout are mandatory, even with a strategy',()=>{
  const {add,env,network,setup,read,rows}=networkFixture();
  const r=rows[40],q=r.gait_parameters;
  for(const strategy of ['r66-maneuver-v1','r66-fast-v1']){
    setup.detail=setup.detail.split(' maneuver=')[0]+' maneuver=1 strategy='+strategy;
    if(strategy==='r66-fast-v1'){
      assert.ok(read().error);
      add('water_timing',network.detail.split(' model=')[0]+' stroke_ratio=1.5 lift_ratio=1 timing=pilot9-rate-v1');
    }
    const run=read();
    assert.equal(run.error,undefined);
    assert.equal(run.task.strategy,strategy);
    assert.equal(!!run.task.fast_stroke,strategy==='r66-fast-v1');
    assert.equal(run.maneuver,undefined);
  }
  q[8]=q[10]=0;assert.equal(read().error,undefined);
  for(const [k,v] of [[0,1.01],[1,0],[2,-1],[3,0],[4,0],[7,1],[8,-42.01],[9,-29],[10,-.001],[10,40.01],[11,1]]){
    const before=q[k];q[k]=v;assert.match(read().error,/步态/);q[k]=before;
  }
  for(const [obj,k,v] of [[r,'allocation_flags',16384],[r,'allocation_evaluations',2],
    [r.target_wrench,0,.1],[r.predicted_wrench,3,.001],[r.predicted_wrench,5,.003],
    ...r.allocation_residual.map((v,i)=>[r.allocation_residual,i,v+.001])]){
    const before=obj[k];obj[k]=v;assert.match(read().error,/九参数网络/);obj[k]=before;
  }
  for(const detail of [networkDetail.replace('session=1','session=2'),networkDetail.replace('nine','other'),
    networkDetail.replace('sha=0','sha=1'),networkDetail+' model=sq35-nine-v1',networkDetail+' extra=1']){
    network.detail=detail;assert.ok(read().error,detail);
  }
  network.detail=networkDetail;
  network.result=-1;assert.match(read().error,/冲突/);network.result=0;
  env.detail=env.detail.replace(networkMap,'r66-fast-v1');assert.match(read().error,/控制器/);
  env.detail=env.detail.replace('r66-fast-v1',networkMap);
  const extra=add('water_network',networkDetail);assert.match(read().error,/冲突/);
  for(const action of ['coord_model','coord_data','coord_reference','coord_assets','maneuver_cfd']){
    extra.action=action;assert.match(read().error,/旧模型/);
  }
});

test('network hold and both wrist assists keep fixed depth, direction and sweep limits',()=>{
  for(const variable of [0,1]){
    const {add,rows,read}=networkFixture();
    assert.equal(read().error,undefined);
    const w=add('water_wrist',assistDetail+' variable='+variable);
    for(const reverse of [0,1]){
      w.detail=w.detail.replace(/reverse=\d/,'reverse='+reverse);
      for(const r of rows)r.pwm_us[2]=reverse?2500:500;
      rows[9].pwm_us[2]=reverse?800:2200;
      const run=read();
      assert.equal(run.error,undefined);
      assert.equal(run.task.wrist_reverse,!!reverse);
      assert.equal(run.task.wrist_variable,!!variable);
      rows[9].gait_parameters[8]=-35;assert.match(read().error,/包络/);rows[9].gait_parameters[8]=-22;
      rows[9].depth_target_m=[.3];assert.match(read().error,/目标深度/);rows[9].depth_target_m=[.2];
    }
  }
});

test('W480 full stroke only accepts the swept box while S2 is moving',()=>{
  const {task,rows,network,setup,add,read}=networkFixture();
  const pkg=checkPackage(JSON.parse(readFileSync(new URL('./examples/water-w480-full-16.json',import.meta.url))));
  assert.equal(pkg.water_task.w480_wrist_hz,1);
  assert.equal(pkg.water_task.w480_delay_s,5);
  for(const w480_delay_s of [0,16,1.5,true,'5',null])
    assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,w480_delay_s}}),/不应期/);
  for(const patch of [{forward_pct:1},{w480_wrist_hz:1.1},{wrist_amp_pct:80},{stop_at_end:1}])
    assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,...patch}}));
  task.detail=task.detail.replace('ab=42/40','ab=54.9/54.9');
  network.detail=`session=1 model=${c5Id} sha=${c5Sha} beta=50`;
  setup.detail=setup.detail.replace(/proof=\S+/,'proof='+c5Proof);
  const wrist=add('water_wrist','session=1 target_m=0.20 hz=1.00 close=32 hold=10 amp=100 reverse=0 aggression=50 variable=1 delay_s=1');
  for(const r of rows)r.pwm_us[2]=500;
  rows[80].pwm_us[2]=2500;
  assert.equal(read().task.w480_wrist_hz,1);
  wrist.detail=wrist.detail.replace('delay_s=1','delay_s=8');
  assert.equal(read().task.w480_delay_s,8);
  wrist.detail=wrist.detail.replace('delay_s=8','delay_s=1');
  rows[80].gait_parameters[10]=41;
  assert.match(read().error,/Flap/);
  rows[80].gait_parameters[10]=40;
  wrist.detail=wrist.detail.replace('amp=100','amp=85');
  assert.match(read().error,/整拍/);
});

test('W480 lift uses the narrow grasp envelope and binds each marked frame to a closed command',()=>{
  const {add,rows,read}=networkFixture();
  add('water_grasp',graspDetail.replace('reverse=1','reverse=0'));
  add('water_contact','session=1 min_cm=3 recent_ms=1500 down_mm_s=16 stop_mm_s=14 dwell_ms=100 band_mm=5 drift_mm=4 break_mm_s=20 margin_cm=3');
  for(const r of rows)r.pwm_us[2]=500;
  const r=rows[100];
  r.pwm_us[2]=2500;
  r.allocation_flags+=2**31;
  assert.match(read().error,/W480/);
  const e=add('water_grasp_lift',`session=1 model=${c5Id} sha=${c5Sha} beta=50`);
  assert.equal(read().grasp.w480_frames,1);
  r.pwm_us[2]=2200;
  assert.match(read().error,/闭合/);
  r.pwm_us[2]=2500;
  e.detail=e.detail.replace(c5Sha,'invalid');
  assert.match(read().error,/模型/);
});

test('GRASP16 tracks changing targets and closed S2 commands, not measured contact or capture',()=>{
  const {add,rows,read,jsonl}=networkFixture();
  const g=add('water_grasp',graspDetail);
  for(const [i,r] of rows.entries()){
    r.pwm_us[2]=2500-20*Math.min(100,Math.max(0,i-10));
    r.depth_target_m=[i<10?1.1:i<120?.45:.2];
    r.depth_m=[i<10?.30+.015*i:i<120?.45:Math.max(.2,.45-.01*(i-120))];
    r.depth_error_m=[r.depth_m[0]-r.depth_target_m[0]];
  }
  const run=read();
  assert.equal(run.error,undefined);
  assert.equal(run.grasp.last_s2_us,500);
  assert.equal(run.grasp.last_target_cm,20);
  assert.ok(Number.isFinite(run.depth_trace.last_second_error_cm));
  assert.match(verdict(run),/闭合指令.*不能确认/);
  assert.throws(()=>noteEvidence(run,rows,{video:'clip',contact_free:true}),/抓取/);
  const output=execFileSync(process.execPath,['test_water_maneuver_pipeline.mjs','--board-pages','GRASP16'],
    {cwd:new URL('.',import.meta.url),input:jsonl(),encoding:'utf8'});
  assert.match(output,/PASS GRASP16/);
  for(const us of [499,2501,1500.5,null]){
    rows[1].pwm_us[2]=us;assert.match(read().error,/S2/);
  }
  rows[1].pwm_us[2]=2500;
  rows[5].gait_parameters[8]=35;assert.match(read().error,/包络/);rows[5].gait_parameters[8]=-22;
  rows[9].depth_error_m=[0];assert.match(read().error,/深差/);rows[9].depth_error_m=[rows[9].depth_m[0]-1.1];
  g.detail=graspDetail.replace('reverse=1','reverse=0');
  for(const r of rows)r.pwm_us[2]=3000-r.pwm_us[2];
  assert.equal(read().task.wrist_reverse,false);
  assert.match(verdict(read()),/闭合指令/);
  const detail='session=1 min_cm=3 recent_ms=1500 down_mm_s=12 stop_mm_s=6 dwell_ms=800 band_mm=5 drift_mm=3 break_mm_s=20 margin_cm=3';
  const contact=add('water_contact',detail);
  assert.equal(read().task.grasp_dwell_ms,800);
  assert.equal(read().task.grasp_break_mm_s,20);
  assert.match(execFileSync(process.execPath,['test_water_maneuver_pipeline.mjs','--board-pages','GRASP16'],
    {cwd:new URL('.',import.meta.url),input:jsonl(),encoding:'utf8'}),/PASS GRASP16/);
  contact.detail=detail.replace('dwell_ms=800','dwell_ms=0');
  assert.match(read().error,/接触判定/);
  contact.detail=detail;
  for(const r of rows)r.pwm_us[2]=3000-r.pwm_us[2];
  g.detail=graspDetail.replace('auto=0','auto=1');
  assert.equal(read().task.grasp_auto_release,true);
  for(const [from,to] of [['auto=0',''],['auto=0','auto=2'],['reverse=1','reverse=2'],['cm=20','cm=9'],
    ['cm=20','cm=101'],['ms=2000','ms=999'],['ms=2000','ms=6001'],['cm=80','cm=80.5'],['cm=80','cm=201'],
    ['auto=0','auto=1 auto=0'],['session=1','session=2']]){
    g.detail=graspDetail.replace(from,to);assert.ok(read().error,to);
  }
  g.detail=graspDetail;
  add('water_wrist',assistDetail);assert.match(read().error,/抓取/);
});

test('historical stop records remain readable',()=>{
  assert.match(stopReason({pool_trial_reason:'water_tilt',reason:'idle'}),/20°.*water_tilt/);
  assert.match(stopReason({reason:'water_pitch'}),/^俯仰达到 20°.*water_pitch/);
  assert.match(stopReason({reason:'water_rate'}),/航向速率超限或无效/);
  assert.match(stopReason({reason:'water_sensor'}),/采样异常/);
  assert.match(stopReason({reason:'idle'}),/未取得/);
});

test('maneuver #15 and #16 validate full stroke, signed yaw, speed and Z/K/R allocation',()=>{
  for(const [id,forward] of [[15,0],[16,0],[16,80]]){
    const {read,mutate,events}=onlineFixture(id,forward);
    const r=read();
    assert.equal(r.error,undefined);
    assert.equal(r.task.maneuver,true);assert.equal(r.task.strategy,'r66-maneuver-v1');
    assert.equal(r.coord.provider,'r66-zkr-v1');assert.equal(r.coord.source,'bare_zkr_shape');
    assert.equal(r.online.balance_hz,null);
    assert.ok(Math.abs(r.coord.tail_z_residual_mn-25.921539)<.00001);
    assert.ok(Math.abs(r.coord.predicted_forward_mn[0]-44.30127)<.00001);
    assert.equal(r.manual_stop,true);
    assert.deepEqual(r.maneuver,{maneuver_frames:150,turn_frames:1,brake_frames:1,boost_frames:1,depth_priority_frames:1,reverse_fallback_frames:1});
    assert.equal(mutate(f=>{
      f.gait_parameters[5]*=-1;f.gait_parameters[3]*=-1;
      f.yaw_channel_command=f.target_wrench[3]=-.6;f.allocation_residual[3]=.2;
    }).error,undefined);
    assert.match(mutate(f=>{f.allocation_flags&=~(1<<25);}).error,/机动/);
    assert.match(mutate(f=>{f.gait_parameters[3]=-.144;}).error,/EQ/);
    assert.match(mutate(f=>{f.gait_parameters[5]=4.81;f.gait_parameters[3]=-.02*4.81;}).error,/EQ/);
    assert.match(mutate(f=>{f.yaw_channel_command=.8;}).error,/航向指令/);
    assert.match(mutate(f=>{f.allocation_residual[3]=.6-4.8/3.75;}).error,/残差/);
    assert.match(mutate(f=>{f.allocation_residual[2]=.07-.06;}).error,/残差/);
    assert.match(mutate(f=>{f.allocation_residual[2]=.07-.03673205;}).error,/残差/);
    assert.match(mutate(f=>{f.allocation_residual[4]+=.01;}).error,/残差/);
    assert.match(mutate(f=>{f.rpy_deg[0]*=-1;}).error,/残差/);
    assert.match(mutate(f=>{f.allocation_evaluations=48;}).error,/求解次数/);
    assert.match(mutate(f=>{f.allocation_flags&=~16384;}).error,/先验/);
    for(const amp of [29.9,41.21])assert.match(mutate(f=>{f.gait_parameters[8]=amp;}).error,/逐侧/);
    // At 42 degrees, 1.5 Hz and EQ=4.8 the new K slope fits unless cruise warp is added.
    const folded=onlineFixture(id,forward,true,1);
    assert.equal(folded.mutate(f=>{f.gait_parameters[8]=42;}).error,undefined);
    const fast=folded.mutate(f=>{
      f.frequency_hz=f.gait_parameters[0]=1.5;f.gait_parameters[8]=42;
      f.gait_parameters[3]=forward?-.096:-.124;
    });
    if(forward)assert.match(fast.error,/角速度/);else assert.equal(fast.error,undefined);
    if(id===16){
      assert.equal(!!mutate(f=>{f.gait_parameters[10]=35;}).error,!forward);
    }else{
      for(const [k,v] of [[1,.01],[9,-31],[10,39],[4,.01],[6,1],[11,1]])
        assert.match(mutate(f=>{f.gait_parameters[k]=v;}).error,/步态/);
    }
    const task=events.find(e=>e.action==='water_task');
    task.detail=task.detail.replace('/80 fwd','/100 fwd');
    for(const sign of [-1,1]){
      assert.equal(mutate(f=>{
        f.gait_parameters[5]=6*sign;f.gait_parameters[3]=-.12*sign;
        f.yaw_channel_command=f.target_wrench[3]=sign;f.allocation_residual[3]=0;
      }).error,undefined);
    }
    assert.match(mutate(f=>{f.gait_parameters[5]=6.01;f.gait_parameters[3]=-.1202;}).error,/EQ/);
  }
});

test('paired CFD DW uses both ramps and subtracts common warp before applying the EQ sign',()=>{
  for(const id of [15,16]){
    const {events,mutate}=onlineFixture(id,id===16?80:0);
    const task=events.find(e=>e.action==='water_task');
    task.detail=task.detail.replace('/80 fwd','/100 fwd');
    const sample=(hz,eq,w,dw)=>mutate(f=>{
      const q=f.gait_parameters;
      q[0]=f.frequency_hz=hz;q[1]=w;q[3]=dw;q[5]=eq;
      f.allocation_residual[3]=f.target_wrench[3]-eq/6;
    });
    const cases=[
      [1.5,0,0,0],[1.5,3.75,0,-.075],[1.25,6,0,-.12],[1.1,6,0,-.12],
      [1.375,4.875,0,-.1125],[1.5,6,0,-.18]
    ];
    if(id===16)cases.push([1.375,4.875,-.01,-.1025],[1.375,4.875,-.015,-.0975],
      [1.375,4.875,-.03,-.0975],[1.5,6,-.025,-.155],[1.5,6,-.06,-.12]);
    for(const [hz,eq,w,dw] of cases)for(const sign of [-1,1]){
      assert.equal(sample(hz,eq*sign,w,dw*sign).error,undefined,[id,hz,eq*sign,w].join('/'));
    }
    assert.equal(sample(1.5,6,0,-.18+9e-6).error,undefined);
    assert.match(sample(1.5,6,0,-.18+11e-6).error,/EQ 与 DW/);
    assert.match(sample(1.5,6,0,-.12).error,/EQ 与 DW/);
    assert.match(sample(1.25,-6,0,.18).error,/EQ 与 DW/);
    if(id===16)assert.match(sample(1.5,6,-.025,-.18).error,/EQ 与 DW/);
  }
});

test('both maneuver trials require a unique Z/K/R model and matching CFD provenance',()=>{
  for(const id of [15,16]){
    const {read,events}=onlineFixture(id);
    const sha='f79804d470859a323b80af253c48483efabef12671f6be07748f63c410d1624f';
    assert.equal(read().task.model.paired_sha,sha);
    for(const action of ['coord_model','coord_data','coord_reference','coord_assets','maneuver_cfd']){
      const index=events.findIndex(e=>e.action===action);
      const [e]=events.splice(index,1);
      assert.match(read().error,/事件缺失/);
      events.splice(index,0,e,e);
      assert.match(read().error,/冲突/);
      events.splice(index,1);
    }
    const paired=events.find(e=>e.action==='maneuver_cfd'),savedDetail=paired.detail;
    paired.result=-1;assert.match(read().error,/事件缺失或冲突/);paired.result=0;
    for(const detail of ['session=2 paired_sha='+sha,'session=1','session=1 paired_sha='+sha.slice(0,-1)+'0',
      'session=1 paired_sha='+sha.toUpperCase(),savedDetail+' paired_sha='+sha,savedDetail+' other=1']){
      paired.detail=detail;assert.ok(read().error,detail);
    }
    paired.detail=savedDetail;
    const old=onlineFixture(id,0,false);
    assert.equal(old.read().task.model?.paired_sha,undefined);
    old.events.push(paired);assert.match(old.read().error,/机动/);
    for(const [action,from,to] of [
      ['motion_envelope','map=r66-maneuver-v1','map=r66-effort-v1'],
      ['motion_envelope','map=r66-maneuver-v1','map=r66-coord-v1'],
      ['coord_model','r66-zkr-v1','r66-cfd-first-v1'],['coord_model','bare_zkr_shape','cfd_bare_plus_delta'],
      ['coord_model','r66-zkr-v1','r66-zkr-v1=other'],
      ['coord_model','r66-zkr-v1','old provider=r66-zkr-v1'],
      ['coord_model','sz=1.2','sz=1'],['coord_model','ref=','ref=bad'],
      ['coord_data','data_sha=','data_sha=bad'],['coord_reference','cfd_ref_sha=','cfd_ref_sha=bad'],
      ['coord_assets','geometry=','geometry=bad'],['coord_assets','motion=','motion=bad']
    ]){
      const event=events.find(e=>e.action===action),saved=event.detail;
      event.detail=saved.replace(from,to);
      assert.ok(read().error,from);event.detail=saved;
    }
  }
});

test('neither partial, conflicting nor duplicated strategy tags unlock maneuver; legacy bounds stay exact',()=>{
  for(const id of [15,16]){
    const {read,events}=onlineFixture(id);
    const setup=events.find(e=>e.action==='water_setup');
    const base=setup.detail.split(' maneuver=')[0];
    for(const tags of ['', 'maneuver=1','strategy=r66-maneuver-v1','maneuver=1 strategy=other',
      'maneuver=0 strategy=r66-maneuver-v1','maneuver=0 maneuver=1 strategy=r66-maneuver-v1',
      'maneuver=1 strategy=wrong strategy=r66-maneuver-v1']){
      setup.detail=base+' '+tags;assert.match(read().error,/机动|重复/);
    }
    const old=onlineFixture(id,0,false);
    assert.equal(old.read().error,undefined);
    old.events.find(e=>e.action==='water_setup').detail+=' maneuver=0';
    assert.equal(old.read().error,undefined);
    assert.match(old.mutate(f=>{f.gait_parameters[8]=38;}).error,/步态|悬停/);
    assert.match(old.mutate(f=>{f.gait_parameters[3]=-.09;}).error,/EQ/);
    assert.match(old.mutate(f=>{f.allocation_flags|=1<<25;}).error,/机动/);
  }
});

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

test('C4 uses folded state on both partial strokes and rejects a mismatched endpoint',()=>{
  const {add,rows,read,network}=networkFixture();
  network.detail=`session=1 model=${c4Id} sha=${c4Sha} beta=50`;
  add('water_grasp',graspDetail.replace('reverse=1','reverse=0'));
  for(const r of rows)r.pwm_us[2]=500;
  for(const [i,us] of [501,1300,2500,1900,501].entries()){
    const r=rows[100+i];
    r.pwm_us[2]=us;r.allocation_flags+=2**31;
    r.gait_parameters[8]=59;r.gait_parameters[10]=59;
  }
  assert.equal(read().error,undefined);
  assert.equal(read().grasp.c4_folded_frames,5);
  rows[104].pwm_us[2]=500;
  assert.match(read().error,/C4/);
});

test('W480 route logs keep ordered targets and require the matching wrist policy',()=>{
  for(const kind of [1,2]){
    const {task,rows,network,setup,add,read}=networkFixture(16,2,15);
    task.detail=task.detail.replace('ab=42/40','ab=54.9/54.9');
    network.detail=`session=1 model=${c5Id} sha=${c5Sha} beta=50`;
    setup.detail=setup.detail.replace(/proof=\S+/,'proof='+c5Proof);
    if(kind===1){
      add('water_wrist','session=1 target_m=0.70 hz=1.00 close=32 hold=10 amp=100 reverse=0 aggression=50 variable=1 delay_s=1');
      add('water_folded',`session=1 model=${c4Id} sha=${c4Sha}`);
    }
    const cm=kind===1?[70,10,80,10]:[80];
    const e=add('water_route',kind===1?'session=1 kind=1 cm=70/10/80/10 yaw=0/15/-15/0':'session=1 kind=2 cm=80/0/0/0 yaw=0/0/0/0');
    rows.forEach((r,i)=>{
      r.pwm_us[2]=500;
      const z=cm[Math.floor(i*cm.length/rows.length)]/100;
      r.depth_target_m=[z];r.depth_m=[z+r.depth_error_m[0]];
    });
    const run=read();
    assert.equal(run.error,undefined);
    assert.deepEqual(run.task.route_cm,cm);
    const original=e.detail;
    e.detail=original.replace('yaw=0/','yaw=181/');
    assert.ok(read().error);
    e.detail=original.replace('session=1','session=2');
    // A different session's event must not be attributed to this run.
    assert.equal(read().task?.route_kind,undefined);
  }
});
