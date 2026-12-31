// Offline page tests: no browser, listener, discovery or board transport.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {mount} from './web/pages/trial.js';
import {fieldPackage,fieldProfile,profiles} from './web/water-profiles.js';
import {setState} from './web/store.js';
import {taskProof,c4Id,c4Sha,c5Id,c5Sha,c5Proof} from './web/water-review.js';
import {checkPackage,matchesTask} from './web/water-package.js';

const example=name=>JSON.parse(readFileSync(new URL('./examples/water-'+name+'.json',import.meta.url)));
const flush=()=>new Promise(resolve=>setImmediate(resolve));
const controller='r66-pilot9-adaptive-v1';
const fastBoard={water_fast_stroke:'r66-fast-v1'};
const fastKeys=['fast_stroke','stroke_ratio','lift_ratio'];
const wristBoard={water_wrist_assist:'r66-wrist-v2',water_maneuver:undefined};
const variableBoard={...wristBoard,water_wrist_variable:'r66-wrist-variable-v1'};
const adjustableBoard={...variableBoard,water_wrist_aggression:'r66-wrist-aggression-v1'};
const graspBoard={water_wrist_grasp:'r66-wrist-grasp-v3',water_maneuver:undefined};
const wristKeys=['wrist_assist','wrist_hz','wrist_close_pct','wrist_hold_pct','wrist_amp_pct','wrist_reverse'];
function fastPackage(id,stroke_ratio=1.5,lift_ratio=1){
  const pkg=example('maneuver-'+id);
  Object.assign(pkg.water_task,{fast_stroke:true,stroke_ratio,lift_ratio});
  return pkg;
}

// Only the selectors, number inputs and radio groups used by the trial page.
function container(){
  const elements=new Map(),selected={};
  return {
    isConnected:true,
    set innerHTML(html){
      this.html=html;
      for(const [tag,id] of html.matchAll(/<[^>]*\bid="([^"]+)"[^>]*>/g)){
        elements.set('#'+id,{id,value:'',checked:tag.includes(' checked'),disabled:tag.includes(' disabled'),
          type:tag.match(/type="([^"]+)"/)?.[1],classList:{toggle(){}},parentElement:{},validity:{valid:true},
          get valueAsNumber(){return this.value===''?NaN:Number(this.value);},append(){}});
      }
      for(const [tag,name,value] of html.matchAll(/<input type="radio" name="(\w+)" value="(\d+)"[^>]*>/g)){
        const input={type:'radio',value,set checked(on){if(on)selected[name]=this;}};
        elements.set('[name='+name+'][value="'+value+'"]',input);
        input.checked=tag.includes(' checked');
      }
    },
    querySelector(sel){
      const radio=sel.match(/^\[name=(\w+)\]:checked$/);
      return radio?selected[radio[1]]:elements.get(sel);
    }
  };
}

async function page(t,capabilities={},version='1.7.3-n8r8',legacy=true){
  const root=container(),el=id=>root.querySelector('#'+id);
  const state={link:{connected:true,age_ms:0,version},motion:{
    fresh:true,device_id:'test',boot_id:5,session_id:7,parameter_revision:3,pool_trial_state:'idle',pwm_enabled:false,active:false}};
  const board={water_controller:controller,water_task_version:3,water_task_sha256:taskProof,water_allocator:'r66-coord-v1',
    water_maneuver:'r66-maneuver-v1',...capabilities};
  const h={root,board,el,sent:[],requests:[],now:10000,
    upload:()=>el('trial-upload').onclick(),start:()=>el('trial-start').onclick(),
    push(patch){Object.assign(state.motion,patch);setState(state);},
    input(id,value){
      const target=el(id);
      if(target.type==='checkbox')target.checked=value;else target.value=value;
      el('trial-fields').oninput({target});
    },
    choose(name,id){
      const target=root.querySelector('[name='+name+'][value="'+id+'"]');
      target.checked=true;el('trial-fields').oninput({target});
    },
    load(pkg){return el('package-file').onchange({target:{files:[new Blob([JSON.stringify(pkg)])]}});},
    async save(){el('export-task').onclick();return JSON.parse(await h.blob.text());}
  };
  globalThis.window=new EventTarget();
  globalThis.document={createElement:tag=>tag==='a'?{click(){}}:container()};
  const originalStorage=Object.getOwnPropertyDescriptor(globalThis,'localStorage'),cache=new Map();
  Object.defineProperty(globalThis,'localStorage',{configurable:true,value:{
    getItem:key=>cache.get(key)??null,setItem:(key,value)=>cache.set(key,value),removeItem:key=>cache.delete(key)
  }});
  t.after(()=>{
    if(originalStorage)Object.defineProperty(globalThis,'localStorage',originalStorage);
    else delete globalThis.localStorage;
  });
  t.after(()=>{root._dispose?.();delete globalThis.window;delete globalThis.document;});
  t.mock.method(Date,'now',()=>h.now);
  t.mock.method(globalThis,'setInterval',()=>0);
  t.mock.method(globalThis,'setTimeout',()=>0);
  t.mock.method(URL,'createObjectURL',blob=>{h.blob=blob;return 'blob:offline';});
  t.mock.method(globalThis,'fetch',async(path,opts)=>{
    h.requests.push(path);
    const reply=data=>({ok:true,text:async()=>JSON.stringify(data)});
    if(path==='/gcs/api/trial'){
      await h.beforeRead?.();
      return reply({...state.motion,...board});
    }
    assert.equal(path,'/gcs/api/motion');
    const p=JSON.parse(opts.body);h.sent.push(p);
    if(p.action==='water_upload'){
      board.water_plan={id:p.trial_id,wrist:p.wrist,weight_mn:p.weight_mn,w4_extra_um:p.wrist===2?680:0,
        plan_id:h.sent.length,prior_session:p.prior_session,parameter_revision:p.parameter_revision,task:structuredClone(p.water_task)};
      h.afterUpload?.(board.water_plan);
    }else{
      assert.equal(p.action,'water_launch');
      board.pool_trial_state='waiting_placement';board.water=board.water_plan;delete board.water_plan;
      h.afterLaunch?.(board.water);
    }
    return reply({accepted:true});
  });
  setState(state);mount(root,{legacy});await flush();
  return h;
}

test('field profiles match S3 and the current board packets, no silent legacy fallback',async t=>{
  const best=JSON.parse(readFileSync(new URL('../docs/experiments/pool-20261231/best/C4-最佳-S3.json',import.meta.url)));
  assert.deepEqual(fieldPackage('grasp'),best);
  for(const name of Object.keys(profiles))assert.equal(fieldProfile(fieldPackage(name)),name);
  for(const [k,file] of Object.entries({hold:'c5-open-54p9',rise:'w480-full-16',cruise:'route-cruise-16',cycle:'route-cycle-16'}))
    assert.deepEqual(fieldPackage(k),example(file));
  assert.throws(()=>fieldProfile(example('grasp-16')),/旧模型/);
  const h=await page(t,{...graspBoard,water_c5:c5Id,water_c5_sha256:c5Sha,water_c5_proof:c5Proof,
    water_c4:c4Id,water_c4_sha256:c4Sha,water_grasp_lift:'c4-grasp-v1',water_grasp_lead:true,
    water_route:'w480-route-v1',protection_enabled:true,overcurrent_stop_supported:true},'1.9.6-n8r8',false);
  const select=name=>{const p=h.el('trial-profile');p.value=name;p.onchange();};
  select('grasp');assert.deepEqual(await h.save(),best);
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  select('rise');assert.ok(h.el('trial-start').disabled);
  assert.equal(h.el('depth_kp').valueAsNumber,2.2);
  h.input('depth_kp',1.7);select('grasp');assert.deepEqual(await h.save(),best);
  h.input('grasp_auto_release',false);select('rise');
  assert.equal(h.el('depth_kp').valueAsNumber,1.7);
  select('grasp');assert.equal((await h.save()).water_task.grasp_auto_release,false);
  await h.load(example('grasp-16'));assert.match(h.el('command-status').textContent,/旧模型/);
  assert.equal((await h.save()).water_task.grasp_c4_beta_pct,50);
});

test('home starts at hold, then locked forward at 50%; controls, zero draft and reset stay in sync',async t=>{
  const h=await page(t);
  assert.deepEqual([...h.root.html.matchAll(/name="kind" value="(\d+)"/g)].map(m=>m[1]),['15','16','10','11']);
  assert.equal((await h.save()).trial_id,15);
  assert.ok(h.el('forward-row').hidden);
  h.choose('kind',16);
  assert.ok(!h.el('forward-row').hidden);
  assert.equal((await h.save()).water_task.forward_pct,50);
  assert.equal(h.el('forward-slider').valueAsNumber,50);
  assert.match(h.el('plan').textContent,/锁航前进 · 推进 50%/);
  await h.upload();assert.equal(h.sent[0].water_task.forward_pct,50);
  assert.ok(!h.el('trial-start').disabled);
  h.input('forward-slider',65);assert.ok(h.el('trial-start').disabled);
  assert.equal(h.el('forward_pct').valueAsNumber,65);
  h.input('b_deg',35);h.input('forward_pct',0);
  assert.equal(h.el('forward-slider').valueAsNumber,0);
  assert.ok(h.el('b_deg').readOnly);assert.equal(h.el('b_deg').valueAsNumber,40);
  h.choose('kind',11);
  assert.match(h.el('plan').textContent,/前进\(不锁航\) · 推进 100%/);
  assert.equal((await h.save()).water_task.forward_pct,100);
  h.choose('kind',10);assert.ok(h.el('forward-row').hidden);
  h.choose('kind',16);
  assert.equal((await h.save()).water_task.forward_pct,0);
  assert.match(h.el('plan').textContent,/零推进对照/);
  h.input('maneuver',true);h.el('defaults').onclick();
  assert.equal((await h.save()).water_task.forward_pct,50);
  assert.ok(!h.el('b_deg').readOnly&&!h.el('maneuver').checked);
  assert.equal(localStorage.getItem('r66.task.v3.16.2'),null);
});

test('network tasks lower only min_hz to 0.20; old examples, explicit drafts and caches retain 0.80',async t=>{
  const h=await page(t);
  assert.match(h.root.html,/id="min_hz"[^>]+min="0\.2"/);
  for(const k of ['start_hz','max_hz'])assert.match(h.root.html,new RegExp('id="'+k+'"[^>]+min="0\\.8"'));
  for(const id of [10,11,15,16]){
    h.choose('kind',id);
    const pkg=await h.save(),task=pkg.water_task;
    assert.deepEqual([task.min_hz,task.start_hz,task.max_hz],[.2,1,1.5]);
    const withHz=patch=>({...pkg,water_task:{...task,...patch}});
    checkPackage(withHz({min_hz:.21,start_hz:.8,max_hz:.8}));
    for(const bad of [{min_hz:.19},{min_hz:.205},{min_hz:1.01},{start_hz:.79},{max_hz:.79,start_hz:.8},
      {start_hz:1.51},{max_hz:1.51}])assert.throws(()=>checkPackage(withHz(bad)));
    h.input('min_hz',.8);
    h.choose('kind',id===10?11:10);h.choose('kind',id);
    assert.deepEqual(await h.save(),withHz({min_hz:.8}));
    h.el('defaults').onclick();assert.deepEqual(await h.save(),pkg);
  }
  for(const name of ['hold-60s','maneuver-15','maneuver-16']){
    const pkg=example(name);assert.equal(pkg.water_task.min_hz,.8);
    await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  }
  for(const name of ['wrist-16','wrist-variable-16','grasp-16']){
    const pkg=example(name);assert.equal(pkg.water_task.min_hz,.2);
    pkg.water_task.min_hz=.8;
    await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  }
});

for(const id of [10,11,15,16])test('pool #'+id+' checks the full adaptive controller before each command, even without options',async t=>{
  const h=await page(t,{water_controller:undefined,water_maneuver:undefined});
  h.choose('kind',id);
  const pkg=await h.save();
  h.push({water_controller:controller});
  assert.match(h.el('trial-controller').textContent,/未确认.*自适应前级 · 九参数网络.*禁止上传和启动/);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  const refresh=async revision=>{
    h.board.water_controller=controller;
    h.push({parameter_revision:revision,water_controller:undefined});await flush();
    assert.ok(!h.el('trial-upload').disabled&&h.el('trial-start').disabled);
  };
  await refresh(4);
  assert.equal(h.el('trial-controller').textContent,'控制器：自适应前级 · 九参数网络');
  h.board.water_controller='r66-pilot9-adaptive-v2';
  await h.upload();assert.deepEqual(h.sent,[]);
  assert.match(h.el('command-status').textContent,/未确认主板控制器/);
  await refresh(5);await h.upload();
  assert.ok(!h.el('trial-start').disabled);
  delete h.board.water_controller;
  await h.start();assert.deepEqual(h.sent.map(p=>p.action),['water_upload']);
  assert.ok(h.el('trial-start').disabled);
  await refresh(6);await h.upload();await h.start();
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_upload','water_launch']);
  assert.match(h.el('command-status').textContent,/已启动/);
  for(const p of h.sent){
    assert.equal(p.trial_id,id);assert.equal(p.water_task.min_hz,.2);
    assert.deepEqual(p.water_task,pkg.water_task);
    assert.ok(!Object.hasOwn(p,'water_controller')&&!Object.hasOwn(p.water_task,'water_controller'));
  }
});

test('no maneuver, fast stroke, assist or grasp option bypasses the network gate or restores a revoked plan',async t=>{
  const h=await page(t,{...adjustableBoard,...fastBoard,water_wrist_grasp:graspBoard.water_wrist_grasp,
    water_maneuver:'r66-maneuver-v1',water_controller:'r66-coord-v1'});
  const packages=[example('maneuver-15'),fastPackage(16),example('wrist-16'),example('wrist-variable-16'),example('grasp-16')];
  for(const pkg of packages){
    await h.load(pkg);await h.upload();await h.start();
    assert.deepEqual(await h.save(),pkg);
    assert.ok(h.el('trial-upload').disabled&&h.el('trial-start').disabled);
  }
  assert.deepEqual(h.sent,[]);
  h.board.water_controller=controller;h.push({boot_id:6});await flush();
  for(const pkg of packages){
    await h.load(pkg);await h.upload();assert.ok(!h.el('trial-start').disabled);
    h.push({water_controller:'conflict'});assert.ok(h.el('trial-upload').disabled);
    h.push({water_controller:undefined});await h.start();
    assert.ok(h.el('trial-start').disabled);
  }
  assert.deepEqual(h.sent.map(p=>p.action),packages.map(()=>'water_upload'));
});

test('controller mismatch on post-upload or launch readback cannot confirm a task or trigger retries',async t=>{
  const h=await page(t,graspBoard);
  h.input('wrist-grasp',true);
  h.afterUpload=()=>delete h.board.water_controller;
  await h.upload();assert.ok(h.el('trial-start').disabled);
  assert.match(h.el('command-status').textContent,/未确认主板控制器/);
  h.afterUpload=null;h.board.water_controller=controller;h.push({parameter_revision:4});await flush();
  h.afterLaunch=()=>{h.board.water_controller='other';};
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/控制器回读不一致.*未重发/);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_upload','water_launch']);
});

test('a session change during a plain task preflight cancels the request even when the controller still matches',async t=>{
  const h=await page(t);
  h.beforeRead=()=>{h.beforeRead=null;h.push({session_id:8,parameter_revision:4});};
  await h.upload();await flush();
  assert.deepEqual(h.sent,[]);
  assert.match(h.el('command-status').textContent,/未发送命令/);
  assert.ok(h.el('trial-start').disabled);
});

test('restored #16 full thrust stays intact but needs fresh explicit consent for that draft',async t=>{
  const h=await page(t,fastBoard),key='r66.task.v3.16.2';
  const draft=JSON.stringify({forward_pct:100,b_deg:35,run_s:12,maneuver:true,fast_stroke:true,stroke_ratio:2,lift_ratio:1.8});
  localStorage.setItem(key,draft);h.choose('kind',16);
  assert.equal(h.el('forward_pct').valueAsNumber,100);
  assert.equal(h.el('b_deg').valueAsNumber,35);
  assert.ok(!h.el('forward-guard').hidden&&!h.el('confirm-forward').checked);
  assert.ok(!h.el('maneuver').checked&&!h.el('fast-stroke').checked);
  assert.ok(h.el('trial-upload').disabled);
  await h.upload();await h.start();assert.equal(h.sent.length,0);
  h.input('confirm-forward',true);await h.upload();
  assert.equal(h.sent[0].water_task.forward_pct,100);
  assert.equal(h.sent[0].water_task.run_s,12);
  assert.equal(localStorage.getItem(key),draft);
  h.choose('wrist',1);assert.equal(h.el('forward_pct').valueAsNumber,50);
  h.choose('wrist',2);assert.ok(!h.el('confirm-forward').checked&&h.el('trial-upload').disabled);
  h.input('forward_pct',60);assert.ok(h.el('forward-guard').hidden&&!h.el('trial-upload').disabled);
  await h.upload();assert.equal(h.sent[1].water_task.forward_pct,60);
});

test('imported zero overrides a full-thrust cache; launch and actual board labels ignore later drafts',async t=>{
  const h=await page(t),pkg=example('maneuver-16');
  delete pkg.water_task.maneuver;pkg.water_task.forward_pct=0;
  localStorage.setItem('r66.task.v3.16.2','{"forward_pct":100}');
  await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  assert.ok(h.el('forward-guard').hidden);
  const isZero=id=>{
    assert.match(h.el(id).textContent,/零推进对照（0%）/);
    assert.doesNotMatch(h.el(id).textContent,/前进/);
  };
  isZero('plan');await h.upload();isZero('command-status');await h.start();isZero('command-status');
  assert.deepEqual(h.sent.map(p=>p.water_task.forward_pct),[0,0]);
  h.push({pool_trial_state:'running',pool_trial_id:16,water_progress:{wrist:2},active:true,pwm_enabled:true});
  await flush();h.choose('kind',11);isZero('running-task');
  h.choose('kind',16);assert.equal(h.el('forward_pct').valueAsNumber,100);
  isZero('running-task');
});

test('yaw_probe_power is translated without guessing a cause; unconfirmed PWM stop takes priority',async t=>{
  const h=await page(t);
  const failure={pool_trial_state:'failed',pool_trial_reason:'yaw_probe_power',servo_reason:'idle'};
  h.afterLaunch=()=>Object.assign(h.board,failure);
  await h.upload();await h.start();
  assert.equal(h.el('command-status').textContent,'起拍失败：电源保护停机，请核对故障记录');
  h.push(failure);assert.match(h.el('fault').textContent,/电源保护停机，请核对故障记录/);
  h.push({pwm_enabled:true,servo_reason:'pwm_stop_failed'});
  assert.equal(h.el('fault').textContent,'主板报告 PWM 关断失败');
});

test('home page defaults off and keeps maneuver out of legacy drafts and unsupported trials',async t=>{
  const h=await page(t),m=h.el('maneuver');
  assert.match(h.root.html,/机动优先（试验）/);
  assert.equal(m.checked,false);assert.equal(m.disabled,false);
  const freshHold=example('hold-60s');
  freshHold.water_task.min_hz=.2;
  assert.deepEqual(await h.save(),freshHold);
  h.input('maneuver',true);
  assert.match(h.el('plan').textContent,/A ≤ 45.00°/);
  for(const id of [10,11,16,15]){
    h.choose('kind',id);
    assert.equal(h.el('maneuver-row').hidden,id===10||id===11);
    assert.equal(m.checked,false);
    assert.ok(!Object.hasOwn((await h.save()).water_task,'maneuver'));
  }
  h.input('maneuver',true);h.choose('wrist',1);
  assert.equal(m.checked,false);
  h.push({fresh:false});
  const pkg=example('maneuver-16');
  await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  assert.equal(h.el('trial-upload').disabled,true);
  h.el('defaults').onclick();assert.equal(m.checked,false);
  await h.load(pkg);await h.load(example('hold-60s'));assert.equal(m.checked,false);
  assert.deepEqual(h.sent,[]);
});

test('old board: explicitly imported maneuver never silently falls back, normal packets omit the key',async t=>{
  const h=await page(t,{water_maneuver:undefined});
  assert.equal(h.el('maneuver').disabled,true);
  for(const id of [15,16]){
    const pkg=example('maneuver-'+id);
    await h.load(pkg);
    assert.equal(h.el('maneuver').checked,true);
    assert.equal(h.el('trial-upload').disabled,true);
    assert.match(h.el('maneuver-status').textContent,/未确认/);
    await h.upload();await h.start();assert.equal(h.sent.length,0);
  }
  h.input('maneuver',false);await h.upload();await h.start();
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
  assert.ok(h.sent.every(p=>!Object.hasOwn(p.water_task,'maneuver')));
});

for(const [id,forward] of [[15,100],[16,0],[16,80]]){
  test('maneuver #'+id+' forward '+forward+' requires upload and matching readback before launch',async t=>{
    const h=await page(t),pkg=example('maneuver-'+id);
    pkg.water_task.forward_pct=forward;
    await h.load(pkg);assert.deepEqual(await h.save(),pkg);
    await h.start();assert.equal(h.sent.length,0);
    await h.upload();assert.equal(h.el('trial-start').disabled,false);
    h.input('maneuver',false);assert.equal(h.el('trial-start').disabled,true);
    h.input('maneuver',true);await h.start();assert.equal(h.sent.length,1);
    await h.upload();await h.start();
    assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_upload','water_launch']);
    assert.equal(h.sent.at(-1).plan_id,2);
    for(const p of h.sent){
      assert.equal(p.trial_id,id);assert.equal(p.clearance_sha256,taskProof);
      assert.deepEqual(p.water_task,pkg.water_task);
    }
    assert.match(h.el('command-status').textContent,/已启动/);
    h.push({pool_trial_state:'running',pool_trial_id:id,water_progress:{wrist:2},active:true,pwm_enabled:true});
    await flush();assert.match(h.el('running-task').textContent,/机动优先/);
    h.push({fresh:false});assert.equal(h.el('trial-start').disabled,true);
    assert.equal(h.sent.length,3);
  });
}

test('fast_stroke is true-only in logged V3 extended-wrist maneuver packages, and readback is exact',()=>{
  for(const id of [15,16]){
    const pkg=fastPackage(id),t=pkg.water_task;
    assert.equal(checkPackage(pkg),pkg);
    for(const change of [{schema:'dumbo-water-task/v2'},{wrist:1},{trial_id:10},{trial_id:11}])
      assert.throws(()=>checkPackage({...pkg,...change}));
    const {maneuver,...noManeuver}=t;
    assert.throws(()=>checkPackage({...pkg,water_task:noManeuver}),/快拍慢回/);
    for(const change of [{maneuver:false},{maneuver:1},{log_enabled:false},{log_enabled:1},{extra:true}])
      assert.throws(()=>checkPackage({...pkg,water_task:{...t,...change}}));
    const board={id,wrist:2,weight_mn:pkg.weight_mn,w4_extra_um:680,task:t};
    assert.ok(matchesTask(board,pkg));
    const normal=example('maneuver-'+id);
    assert.ok(!matchesTask(board,normal));
    assert.ok(!matchesTask({...board,task:normal.water_task},pkg));
    for(const fast_stroke of [undefined,false,null,0,1,'true',{},[]]){
      const task={...t,fast_stroke};
      assert.throws(()=>checkPackage({...pkg,water_task:task}),/快拍慢回/);
      assert.ok(!matchesTask({...board,task},pkg));
    }
    for(const key of fastKeys){
      const task={...t};delete task[key];
      assert.throws(()=>checkPackage({...pkg,water_task:task}),/快拍慢回/);
      assert.ok(!matchesTask({...board,task},pkg));
      const partial={...normal.water_task,[key]:t[key]};
      assert.throws(()=>checkPackage({...pkg,water_task:partial}),/快拍慢回/);
    }
    for(const [key,max] of [['stroke_ratio',2],['lift_ratio',1.8]]){
      for(const v of [1,1.234567,max])assert.doesNotThrow(()=>checkPackage({...pkg,water_task:{...t,[key]:v}}));
      for(const v of [undefined,false,true,null,0,.9999999,max+.0000001,NaN,Infinity,'1.50',{},[1]]){
        const task={...t,[key]:v};
        assert.throws(()=>checkPackage({...pkg,water_task:task}),/快拍慢回/);
        assert.ok(!matchesTask({...board,task},pkg));
      }
    }
  }
});

test('fast stroke is explicit, never restored from cache or re-enabled by a prerequisite',async t=>{
  const h=await page(t,fastBoard),fast=h.el('fast-stroke');
  assert.ok(!fast.checked&&fast.disabled&&h.el('fast-ratios').hidden);
  h.input('maneuver',true);assert.ok(!fast.disabled&&!fast.checked);
  h.input('fast-stroke',true);h.input('run_s',17);
  assert.match(h.el('fast-stroke-status').textContent,/同频.*最高倍率.*非整拍倍速/);
  assert.ok(!h.el('fast-ratios').hidden);
  assert.equal(h.el('stroke_ratio-value').value,'1.50×');
  assert.equal(h.el('lift_ratio-value').value,'1.00×');
  assert.ok(!h.el('stroke_ratio').disabled&&!h.el('lift_ratio').disabled);
  const saved=await h.save();
  assert.deepEqual(fastKeys.map(k=>saved.water_task[k]),[true,1.5,1]);
  const cached=JSON.parse(localStorage.getItem('r66.task.v3.15.2'));
  assert.equal(cached.run_s,17);
  assert.ok(['maneuver',...fastKeys].every(k=>!Object.hasOwn(cached,k)));
  for(const key of ['log_enabled','maneuver']){
    h.input('fast-stroke',true);
    assert.equal(h.el('stroke_ratio-value').value,'1.50×');
    assert.equal(h.el('lift_ratio-value').value,'1.00×');
    h.input('stroke_ratio',2);h.input('lift_ratio',1.8);
    h.input(key,false);assert.ok(!fast.checked&&fast.disabled&&h.el('fast-ratios').hidden);
    h.input(key,true);assert.ok(!fast.checked&&!fast.disabled);
    const normal=await h.save();
    assert.ok(fastKeys.every(k=>!Object.hasOwn(normal.water_task,k)));
  }
  h.input('fast-stroke',true);h.choose('wrist',1);
  assert.ok(h.el('fast-stroke-row').hidden&&!fast.checked);
  h.choose('wrist',2);assert.ok(!h.el('maneuver').checked&&!fast.checked);
  for(const id of [10,11,16]){
    await h.load(fastPackage(15));h.choose('kind',id);
    assert.equal(h.el('fast-stroke-row').hidden,id!==16);
    assert.ok(!fast.checked&&!h.el('maneuver').checked);
  }
  await h.load(fastPackage(16));h.el('defaults').onclick();
  assert.ok(!fast.checked&&!h.el('maneuver').checked);
  assert.equal(h.el('forward_pct').valueAsNumber,50);
});

test('maneuver-only boards reject imported fast stroke without downgrading normal maneuver',async t=>{
  const h=await page(t,{water_fast_stroke:undefined});
  h.push(fastBoard); // Compact telemetry alone cannot authorize the option.
  for(const id of [15,16]){
    const pkg=fastPackage(id);
    await h.load(pkg);assert.deepEqual(await h.save(),pkg);
    assert.match(h.el('fast-stroke-status').textContent,/未确认/);
    assert.ok(h.el('trial-upload').disabled&&h.el('trial-start').disabled);
    await h.upload();await h.start();assert.equal(h.sent.length,0);
    h.input('fast-stroke',false);assert.ok(h.el('fast-stroke').disabled);
    assert.deepEqual(await h.save(),example('maneuver-'+id));
    assert.ok(!h.el('trial-upload').disabled);
  }
  await h.upload();await h.start();
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
  assert.ok(h.sent.every(p=>p.water_task.maneuver&&fastKeys.every(k=>!Object.hasOwn(p.water_task,k))));
});

test('non-grid ratios survive unrelated edits; either slider invalidates even a restored plan',async t=>{
  const h=await page(t,fastBoard),pkg=fastPackage(16,1.31725,1.078);
  await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  assert.equal(h.el('stroke_ratio-value').value,'1.31725×');
  assert.equal(h.el('lift_ratio-value').value,'1.078×');
  h.input('run_s',11);pkg.water_task.run_s=11;
  assert.deepEqual(await h.save(),pkg);
  for(const [key,value] of [['stroke_ratio',2],['lift_ratio',1.8]]){
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    h.input(key,value);pkg.water_task[key]=value;
    assert.ok(h.el('trial-start').disabled);
    assert.match(h.el('command-status').textContent,/重新上传/);
    await h.start();assert.deepEqual(await h.save(),pkg);
    assert.ok(h.sent.every(p=>p.action==='water_upload'));
  }
  await h.upload();
  h.input('lift_ratio',1.2);h.input('lift_ratio',1.8);await h.start();
  assert.equal(h.sent.length,3);assert.ok(h.el('trial-start').disabled);
  await h.upload();await h.start();
  assert.deepEqual(h.sent.at(-1).water_task,pkg.water_task);
  assert.ok(h.el('stroke_ratio').disabled&&h.el('lift_ratio').disabled);
});

test('missing or changed ratio at upload, preflight or launch cannot confirm a fast task',async t=>{
  const h=await page(t,fastBoard);await h.load(fastPackage(15));
  for(const key of ['stroke_ratio','lift_ratio']){
    h.afterUpload=p=>delete p.task[key];await h.upload();
    assert.ok(h.el('trial-start').disabled);
    h.afterUpload=null;await h.upload();assert.ok(!h.el('trial-start').disabled);
    h.board.water_plan.task[key]=1.25;await h.start();
    assert.match(h.el('command-status').textContent,/回读已变化/);
  }
  assert.ok(h.sent.every(p=>p.action==='water_upload'));
  h.afterLaunch=p=>p.task.lift_ratio=1.3;
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/回读不一致.*未重发/);
  assert.equal(h.sent.filter(p=>p.action==='water_launch').length,1);
});

for(const id of [15,16]){
  test('fast stroke #'+id+' uses verified board capability and exact upload, launch and live task',async t=>{
    const h=await page(t,fastBoard),pkg=fastPackage(id,1.7,1.25);
    if(id===16)pkg.water_task.forward_pct=0;
    await h.load(pkg);assert.deepEqual(await h.save(),pkg);
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    assert.match(h.el('command-status').textContent,/已回读.*快拍慢回.*相位最高 1\.70×.*上浮双程 1\.25×/);
    await h.start();assert.match(h.el('command-status').textContent,/已启动.*快拍慢回.*1\.70×.*1\.25×/);
    assert.deepEqual(h.sent.map(p=>p.water_task),[pkg.water_task,pkg.water_task]);
    h.push({pool_trial_state:'running',pool_trial_id:id,water_progress:{wrist:2},active:true,pwm_enabled:true});
    await flush();assert.ok(h.el('stroke_ratio').disabled&&h.el('lift_ratio').disabled);
    await h.upload();assert.equal(h.sent.length,2);
    h.choose('kind',11);
    assert.match(h.el('running-task').textContent,/机动优先.*快拍慢回.*1\.70×.*1\.25×/);
    if(id===16)assert.match(h.el('running-task').textContent,/零推进对照/);
  });
}

test('fast stroke is blocked on capability loss, conflicting compact telemetry or changed plans',async t=>{
  const h=await page(t,fastBoard);await h.load(fastPackage(16));
  const reconnect=async()=>{
    Object.assign(h.board,fastBoard);h.push({fresh:false});h.push({fresh:true});await flush();
  };
  h.board.water_fast_stroke='other';await h.upload();assert.equal(h.sent.length,0);
  await reconnect();
  for(const corrupt of [p=>delete p.task.fast_stroke,p=>p.task.fast_stroke=1,p=>p.task.forward_pct=0,
    ()=>delete h.board.water_fast_stroke]){
    h.afterUpload=corrupt;await h.upload();assert.ok(h.el('trial-start').disabled);
  }
  h.afterUpload=null;await reconnect();
  for(const corrupt of [()=>h.push({water_fast_stroke:'other'}),()=>delete h.board.water_plan.task.fast_stroke,
    ()=>delete h.board.water_fast_stroke]){
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    corrupt();await h.start();assert.ok(h.el('trial-start').disabled);
    h.push({water_fast_stroke:undefined});
  }
  assert.equal(h.sent.length,7);assert.ok(h.sent.every(p=>p.action==='water_upload'));
  await reconnect();
  h.afterLaunch=()=>delete h.board.water_fast_stroke;
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/回读不一致.*未重发/);
  assert.equal(h.sent.filter(p=>p.action==='water_launch').length,1);
});

test('a new preflight must confirm the same device, context, task proof and controller',async t=>{
  const h=await page(t);
  await h.load(example('maneuver-16'));
  for(const [k,v] of Object.entries({water_maneuver:'other',water_task_sha256:'bad',water_task_version:2,
    water_allocator:'old',parameter_revision:99,session_id:2,device_id:'foreign',boot_id:10})){
    const previous=h.board[k];h.board[k]=v;
    const count=h.requests.length;
    await h.upload();assert.equal(h.requests.length,count+1,k);assert.equal(h.sent.length,0,k);
    if(previous===undefined)delete h.board[k];else h.board[k]=previous;
    h.now+=1000;h.push({fresh:false});h.push({fresh:true});await flush();
  }
});

test('missing, stale or replaced plan cannot unlock a maneuver or cause a launch retry',async t=>{
  const h=await page(t);
  h.input('maneuver',true);
  for(const corrupt of [p=>delete p.task.maneuver,p=>p.task.maneuver=1,p=>p.task.maneuver=false,
    p=>p.task.yaw_kp=.1,p=>p.prior_session++,p=>p.parameter_revision++,p=>p.plan_id--]){
    h.afterUpload=corrupt;await h.upload();
    assert.equal(h.el('trial-start').disabled,true);
  }
  h.afterUpload=null;
  for(const corrupt of [p=>delete p.task.maneuver,p=>p.task.ballast_g=12,p=>p.plan_id=99,()=>delete h.board.water_maneuver]){
    await h.upload();assert.equal(h.el('trial-start').disabled,false);
    corrupt(h.board.water_plan);await h.start();
    assert.equal(h.el('trial-start').disabled,true);
  }
  assert.equal(h.sent.length,11);assert.ok(h.sent.every(p=>p.action==='water_upload'));
});

test('an inconsistent running task is not confirmed or launched again',async t=>{
  const h=await page(t);h.input('maneuver',true);
  h.afterLaunch=p=>delete p.task.maneuver;
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/回读不一致.*未重发/);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
});

test('stop or stale telemetry during preflight cancels the pending request, with no replay on reconnect',async t=>{
  const h=await page(t);h.input('maneuver',true);
  await h.upload();
  h.beforeRead=()=>window.dispatchEvent(new Event('trial-stop'));
  await h.start();
  const prior=h.requests.length;
  h.beforeRead=()=>{h.beforeRead=null;h.push({fresh:false});h.push({fresh:true});};
  await h.upload();h.push({fresh:true});await flush();
  assert.deepEqual(h.requests.slice(prior),['/gcs/api/trial','/gcs/api/trial']);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload']);
  assert.equal(h.el('trial-start').disabled,true);
  assert.ok(h.requests.every(p=>['/gcs/api/trial','/gcs/api/motion'].includes(p)));
});

test('lost launch readback never generates a second command',async t=>{
  const h=await page(t);h.input('maneuver',true);
  await h.upload();
  h.afterLaunch=()=>{h.beforeRead=()=>{throw Error('offline');};};
  await h.start();assert.match(h.el('command-status').textContent,/未取得主板任务回读/);
  h.beforeRead=null;h.now+=3000;h.push({fresh:true});await flush();
  await h.start();
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
});

test('V3 wrist assist requires six core fields, only for extended #16 with zero thrust and B=40',()=>{
  const pkg=example('wrist-16'),task=pkg.water_task;
  const withTask=change=>({...pkg,water_task:{...task,...change}});
  assert.equal(checkPackage(pkg),pkg);
  assert.deepEqual(Object.keys(task).filter(k=>k.startsWith('wrist_')).sort(),[...wristKeys,'wrist_delay_s'].sort());
  for(const change of [{schema:'dumbo-water-task/v2'},{trial_id:10},{trial_id:11},{trial_id:15},{wrist:1}])
    assert.throws(()=>checkPackage({...pkg,...change}));
  for(const change of [{wrist_assist:false},{wrist_assist:1},{wrist_reverse:0},{wrist_reverse:'false'},
    {wrist_hz:.19},{wrist_hz:1.51},{wrist_hz:1.001},{wrist_hz:'1.0'},{wrist_hz:NaN},
    {wrist_close_pct:9},{wrist_close_pct:71},{wrist_close_pct:10.1},{wrist_hold_pct:-1},
    {wrist_hold_pct:31},{wrist_hold_pct:.25},{wrist_amp_pct:0},{wrist_amp_pct:101},{wrist_amp_pct:85.2},
    {wrist_close_pct:70,wrist_hold_pct:21},{forward_pct:1},{b_deg:39},{maneuver:false},{maneuver:true},
    {fast_stroke:false},{fast_stroke:true,stroke_ratio:1.5,lift_ratio:1},{stroke_ratio:1},{extra:0}])
    assert.throws(()=>checkPackage(withTask(change)),JSON.stringify(change));
  for(let i=20;i<=150;i++)checkPackage(withTask({wrist_hz:i/100}));
  checkPackage(withTask({wrist_close_pct:10,wrist_hold_pct:0,wrist_amp_pct:1,log_enabled:false}));
  checkPackage(withTask({wrist_close_pct:70,wrist_hold_pct:20,wrist_amp_pct:100,wrist_reverse:true}));
  checkPackage(withTask({wrist_close_pct:60,wrist_hold_pct:30}));
  const board={id:16,wrist:2,weight_mn:70,w4_extra_um:680,task};
  assert.ok(matchesTask(board,pkg));
  const normal=structuredClone(pkg);
  delete normal.water_task.wrist_delay_s;
  for(const key of wristKeys){
    delete normal.water_task[key];
    const partial=structuredClone(pkg);
    delete partial.water_task[key];
    assert.throws(()=>checkPackage(partial),key);
    assert.ok(!matchesTask({...board,task:partial.water_task},pkg),key);
    partial.water_task[key]=typeof task[key]==='boolean'?!task[key]:task[key]+1e-7;
    assert.ok(!matchesTask({...board,task:partial.water_task},pkg),key);
  }
  assert.equal(checkPackage(normal),normal);
  assert.ok(!matchesTask(board,normal));
  assert.throws(()=>checkPackage({...normal,water_task:{...normal.water_task,wrist_reverse:false}}));
});

test('one-click wrist preset isolates old #16 drafts and previews signed half-cosine slopes and timing',async t=>{
  const h=await page(t,{...fastBoard,...wristBoard}),pkg=example('wrist-16');
  const key='r66.task.v3.16.2',old='{"forward_pct":100,"b_deg":35,"wrist_assist":true,"wrist_hz":1.4}';
  localStorage.setItem(key,old);
  h.choose('kind',16);
  assert.ok(!h.el('wrist-assist').checked&&h.el('trial-upload').disabled);
  h.input('wrist-assist',true);
  assert.deepEqual(await h.save(),pkg);
  assert.ok(!h.el('wrist-gait').hidden&&!h.el('trial-upload').disabled);
  for(const id of ['trial-modes','maneuver-row','fast-stroke-row','forward-row','forward-guard'])
    assert.ok(h.el(id).hidden,id);
  assert.match(h.el('plan').textContent,/#16.*展腕.*零前推.*B ≤ 40°.*急停/);
  assert.match(h.root.html,/水面下 0\.20 m/);
  assert.match(h.root.html,/S2 · 腕部/);
  assert.ok(!h.el('wrist_reverse').checked&&h.el('wrist-direction-warning').hidden);
  assert.match(h.el('wrist-direction').textContent,/展开 500.*收拢 2500/);
  assert.match(h.el('wrist-limit').textContent,/500 → 2200 → 500 µs/);
  const segments=key=>['close','hold','open'].map(k=>Number(h.el('wrist-'+k+'-'+key).value));
  assert.deepEqual(segments('ms'),[200,90,710]);
  assert.deepEqual(segments('slope'),[13.352,0,-3.761]);
  h.input('wrist_reverse',true);h.input('wrist_amp_pct',100);
  h.input('wrist_hz',.5);h.input('wrist_hold_pct',0);h.input('wrist_close_pct',50);
  assert.ok(!h.el('wrist-direction-warning').hidden);
  assert.match(h.el('wrist-direction').textContent,/展开 2500.*收拢 500/);
  assert.match(h.el('wrist-limit').textContent,/2500 → 500 → 2500/);
  assert.deepEqual(segments('ms'),[1000,0,1000]);
  assert.deepEqual(segments('slope'),[-3.142,0,3.142]);
  assert.equal(h.el('wrist-open-pct').value,'50%');
  const tuned=await h.save();
  assert.equal(localStorage.getItem(key),old);
  h.input('wrist-assist',false);
  assert.ok(h.el('forward_pct').valueAsNumber===100&&h.el('trial-upload').disabled);
  const ordinary=await h.save();
  assert.ok(wristKeys.every(k=>!Object.hasOwn(ordinary.water_task,k)));
  h.input('wrist-assist',true);
  assert.deepEqual(await h.save(),{...tuned,water_task:{...tuned.water_task,wrist_reverse:false}});
  h.el('defaults').onclick();
  assert.deepEqual(await h.save(),pkg);
  assert.equal(localStorage.getItem(key),old);
  assert.deepEqual(h.sent,[]);
});

test('bottom-rise preset starts at A42 and depth 1.0/0.05/3.8; overrides survive editing and import',async t=>{
  const h=await page(t,wristBoard),pkg=example('wrist-16');
  const keys=['a_deg','depth_kp','depth_ki','depth_kd'];
  const gains=()=>keys.map(key=>h.el(key).valueAsNumber);
  const baseline=[45,.68,.13,.95],preset=[42,1,.05,3.8];
  for(const id of [15,16,10,11]){
    h.choose('kind',id);assert.deepEqual(gains(),id===11?[35,...baseline.slice(1)]:baseline);
  }
  h.input('wrist-assist',true);
  assert.deepEqual(gains(),preset);assert.deepEqual(await h.save(),pkg);
  assert.match(h.el('device-info').textContent,/1\.7\.3-n8r8/);
  assert.match(h.root.html,/单拍内频率 .*Hz/);
  assert.match(h.root.html,/拍间有恢复间隔.*收展为半余弦.*幅度是上限/);
  const tuned=[41.5,.92,.065,3.55];
  for(const [i,key] of keys.entries()){
    assert.ok(!h.el(key).disabled&&!h.el(key).readOnly);
    h.input(key,tuned[i]);pkg.water_task[key]=tuned[i];
  }
  await h.upload();assert.deepEqual(h.sent[0].water_task,pkg.water_task);
  h.input('wrist-assist',false);h.choose('kind',16);assert.deepEqual(gains(),baseline);
  h.input('wrist-assist',true);assert.deepEqual(gains(),tuned);
  h.el('defaults').onclick();assert.deepEqual(gains(),preset);
  await h.load(pkg);assert.deepEqual(gains(),tuned);
  assert.deepEqual(await h.save(),pkg);
  await h.load(example('maneuver-16'));assert.deepEqual(gains(),baseline);
});

test('wrist aggression defaults to legacy packets; an old board cannot silently drop tuning',async t=>{
  const h=await page(t,wristBoard);
  h.input('wrist-assist',true);
  assert.equal(h.el('wrist_aggression').valueAsNumber,50);
  assert.match(h.el('wrist-gate').textContent,/80%/);
  assert.match(h.el('wrist-depth-line').textContent,/7\.00 cm/);
  await h.upload();
  assert.ok(!Object.hasOwn(h.sent[0].water_task,'wrist_aggression'));
  h.input('wrist_aggression',0);
  assert.match(h.el('wrist-gate').textContent,/100%/);
  assert.ok(h.el('trial-upload').disabled&&h.el('trial-start').disabled);
  assert.match(h.el('wrist-status').textContent,/仅支持标准档/);
  await h.upload();await h.start();assert.equal(h.sent.length,1);
  h.input('wrist_amp_pct',70);
  h.el('wrist-standard').onclick();
  assert.equal(h.el('wrist_aggression').valueAsNumber,50);
  assert.equal(h.el('wrist_amp_pct').valueAsNumber,70);
  assert.ok(!h.el('trial-upload').disabled&&h.el('trial-start').disabled);
});

test('wrist aggression round trips, invalidates a stale plan and locks during execution',async t=>{
  const h=await page(t,{...wristBoard,water_wrist_aggression:'r66-wrist-aggression-v1'});
  h.input('wrist-assist',true);
  h.input('wrist_aggression',100);
  assert.match(h.el('wrist-gate').textContent,/60%/);
  assert.match(h.el('wrist-depth-line').textContent,/5\.25 cm/);
  h.input('depth_kp',2);
  assert.match(h.el('wrist-depth-line').textContent,/2\.63 cm/);
  h.input('depth_kp',1);
  const pkg=await h.save();
  assert.equal(pkg.water_task.wrist_aggression,100);
  for(const value of [true,-1,100.01,101,1.2,'0',null])
    assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,wrist_aggression:value}}));
  h.input('wrist-assist',false);h.input('wrist-assist',true);
  assert.equal(h.el('wrist_aggression').valueAsNumber,100);
  h.el('defaults').onclick();await h.load(pkg);
  assert.deepEqual(await h.save(),pkg);
  h.afterUpload=p=>{p.task.wrist_aggression=99;};
  await h.upload();assert.ok(h.el('trial-start').disabled);
  h.afterUpload=null;await h.upload();assert.ok(!h.el('trial-start').disabled);
  h.input('wrist_aggression',0);
  assert.ok(h.el('trial-start').disabled);
  await h.upload();await h.start();
  assert.equal(h.sent.at(-1).water_task.wrist_aggression,0);
  assert.equal(h.sent.at(-1).action,'water_launch');
  assert.ok(h.el('wrist_aggression').disabled&&h.el('wrist-standard').disabled);
});

test('variable close is true-only, independent of aggression and exclusive to the V3 assisted task',()=>{
  const pkg=example('wrist-variable-16'),fixed=example('wrist-16'),task=pkg.water_task;
  assert.deepEqual(task,{...fixed.water_task,wrist_variable:true});
  const board={id:16,wrist:2,weight_mn:70,w4_extra_um:680,task};
  assert.ok(matchesTask(board,checkPackage(pkg)));
  assert.ok(!matchesTask(board,fixed)&&!matchesTask({...board,task:fixed.water_task},pkg));
  for(const wrist_variable of [false,0,1,'true',null,{},[],undefined]){
    const bad={...task,wrist_variable};
    assert.throws(()=>checkPackage({...pkg,water_task:bad}),/无级收腕/);
    assert.ok(!matchesTask({...board,task:bad},pkg));
  }
  const normal=example('hold-60s').water_task;
  for(const water_task of [{...normal,forward_pct:0,wrist_variable:true},{...task,wrist_assist:false},
    {...task,maneuver:false},{...task,forward_pct:1},{...task,b_deg:39},{...task,wrist_aggression:101}])
    assert.throws(()=>checkPackage({...pkg,water_task}));
  for(const change of [{schema:'dumbo-water-task/v2'},{trial_id:15},{wrist:1},{wrist_variable:true}])
    assert.throws(()=>checkPackage({...pkg,...change}));
  for(const wrist_aggression of [0,50,100]){
    const both={...task,wrist_aggression};
    assert.ok(matchesTask({...board,task:both},checkPackage({...pkg,water_task:both})));
    assert.ok(!matchesTask({...board,task:both},pkg));
  }
});

test('variable preview uses fastest-cycle percentages, fixed hold/open, signed peak slope and the new gate',async t=>{
  const h=await page(t,adjustableBoard);
  h.input('wrist-assist',true);
  assert.deepEqual(await h.save(),example('wrist-variable-16'));
  const read=key=>['close','hold','open'].map(k=>h.el('wrist-'+k+'-'+key).value);
  assert.match(h.el('wrist-hz-label').textContent,/最快单拍/);
  assert.ok(h.el('wrist-fixed-note').hidden&&!h.el('wrist-variable-note').hidden&&!h.el('wrist-cycle').hidden);
  assert.match(h.root.html,/拍内锁定.*停留和复展时长不变/);
  assert.deepEqual(read('ms'),['200 至 400','90','710']);
  assert.deepEqual(read('slope'),['+13.352','0.000','-3.761']);
  assert.match(h.el('wrist-limit').textContent,/最快单拍.*幅度上限.*PWM 指令.*非实测/);
  assert.match(h.el('wrist-cycle').textContent,/1000 至 1200 ms.*0\.83 至 1\.00 Hz.*不含拍间恢复/);
  for(const [level,gate,cm] of [[50,45,'3.94'],[0,80,'7.00'],[75,27.5,'2.41'],[100,10,'2.00']]){
    h.input('wrist_aggression',level);
    assert.equal(h.el('wrist-gate').textContent,'鳍余量门槛 '+gate+'%');
    assert.equal(h.el('wrist-depth-line').textContent,'初始静止偏深参考线 '+cm+' cm');
  }
  h.input('wrist_reverse',true);
  h.input('wrist_close_pct',30);h.input('wrist_hold_pct',10);
  assert.deepEqual(read('ms'),['300 至 450','100','600']);
  assert.deepEqual(read('slope'),['-8.901','0.000','+4.451']);
  h.input('wrist_hz',.5);h.input('wrist_hold_pct',0);h.input('wrist_close_pct',50);
  assert.deepEqual(read('ms'),['1000','0','1000']);
  assert.match(h.el('wrist-cycle').textContent,/2000 ms.*0\.50 Hz.*仅调幅/);
  h.input('wrist_variable',false);
  assert.ok(h.el('wrist-cycle').hidden&&h.el('wrist-variable-note').hidden&&!h.el('wrist-fixed-note').hidden);
  assert.match(h.el('wrist-gate').textContent,/60%/);
  assert.match(h.el('wrist-depth-line').textContent,/5\.25 cm/);
});

test('new board applies the preset to legacy tuning; explicit fixed choice and imported modes take priority',async t=>{
  const h=await page(t,adjustableBoard),key='r66.task.v3.16.2.wrist';
  const fixed=example('wrist-16');
  Object.assign(fixed.water_task,{wrist_reverse:true,wrist_aggression:75,wrist_hz:1.3});
  const cache=JSON.stringify({...fixed.water_task,weight_mn:fixed.weight_mn});
  localStorage.setItem(key,cache);
  h.input('wrist-assist',true);
  const tuned={...fixed,water_task:{...fixed.water_task,wrist_reverse:false,wrist_variable:true}};
  assert.deepEqual(await h.save(),tuned);
  assert.ok(!h.el('wrist_reverse').checked&&h.el('wrist-direction-warning').hidden);
  assert.equal(localStorage.getItem(key),cache);
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  h.input('wrist_variable',false);await h.start();
  assert.equal(h.sent.length,1);
  h.input('wrist-assist',false);h.input('wrist-assist',true);
  assert.deepEqual(await h.save(),{...fixed,water_task:{...fixed.water_task,wrist_reverse:false}});
  h.input('wrist_variable',true);
  await h.load(fixed);h.push({});
  assert.deepEqual(await h.save(),fixed);
  assert.ok(!h.el('wrist-direction-warning').hidden);
  await h.upload();assert.deepEqual(h.sent.at(-1).water_task,fixed.water_task);
  assert.match(h.el('command-status').textContent,/固定收腕/);
  assert.match(h.el('command-status').textContent,/与本机腕向相反.*2500 µs 展开/);
  await h.load(tuned);assert.deepEqual(await h.save(),tuned);
  await h.load(example('hold-60s'));assert.deepEqual(await h.save(),example('hold-60s'));
  assert.ok(!h.el('wrist_variable').checked&&h.el('wrist_variable').disabled);
  h.input('wrist-assist',true);assert.deepEqual(await h.save(),tuned);
  h.el('defaults').onclick();assert.deepEqual(await h.save(),example('wrist-variable-16'));
});

test('a late first full read can set the V1 default but cannot override an explicit offline choice',async t=>{
  const h=await page(t,variableBoard);
  h.push({fresh:false});h.push({fresh:true});
  h.input('wrist-assist',true);
  assert.ok(h.el('trial-upload').disabled);
  await flush();
  assert.ok(h.el('wrist_variable').checked&&!h.el('trial-upload').disabled);
  h.push({fresh:false});h.input('wrist_variable',false);
  h.push({fresh:true});await flush();
  assert.deepEqual(await h.save(),example('wrist-16'));
});

test('old boards create fixed tasks but never downgrade a variable import or offline draft',async t=>{
  const h=await page(t,wristBoard),pkg=example('wrist-variable-16');
  h.input('wrist-assist',true);
  assert.deepEqual(await h.save(),example('wrist-16'));
  await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  assert.match(h.el('wrist-status').textContent,/未确认.*无级收腕/);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  h.push({fresh:false});h.el('defaults').onclick();
  assert.ok(!h.el('wrist_variable').disabled);
  h.input('wrist_variable',true);h.input('wrist_reverse',false);
  h.push({fresh:true});await flush();
  h.input('wrist-assist',false);h.input('wrist-assist',true);
  assert.ok(h.el('wrist_variable').checked&&!h.el('wrist_reverse').checked&&h.el('trial-upload').disabled);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  h.input('wrist_variable',false);await h.upload();
  assert.deepEqual(h.sent[0].water_task,{...example('wrist-16').water_task,wrist_reverse:false});
});

test('variable and aggression capabilities are independent; compact state cannot grant or override a full read',async t=>{
  const h=await page(t,variableBoard);
  h.input('wrist-assist',true);
  assert.ok(h.el('wrist_variable').checked&&!h.el('trial-upload').disabled);
  h.input('wrist_aggression',80);await h.upload();assert.deepEqual(h.sent,[]);
  h.el('wrist-standard').onclick();
  await h.upload();assert.deepEqual(h.sent[0].water_task,example('wrist-variable-16').water_task);
  h.push({water_wrist_variable:'wrong'});await h.start();
  assert.ok(h.el('trial-upload').disabled&&h.el('trial-start').disabled);
  h.push({water_wrist_variable:variableBoard.water_wrist_variable});await h.start();
  assert.equal(h.sent.length,1);
  h.board.water_wrist_variable=undefined;
  await h.upload();await h.start();assert.equal(h.sent.length,1);
  assert.ok(h.el('wrist_variable').checked&&h.el('trial-upload').disabled);
  Object.assign(h.board,variableBoard);h.push({water_wrist_variable:undefined,boot_id:6});await flush();
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  h.board.water_wrist_variable='r66-wrist-variable-v2';
  await h.start();assert.ok(h.el('trial-start').disabled);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_upload']);
});

test('upload and launch require exact variable readback; post-launch mismatch never triggers a retry',async t=>{
  const h=await page(t,adjustableBoard),pkg=example('wrist-variable-16');
  Object.assign(pkg.water_task,{wrist_aggression:0,wrist_reverse:true,log_enabled:false});
  await h.load(pkg);
  for(const corrupt of [p=>delete p.task.wrist_variable,p=>p.task.wrist_variable=false,
    p=>p.task.wrist_variable=1,p=>delete p.task.wrist_aggression]){
    h.afterUpload=corrupt;await h.upload();
    assert.ok(h.el('trial-start').disabled);
  }
  h.afterUpload=null;await h.upload();
  assert.match(h.el('command-status').textContent,/无级收腕.*最快单拍/);
  delete h.board.water_plan.task.wrist_variable;
  await h.start();assert.ok(h.el('trial-start').disabled);
  assert.ok(h.sent.every(p=>p.action==='water_upload'));
  h.afterLaunch=p=>delete p.task.wrist_variable;
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/无级收腕任务回读不一致.*未重发/);
  assert.equal(h.sent.filter(p=>p.action==='water_launch').length,1);
  for(const p of h.sent)assert.deepEqual(p.water_task,pkg.water_task);
});

test('live variable commands follow the running plan and use one compact or full stroke, not the draft or fin rate',async t=>{
  const h=await page(t,variableBoard);
  h.input('wrist-assist',true);await h.upload();await h.start();
  assert.match(h.el('command-status').textContent,/已启动.*无级收腕/);
  assert.ok(h.el('wrist_variable').disabled);
  assert.match(h.root.html,/本拍指令.*非实测.*不含拍间恢复/);
  const read=()=>['close','cycle','hz','stroke'].map(k=>h.el('live-wrist-'+k).value);
  const ready={wrist:2,wrist_phase:'ready',wrist_close_ms:0,wrist_cycle_ms:0,wrist_stroke_pct:0};
  Object.assign(h.board.water,ready);
  delete h.board.pool_trial_state;
  h.push({pool_trial_state:'running',pool_trial_id:16,active:true,pwm_enabled:true,
    current_frequency_hz:1.4,water_progress:{wrist:2}});
  await flush();
  assert.ok(!h.el('wrist-variable-live').hidden);
  assert.deepEqual(read(),['0','0','0.00','0.0']);
  const before=h.requests.length;
  const beat={wrist:2,wrist_phase:'close',wrist_close_ms:287,wrist_cycle_ms:1087,wrist_stroke_pct:63.4};
  for(const wrist_phase of ['close','hold','open','recover','ready']){
    h.now+=500;h.push({water_progress:{...beat,wrist_phase}});
    assert.deepEqual(read(),['287','1087','0.92','63.4']);
  }
  h.input('wrist-assist',false);
  assert.match(h.el('running-task').textContent,/无级收腕.*最快单拍 1\.00 Hz/);
  assert.equal(h.el('live-hz').value,'1.40');
  const next={...beat,wrist_close_ms:400,wrist_cycle_ms:1200,wrist_stroke_pct:52};
  h.now+=500;h.push({water_progress:{wrist:2},water:next});
  assert.deepEqual(read(),['400','1200','0.83','52.0']);
  assert.equal(h.requests.length,before);
  Object.assign(h.board.water,beat);
  h.now+=500;h.push({water:undefined,water_progress:{...next,wrist_stroke_pct:undefined}});
  h.push({});await flush();
  assert.deepEqual(read(),['287','1087','0.92','63.4']);
  assert.equal(h.requests.length,before+1);
  h.push({pool_trial_state:'cancelled',active:false,pwm_enabled:false});await flush();
  assert.ok(h.el('wrist-variable-live').hidden);
  assert.deepEqual(read(),['--','--','--','--']);
});

test('invalid wrist timing stays editable but cannot upload, arm or export a stale valid task',async t=>{
  const h=await page(t,wristBoard);
  h.input('wrist-assist',true);
  h.input('wrist_close_pct',70);h.input('wrist_hold_pct',21);
  assert.ok(h.el('wrist-preview').hidden&&h.el('trial-upload').disabled);
  assert.match(h.el('wrist-error').textContent,/90%/);
  h.el('export-task').onclick();assert.equal(h.blob,undefined);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  h.input('wrist_hold_pct',20);
  assert.equal(h.el('wrist-open-pct').value,'10%');
  h.input('wrist_hz',.213);await h.upload();assert.deepEqual(h.sent,[]);
  h.input('wrist_hz',.21);assert.equal(h.el('wrist-error').textContent,'');
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  h.input('wrist_reverse',false);await h.start();assert.ok(h.el('trial-start').disabled);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload']);
});

test('assisted uploads remain explicit with logs off, verify both tasks, and show live S2 independently of draft',async t=>{
  const h=await page(t,wristBoard),pkg=example('wrist-16');
  Object.assign(pkg.water_task,{log_enabled:false,wrist_hz:1.23,wrist_reverse:true,ballast_g:43});
  await h.load(pkg);
  assert.deepEqual(await h.save(),pkg);
  await h.start();assert.equal(h.sent.length,0);
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  assert.match(h.el('command-status').textContent,/已回读.*0\.20 m.*1\.23 Hz.*未启动/);
  await h.start();await h.start();
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
  assert.equal(h.sent[1].plan_id,1);
  for(const p of h.sent){
    assert.equal(p.trial_id,16);assert.equal(p.wrist,2);assert.equal(p.clearance_sha256,taskProof);
    assert.deepEqual(p.water_task,pkg.water_task);
  }
  assert.match(h.el('command-status').textContent,/已启动.*池底起浮/);
  const run={wrist_phase:'close',wrist_strokes:0,wrist_pwm_us:1921,wrist_trim_mn:70.125};
  Object.assign(h.board.water,run);
  delete h.board.pool_trial_state;
  h.push({pool_trial_state:'running',pool_trial_id:16,water_progress:{wrist:2},active:true,pwm_enabled:true,
    pulse_us:[1200,1700,1921,1800,1300]});
  await flush();
  assert.ok(!h.el('wrist-live').hidden&&h.el('wrist_hz').disabled);
  assert.ok(h.el('wrist-variable-live').hidden);
  const readouts=()=>['phase','strokes','pwm','trim'].map(k=>h.el('live-wrist-'+k).value);
  assert.deepEqual(readouts(),['收拢','0','1921','70.13']);
  assert.equal(h.el('pulse-2').textContent,'1921');
  const before=h.requests.length;
  h.input('wrist-assist',false);
  assert.match(h.el('running-task').textContent,/0\.20 m.*1\.23 Hz.*急停.*日志关/);
  Object.assign(h.board.water,{wrist_phase:'recover',wrist_strokes:3,wrist_pwm_us:2500,wrist_trim_mn:62});
  h.now+=500;h.push({});h.push({});await flush();
  assert.equal(h.requests.length,before+1);
  assert.deepEqual(readouts(),['恢复','3','2500','62.00']);
  for(const [phase,label] of Object.entries({ready:'就绪',prepare:'准备',close:'收拢',hold:'停留',open:'复展',recover:'恢复'})){
    h.now+=500;h.push({water_progress:{wrist:2,...run,wrist_phase:phase}});
    assert.equal(h.el('live-wrist-phase').value,label);
  }
  assert.equal(h.requests.length,before+1);
  h.push({pool_trial_reason:'duration_reached_manual_stop'});assert.match(h.el('stage').textContent,/等待人工急停/);
  window.dispatchEvent(new Event('trial-stop'));
  h.push({pool_trial_state:'cancelled',pwm_enabled:false,active:false});await flush();
  assert.ok(h.el('wrist-live').hidden&&h.el('trial-start').disabled);
  assert.deepEqual(readouts(),['--','--','--','--']);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
  assert.ok(h.requests.every(p=>['/gcs/api/trial','/gcs/api/motion'].includes(p)));
});

test('old controller keeps assisted drafts offline without fallback, ordinary and maneuver imports stay unchanged',async t=>{
  const h=await page(t,fastBoard),pkg=example('wrist-16');
  h.input('wrist-assist',true);
  assert.match(h.el('wrist-status').textContent,/未确认/);
  await h.upload();await h.start();
  await h.load(pkg);assert.deepEqual(await h.save(),pkg);
  assert.ok(h.el('trial-upload').disabled);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  for(const old of [fastPackage(16),example('maneuver-15'),example('hold-60s')]){
    await h.load(old);
    assert.ok(!h.el('wrist-assist').checked&&h.el('wrist-gait').hidden);
    assert.deepEqual(await h.save(),old);
    await h.upload();assert.deepEqual(h.sent.at(-1).water_task,old.water_task);
  }
});

test('wrist preflight needs V1 capability, original proof, allocator and context, not maneuver capability',async t=>{
  const h=await page(t,wristBoard);h.input('wrist-assist',true);
  for(const [k,v] of Object.entries({water_wrist_assist:'new',water_task_sha256:'other',water_task_version:2,
    water_allocator:'other',parameter_revision:7,session_id:8,boot_id:6,device_id:'other'})){
    const old=h.board[k];h.board[k]=v;
    await h.upload();assert.equal(h.sent.length,0,k);
    if(old===undefined)delete h.board[k];else h.board[k]=old;
    h.now+=1000;h.push({fresh:false});h.push({fresh:true});await flush();
  }
  await h.upload();assert.equal(h.sent.length,1);
  h.push({water_wrist_assist:'wrong'});await h.start();
  assert.ok(h.el('trial-start').disabled&&h.el('trial-upload').disabled);
  h.push({water_wrist_assist:undefined});await h.start();assert.equal(h.sent.length,1);
});

test('incomplete or replaced wrist plans cannot launch and an inconsistent running task is never retried',async t=>{
  const h=await page(t,wristBoard);await h.load(example('wrist-16'));
  for(const corrupt of [p=>delete p.task.wrist_reverse,p=>p.task.wrist_hz=1.01,p=>p.task.wrist_assist=1,
    p=>p.task.maneuver=false,p=>p.plan_id--,p=>p.prior_session++]) {
    h.afterUpload=corrupt;await h.upload();
    assert.ok(h.el('trial-start').disabled);
  }
  h.afterUpload=null;
  for(const corrupt of [p=>p.task.wrist_reverse=!p.task.wrist_reverse,p=>delete p.task.wrist_hold_pct,p=>p.plan_id=99,
    ()=>delete h.board.water_wrist_assist]){
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    corrupt(h.board.water_plan);await h.start();
    assert.ok(h.el('trial-start').disabled);
  }
  assert.ok(h.sent.every(p=>p.action==='water_upload'));
  Object.assign(h.board,wristBoard);h.push({fresh:false});h.push({fresh:true});await flush();
  h.afterLaunch=p=>delete p.task.wrist_amp_pct;
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/扑腕任务回读不一致.*未重发/);
  assert.equal(h.sent.filter(p=>p.action==='water_launch').length,1);
});

test('stop and disconnect cancel a pending wrist launch without automatic retry',async t=>{
  const h=await page(t,wristBoard);
  h.input('wrist-assist',true);
  for(const cancel of [()=>window.dispatchEvent(new Event('trial-stop')),()=>h.push({fresh:false})]){
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    h.beforeRead=()=>{h.beforeRead=null;cancel();};
    await h.start();h.push({fresh:true});await flush();await h.start();
    assert.ok(h.el('trial-start').disabled);
  }
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_upload']);
});

test('V3 grasp requires six exact fields, extended #16, no thrust or other wrist and maneuver options',()=>{
  const pkg=example('grasp-16'),task=pkg.water_task;
  const board={id:16,wrist:2,weight_mn:70,w4_extra_um:680,task};
  const patch=change=>({...pkg,water_task:{...task,...change}});
  assert.ok(matchesTask(board,checkPackage(pkg)));
  for(const key of ['wrist_grasp','wrist_reverse','grasp_release_cm','grasp_close_ms','grasp_travel_cm','grasp_auto_release']){
    const edited={...task};
    delete edited[key];
    assert.throws(()=>checkPackage({...pkg,water_task:edited}),key);
    assert.ok(!matchesTask({...board,task:edited},pkg),key);
    edited[key]=typeof task[key]==='boolean'?!task[key]:task[key]+1e-7;
    assert.ok(!matchesTask({...board,task:edited},pkg),key);
  }
  for(const [key,min,max] of [['grasp_release_cm',10,100],['grasp_close_ms',1000,6000],['grasp_travel_cm',10,200],['grasp_dwell_ms',100,3000]]){
    for(const value of [min,max])checkPackage(patch({[key]:value}));
    for(const value of [min-1,max+1,min+.1,null,String(min),true])assert.throws(()=>checkPackage(patch({[key]:value})),key);
  }
  for(const change of [{schema:'dumbo-water-task/v2'},{trial_id:15},{wrist:1},{wrist_grasp:true}])
    assert.throws(()=>checkPackage({...pkg,...change}));
  for(const change of [{forward_pct:1},{b_deg:39},{wrist_grasp:false},{wrist_grasp:1},{wrist_reverse:true},
    {wrist_reverse:1},{grasp_auto_release:0},{grasp_auto_release:'false'},{grasp_auto_release:null},
    {maneuver:false},{maneuver:true},{fast_stroke:false},{fast_stroke:true,stroke_ratio:1.5,lift_ratio:1},
    {wrist_aggression:50},{wrist_variable:true},{wrist_assist:false},example('wrist-variable-16').water_task])
    assert.throws(()=>checkPackage(patch(change)));
  for(const key of wristKeys.filter(k=>k!=='wrist_reverse'))
    assert.throws(()=>checkPackage(patch({[key]:example('wrist-16').water_task[key]})),key);
  const ordinary=example('hold-60s');
  ordinary.trial_id=16;ordinary.water_task.forward_pct=0;
  for(const key of ['wrist_grasp','grasp_travel_cm','grasp_auto_release'])
    assert.throws(()=>checkPackage({...ordinary,water_task:{...ordinary.water_task,[key]:task[key]}}));
  checkPackage(patch({grasp_auto_release:true,log_enabled:false}));
});

test('grasp is opt-in and isolates old direction, thrust, timing and automatic release across modes',async t=>{
  const h=await page(t,{...adjustableBoard,...graspBoard,...fastBoard,water_maneuver:'r66-maneuver-v1'});
  const pkg=example('grasp-16'),key='r66.task.v3.16.2';
  const old=JSON.stringify({wrist_reverse:false,wrist_variable:true,wrist_aggression:73,wrist_hz:1.32});
  localStorage.setItem(key+'.wrist',old);
  localStorage.setItem(key,'{"forward_pct":100}');
  assert.ok(!h.el('wrist-grasp').checked&&h.el('grasp-settings').hidden);
  h.input('wrist-assist',true);assert.ok(!h.el('wrist_reverse').checked);
  h.input('wrist-grasp',true);
  assert.deepEqual(await h.save(),pkg);
  assert.ok(!h.el('wrist-assist').checked&&!h.el('wrist_variable').checked&&h.el('wrist_reverse').disabled);
  assert.ok(!h.el('wrist_reverse').checked&&!h.el('grasp_auto_release').checked&&!h.el('grasp-settings').hidden);
  for(const id of ['wrist-gait','trial-modes','maneuver-row','fast-stroke-row','forward-row','forward-guard'])
    assert.ok(h.el(id).hidden,id);
  assert.match(h.root.html,/全展 500 µs.*全收 2500 µs/);
  assert.match(h.root.html,/主动双鳍下推.*无水平导航/);
  assert.match(h.el('grasp-contact').textContent,/放置处.*80 cm.*压力计.*23 cm.*1200 ms.*不代表抓牢/);
  assert.match(h.el('grasp-destination').textContent,/水面下 20 cm.*到位保持闭合/);
  assert.match(h.el('plan').textContent,/#16.*零前推.*抓取.*B ≤ 40°.*仅提醒/);
  h.input('grasp_release_cm',45);h.input('grasp_travel_cm',100);h.input('grasp_close_ms',3200);
  h.input('grasp_auto_release',true);
  assert.match(h.el('grasp-destination').textContent,/45 cm.*稳定 1 s.*慢展释放/);
  assert.match(h.el('grasp-contact').textContent,/100 cm.*48 cm.*3200 ms/);
  const tuned=await h.save();
  assert.equal(tuned.water_task.grasp_auto_release,true);
  h.input('wrist-assist',true);
  assert.ok(!h.el('wrist-grasp').checked&&h.el('grasp-settings').hidden&&!h.el('wrist_reverse').checked);
  assert.equal(h.el('wrist_aggression').valueAsNumber,73);
  assert.equal(localStorage.getItem(key+'.wrist'),old);
  h.input('wrist-grasp',true);
  assert.deepEqual((await h.save()).water_task,{...tuned.water_task,grasp_auto_release:false});
  h.el('defaults').onclick();assert.deepEqual(await h.save(),pkg);
  const prior=fastPackage(16);
  await h.load(prior);assert.ok(!h.el('wrist-grasp').checked);
  h.input('wrist-grasp',true);
  assert.deepEqual((await h.save()).water_task,{...pkg.water_task,ballast_g:prior.water_task.ballast_g});
  await h.load(tuned);assert.deepEqual(await h.save(),tuned);
  h.input('wrist-grasp',false);
  assert.ok(h.el('trial-upload').disabled&&!h.el('forward-guard').hidden);
  assert.ok(!Object.hasOwn((await h.save()).water_task,'wrist_grasp'));
  assert.deepEqual(h.sent,[]);
});

test('invalid grasp drafts cannot export, upload or keep a previous launch confirmation',async t=>{
  const h=await page(t,graspBoard);
  h.input('wrist-grasp',true);
  for(const [key,value] of [['grasp_release_cm',101],['grasp_close_ms',2000.1],['grasp_travel_cm','']]){
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    const before=h.sent.length;
    h.input(key,value);
    assert.ok(h.el('grasp-preview').hidden&&h.el('trial-upload').disabled&&h.el('trial-start').disabled);
    assert.match(h.el('grasp-error').textContent,/整数/);
    h.el('export-task').onclick();assert.equal(h.blob,undefined);
    await h.upload();await h.start();assert.equal(h.sent.length,before);
    h.input(key,example('grasp-16').water_task[key]);
    assert.ok(h.el('trial-start').disabled&&!h.el('grasp-preview').hidden);
  }
  await h.upload();h.input('grasp_auto_release',true);
  await h.start();assert.ok(h.sent.every(p=>p.action==='water_upload'));
});

test('offline and older controllers preserve grasp packages without granting or downgrading them',async t=>{
  const h=await page(t,adjustableBoard),pkg=example('grasp-16');
  h.push({fresh:false});await h.load(pkg);
  assert.match(h.el('grasp-status').textContent,/离线/);
  assert.ok(h.el('wrist-grasp').checked&&!h.el('grasp_close_ms').disabled);
  h.input('grasp_close_ms',4100);pkg.water_task.grasp_close_ms=4100;
  assert.deepEqual(await h.save(),pkg);
  h.push({fresh:true});await flush();
  assert.match(h.el('grasp-status').textContent,/未确认.*抓取/);
  h.push({water_wrist_grasp:graspBoard.water_wrist_grasp});
  assert.ok(h.el('trial-upload').disabled&&h.el('trial-start').disabled);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  assert.deepEqual(await h.save(),pkg);
  h.input('wrist-assist',true);await h.upload();
  assert.deepEqual(h.sent[0].water_task,example('wrist-variable-16').water_task);
});

test('grasp needs its own capability, proof, allocator and matching context at preflight and readback',async t=>{
  const h=await page(t,graspBoard);
  const reconnect=async()=>{h.push({fresh:false});h.push({fresh:true});await flush();};
  h.input('wrist-grasp',true);
  assert.match(h.el('grasp-status').textContent,/主板支持抓取/);
  for(const [key,value] of Object.entries({water_wrist_grasp:'r66-wrist-grasp-v2',water_task_version:2,
    water_allocator:'other',water_task_sha256:'other',session_id:9,parameter_revision:8})){
    const prev=h.board[key];h.board[key]=value;
    await h.upload();assert.equal(h.sent.length,0,key);
    if(prev===undefined)delete h.board[key];else h.board[key]=prev;
    await reconnect();
  }
  h.afterUpload=()=>delete h.board.water_wrist_grasp;
  await h.upload();assert.ok(h.el('trial-start').disabled);
  Object.assign(h.board,graspBoard);h.afterUpload=null;await reconnect();
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  h.push({water_wrist_grasp:'wrong'});assert.ok(h.el('trial-upload').disabled);
  h.push({water_wrist_grasp:undefined});await h.start();assert.ok(h.el('trial-start').disabled);
  await h.upload();delete h.board.water_wrist_grasp;await h.start();
  assert.ok(h.el('trial-start').disabled&&h.sent.every(p=>p.action==='water_upload'));
});

test('grasp plan changes, wrong direction and dropped release policy block launch; an accepted mismatch is never retried',async t=>{
  const h=await page(t,graspBoard),pkg=example('grasp-16');
  Object.assign(pkg.water_task,{grasp_auto_release:true,grasp_release_cm:32,grasp_close_ms:3500,
    grasp_travel_cm:75,log_enabled:false,ballast_g:43});
  await h.load(pkg);
  for(const corrupt of [p=>delete p.task.wrist_grasp,p=>p.task.wrist_reverse=true,p=>p.task.wrist_variable=true,
    p=>p.task.grasp_auto_release=false,p=>delete p.task.grasp_auto_release,p=>p.task.grasp_close_ms+=.0001]){
    h.afterUpload=corrupt;await h.upload();assert.ok(h.el('trial-start').disabled);
  }
  h.afterUpload=null;
  for(const corrupt of [p=>p.task.grasp_release_cm++,p=>p.task.grasp_travel_cm++,p=>p.task.grasp_auto_release=false,
    p=>p.plan_id=99,p=>p.prior_session++,p=>p.task.wrist_reverse=true]){
    await h.upload();assert.ok(!h.el('trial-start').disabled);
    corrupt(h.board.water_plan);await h.start();
    assert.ok(h.el('trial-start').disabled);
  }
  assert.ok(h.sent.every(p=>p.action==='water_upload'));
  h.afterLaunch=p=>delete p.task.grasp_auto_release;
  await h.upload();await h.start();await h.start();
  assert.match(h.el('command-status').textContent,/抓取任务回读不一致.*未重发/);
  assert.equal(h.sent.filter(p=>p.action==='water_launch').length,1);
  for(const p of h.sent)assert.deepEqual(p.water_task,pkg.water_task);
});

test('grasp defaults to holding, can start deeper than release and follows full and compact running phases only',async t=>{
  const h=await page(t,graspBoard),pkg=example('grasp-16');
  h.input('wrist-grasp',true);
  h.push({depth_sensor_valid:true,depth_sensor_m:.45});
  await h.upload();
  assert.match(h.el('command-status').textContent,/已回读.*抓取.*水面下 20 cm.*保持闭合.*提醒 60 s/);
  await h.start();
  assert.match(h.el('command-status').textContent,/已启动.*抓取/);
  assert.ok(h.el('grasp_auto_release').disabled&&h.el('grasp_close_ms').disabled);
  assert.deepEqual(h.sent.map(p=>p.action),['water_upload','water_launch']);
  assert.equal(h.sent[1].plan_id,1);
  for(const p of h.sent){
    assert.equal(p.trial_id,16);assert.equal(p.wrist,2);assert.equal(p.clearance_sha256,taskProof);
    assert.deepEqual(p.water_task,pkg.water_task);
  }
  const seek={wrist:2,wrist_phase:'seek',wrist_strokes:0,wrist_pwm_us:500,wrist_trim_mn:69.5};
  delete h.board.pool_trial_state;Object.assign(h.board.water,seek);
  h.push({pool_trial_state:'running',pool_trial_id:16,active:true,pwm_enabled:true,water_progress:{wrist:2}});
  await flush();
  const read=()=>['phase','strokes','pwm','trim'].map(k=>h.el('live-wrist-'+k).value);
  assert.ok(!h.el('grasp-live').hidden&&!h.el('wrist-live').hidden&&h.el('wrist-variable-live').hidden);
  assert.match(h.root.html,/非实测抓牢或释放/);
  assert.equal(h.el('label-wrist-strokes').textContent,'已合拢 / 次');
  assert.deepEqual(read(),['展腕下沉','0','500','69.50']);
  const before=h.requests.length;
  Object.assign(h.board.water,{wrist_phase:'touch'});
  h.now+=500;h.push({});h.push({});await flush();
  assert.equal(h.requests.length,before+1);
  assert.equal(read()[0],'疑似接触');
  h.input('wrist-assist',true);
  assert.match(h.el('running-task').textContent,/抓取演示.*到位保持闭合.*急停.*提醒 60 s/);
  for(const [phase,label,count,us] of [['grasp','缓慢合拢',0,1500],['secure','闭合保持',1,2500],
    ['lift','抓持上浮',1,2500],['arrived','到位保持',1,2500]]){
    h.now+=500;h.push({water_progress:{...seek,wrist_phase:phase,wrist_strokes:count,wrist_pwm_us:us}});
    assert.deepEqual(read(),[label,String(count),String(us),'69.50']);
  }
  assert.equal(h.requests.length,before+1);
  h.push({pool_trial_reason:'duration_reached_manual_stop'});assert.match(h.el('stage').textContent,/等待人工急停/);
  h.push({pool_trial_state:'cancelled',active:false,pwm_enabled:false});await flush();
  assert.ok(h.el('grasp-live').hidden&&h.el('wrist-live').hidden);
  assert.deepEqual(read(),['--','--','--','--']);
});

test('C4 grasp requires hybrid capability, isolated settings and a new board readback',async t=>{
  const h=await page(t,{...graspBoard,water_c5:c5Id,water_c5_sha256:c5Sha,water_c5_proof:c5Proof,
    protection_enabled:true,overcurrent_stop_supported:true});
  const pkg=example('grasp-c4-16');
  for(const patch of [{grasp_c4_beta_pct:101},{grasp_c4_beta_pct:1.5},{a_deg:43},{log_enabled:false},
                      {w480_beta_pct:50},{w480_wrist_hz:1},{wrist_grasp:false}]){
    assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,...patch}}));
  }
  h.input('wrist-grasp',true);h.input('grasp-c4',true);
  assert.ok(h.el('trial-upload').disabled&&h.el('grasp_auto_release').checked);
  await h.upload();
  assert.equal(h.sent.length,0);
});

test('C4 immediate release is shown only when enabled on a capable board',async t=>{
  const h=await page(t,{...graspBoard,water_c5:c5Id,water_c5_sha256:c5Sha,water_c5_proof:c5Proof,
    protection_enabled:true,overcurrent_stop_supported:true,water_grasp_lift:'c4-grasp-v1',
    water_c4:c4Id,water_c4_sha256:c4Sha,water_grasp_release_on_reach:true,water_grasp_lead:true});
  await h.load(example('grasp-c4-16'));
  assert.match(h.el('grasp-release-note').textContent,/即慢展释放.*紫灯同步/);
  await h.upload();
  assert.match(h.el('command-status').textContent,/C4.*即慢展释放.*紫灯同步/);
  h.input('grasp_auto_release',false);
  assert.match(h.el('grasp-destination').textContent,/到位保持闭合/);
});

test('1.9.4 station retains immediate release text for a 1.9.5 board even without the new key',async t=>{
  const h=await page(t,{...graspBoard,water_c5:c5Id,water_c5_sha256:c5Sha,water_c5_proof:c5Proof,
    protection_enabled:true,overcurrent_stop_supported:true,water_grasp_lift:'c4-grasp-v1',
    water_c4:c4Id,water_c4_sha256:c4Sha},'1.9.5-n8r8');
  const pkg=example('grasp-c4-16');delete pkg.water_task.grasp_lead_cm;
  await h.load(pkg);
  await h.upload();
  assert.match(h.el('command-status').textContent,/即慢展释放/);
});

test('C4 grasp import shows the cue and beta changes invalidate launch',async t=>{
  const h=await page(t,{...graspBoard,water_c5:c5Id,water_c5_sha256:c5Sha,water_c5_proof:c5Proof,
    protection_enabled:true,overcurrent_stop_supported:true,water_grasp_lift:'c4-grasp-v1',water_c4:c4Id,water_c4_sha256:c4Sha});
  const pkg=example('grasp-c4-16');delete pkg.water_task.grasp_lead_cm;
  await h.load(pkg);
  assert.deepEqual(await h.save(),pkg);
  assert.ok(h.el('log_enabled').checked&&h.el('log_enabled').disabled);
  await h.upload();
  assert.equal(h.sent[0].water_task.grasp_c4_beta_pct,50);
  assert.match(h.el('command-status').textContent,/C4.*5 s.*紫灯/);
  h.input('grasp_c4_beta_pct',0);
  assert.ok(h.el('trial-start').disabled);
  await h.load(example('grasp-16'));
  assert.ok(!h.el('grasp-c4').checked&&!h.el('grasp_auto_release').checked);
});

test('explicit slow release and missed contact display board commands, not an inferred grasp result',async t=>{
  const h=await page(t,graspBoard);
  h.input('wrist-grasp',true);h.input('grasp_auto_release',true);
  h.push({depth_sensor_valid:true,depth_sensor_m:.1});
  await h.upload();await h.start();
  assert.deepEqual(h.sent.map(p=>p.water_task.grasp_auto_release),[true,true]);
  assert.match(h.el('command-status').textContent,/已启动.*稳定 1 s.*慢展释放/);
  delete h.board.pool_trial_state;
  for(const [phase,label,count,us] of [['release',/慢展释放/,1,1600],['done',/已发释放指令.*定深/,1,500],
    ['missed',/未接触或过浅.*展腕返回/,0,500]]){
    h.push({pool_trial_state:'running',pool_trial_id:16,pwm_enabled:true,active:true,
      water_progress:{wrist:2,wrist_phase:phase,wrist_strokes:count,wrist_pwm_us:us,wrist_trim_mn:70}});
    await flush();assert.match(h.el('live-wrist-phase').value,label);
    assert.equal(h.el('live-wrist-strokes').value,String(count));
    assert.equal(h.el('live-wrist-pwm').value,String(us));
  }
  h.push({fresh:false});assert.ok(h.el('grasp-live').hidden);
  assert.equal(h.el('live-wrist-phase').value,'--');
});

test('wrist startup delay is an integer from 1 to 15 and a plan change needs new readback',async t=>{
  const h=await page(t,{...adjustableBoard,water_wrist_assist:'r66-wrist-v1',water_wrist_delay:'r66-wrist-delay-v1',
    overcurrent_stop_supported:false,protection_enabled:false,water_battery_ready:false});
  h.input('wrist-assist',true);
  assert.equal((await h.save()).water_task.wrist_delay_s,1);
  assert.match(h.el('trial-power').textContent,/电源保护关/);
  for(const n of [0,1.5,16]){
    h.input('wrist_delay_s',n);
    assert.match(h.el('wrist-error').textContent,/不应期/);
    assert.ok(h.el('trial-upload').disabled);
  }
  h.input('wrist_delay_s',15);
  h.input('min_hz',.2);
  await h.upload();
  assert.equal(h.sent[0].water_task.wrist_delay_s,15);
  assert.ok(!h.el('trial-start').disabled);
  h.input('wrist_delay_s',8);
  assert.ok(h.el('trial-start').disabled);
  await h.upload();await h.start();
  assert.equal(h.sent[2].water_task.wrist_delay_s,8);
});
test('a delay imported on an old board cannot be silently omitted',async t=>{
  const h=await page(t,{...adjustableBoard,water_wrist_assist:'r66-wrist-v1'}),pkg=example('wrist-16');
  pkg.water_task.wrist_delay_s=12;
  await h.load(pkg);
  assert.equal((await h.save()).water_task.wrist_delay_s,12);
  await h.upload();assert.deepEqual(h.sent,[]);
});

test('grasp contact tuning survives readback, edits invalidate, defaults reset only thresholds',async t=>{
  const h=await page(t,graspBoard);
  h.input('wrist-grasp',true);
  h.input('grasp_close_ms',6000);
  h.input('grasp_dwell_ms',1200);
  h.input('grasp_band_mm',2);
  assert.ok(h.el('trial-upload').disabled);
  h.input('grasp_band_mm',7);
  await h.upload();
  assert.equal(h.sent[0].water_task.grasp_dwell_ms,1200);
  assert.match(h.el('contact-readback').textContent,/1200 ms/);
  h.input('grasp_margin_cm',7);
  assert.ok(h.el('trial-start').disabled);
  h.el('contact-reset').onclick();
  const task=(await h.save()).water_task;
  assert.equal(task.grasp_dwell_ms,100);
  assert.equal(task.grasp_close_ms,6000);
  assert.equal(task.wrist_reverse,false);
});

test('v3 migrates S6 draft times once and leaves imported durations intact',async t=>{
  const h=await page(t,graspBoard),pkg=example('grasp-16');
  Object.assign(pkg.water_task,{wait_s:30,grasp_close_ms:2000,grasp_dwell_ms:300});
  localStorage.setItem('r66.task.v3.16.2.grasp',JSON.stringify(pkg.water_task));
  h.input('wrist-grasp',true);
  const v3=(await h.save()).water_task;
  assert.deepEqual(v3,{...pkg.water_task,grasp_close_ms:1200,grasp_dwell_ms:100});
  await h.load(pkg);
  assert.deepEqual(await h.save(),pkg);
});

const fullBoard={water_c5:c5Id,water_c5_sha256:c5Sha,water_c5_proof:c5Proof,
  protection_enabled:true,overcurrent_stop_supported:true,water_c4:c4Id,water_c4_sha256:c4Sha};
test('W480 starts fins first, preserves delay on round trip, and invalidates stale launch',async t=>{
  const h=await page(t,{...fullBoard,water_w480_delay:true});
  h.input('full-wrist',true);
  assert.equal((await h.save()).water_task.w480_delay_s,5);
  for(const n of [0,1.5,16]){
    h.input('w480_delay_s',n);
    assert.ok(h.el('trial-upload').disabled);
  }
  h.input('w480_delay_s',8);
  const saved=await h.save();
  await h.load(saved);
  await h.upload();
  assert.equal(h.sent[0].water_task.w480_delay_s,8);
  assert.match(h.el('command-status').textContent,/不应期 8 s/);
  assert.ok(!h.el('trial-start').disabled);
  h.input('w480_delay_s',15);
  assert.ok(h.el('trial-start').disabled);
  h.afterUpload=plan=>{delete plan.task.w480_delay_s;};
  await h.upload();
  assert.ok(h.el('trial-start').disabled);
});
test('W480 on older firmware permits only its original one-second delay',async t=>{
  const h=await page(t,fullBoard);
  h.input('full-wrist',true);
  await h.upload();
  assert.equal(h.sent.length,0);
  h.input('w480_delay_s',1);
  await h.upload();
  assert.equal(h.sent[0].water_task.w480_delay_s,undefined);
  assert.ok(!h.el('trial-start').disabled);
});

test('routes use distinct drafts and share depth PID with grasp and full stroke',async t=>{
  const h=await page(t,{...fullBoard,...graspBoard,water_w480_delay:true,water_route:'w480-route-v1',water_grasp_lead:true});
  h.input('route-cycle',true);
  assert.deepEqual(await h.save(),example('route-cycle-16'));
  await h.upload();
  assert.ok(!h.el('trial-start').disabled);
  h.input('route-cm-2',15);
  assert.ok(h.el('trial-start').disabled&&h.el('trial-upload').disabled);
  h.input('route-cm-2',85);
  h.input('route-yaw-1',-30);
  await h.upload();
  assert.deepEqual(h.sent.at(-1).water_task.route_yaw,[0,-30,-15,0]);
  h.input('route-cruise',true);
  assert.deepEqual(await h.save(),example('route-cruise-16'));
  await h.upload();
  assert.ok(!h.el('trial-start').disabled);
  h.input('depth_kp',2.4);
  h.input('depth_ki',.11);
  h.input('depth_kd',2.5);
  for(const id of ['route-cycle','wrist-grasp','full-wrist','route-cruise']){
    h.input(id,true);
    const a=(await h.save()).water_task;
    assert.deepEqual([a.depth_kp,a.depth_ki,a.depth_kd],[2.4,.11,2.5]);
    if(id==='route-cycle')assert.deepEqual(a.route_cm,[70,10,85,10]);
  }
  h.afterUpload=p=>{p.task.route_cm[0]++;};
  await h.upload();assert.ok(h.el('trial-start').disabled);
});
test('route fields fail closed on old firmware and malformed packages',async t=>{
  const h=await page(t,{...fullBoard,water_w480_delay:true});
  for(const name of ['route-cycle-16','route-cruise-16']){
    const pkg=example(name);
    await h.load(pkg);
    assert.deepEqual(await h.save(),pkg);
    await h.upload();assert.equal(h.sent.length,0);
    for(const patch of [{route_kind:true},{route_cm:[-1]},{route_yaw:[0,0,0,181]}])
      assert.throws(()=>checkPackage({...pkg,water_task:{...pkg.water_task,...patch}}));
  }
});
