// Offline page tests: no browser, listener, discovery or board transport.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {mount} from './web/pages/trial.js';
import {setState} from './web/store.js';
import {taskProof} from './web/water-review.js';
import {checkPackage,matchesTask} from './web/water-package.js';

const example=name=>JSON.parse(readFileSync(new URL('./examples/water-'+name+'.json',import.meta.url)));
const flush=()=>new Promise(resolve=>setImmediate(resolve));
const fastBoard={water_fast_stroke:'r66-fast-v1'};
const fastKeys=['fast_stroke','stroke_ratio','lift_ratio'];
const wristBoard={water_wrist_assist:'r66-wrist-v1',water_maneuver:undefined};
const variableBoard={...wristBoard,water_wrist_variable:'r66-wrist-variable-v1'};
const adjustableBoard={...variableBoard,water_wrist_aggression:'r66-wrist-aggression-v1'};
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

async function page(t,capabilities={}){
  const root=container(),el=id=>root.querySelector('#'+id);
  const state={link:{connected:true,age_ms:0,version:capabilities.water_wrist_assist?'1.7.0-n8r8':'1.6.0-n8r8'},motion:{
    fresh:true,device_id:'test',boot_id:5,session_id:7,parameter_revision:3,pool_trial_state:'idle',pwm_enabled:false,active:false}};
  const board={water_task_version:3,water_task_sha256:taskProof,water_allocator:'r66-coord-v1',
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
  setState(state);mount(root);await flush();
  return h;
}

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
  assert.deepEqual(await h.save(),example('hold-60s'));
  h.input('maneuver',true);
  assert.match(h.el('plan').textContent,/A 30.00 至 45.00/);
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
  assert.deepEqual(Object.keys(task).filter(k=>k.startsWith('wrist_')).sort(),[...wristKeys].sort());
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
  assert.match(h.el('plan').textContent,/#16.*展腕.*零推进.*40°.*急停/);
  assert.match(h.root.html,/水面下 0\.20 m/);
  assert.match(h.root.html,/S2 · 腕部/);
  assert.match(h.el('wrist-direction').textContent,/展开 500.*收拢 2500/);
  assert.match(h.el('wrist-limit').textContent,/500 → 2200 → 500 µs/);
  const segments=key=>['close','hold','open'].map(k=>Number(h.el('wrist-'+k+'-'+key).value));
  assert.deepEqual(segments('ms'),[200,90,710]);
  assert.deepEqual(segments('slope'),[13.352,0,-3.761]);
  h.input('wrist_reverse',true);h.input('wrist_amp_pct',100);
  h.input('wrist_hz',.5);h.input('wrist_hold_pct',0);h.input('wrist_close_pct',50);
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
  assert.deepEqual(await h.save(),tuned);
  h.el('defaults').onclick();
  assert.deepEqual(await h.save(),pkg);
  assert.equal(localStorage.getItem(key),old);
  assert.deepEqual(h.sent,[]);
});

test('only the bottom-rise preset starts at A42 and depth 1.0/0.05/3.8; overrides survive editing and import',async t=>{
  const h=await page(t,wristBoard),pkg=example('wrist-16');
  const keys=['a_deg','depth_kp','depth_ki','depth_kd'];
  const gains=()=>keys.map(key=>h.el(key).valueAsNumber);
  const baseline=[45,.68,.13,.95],preset=[42,1,.05,3.8];
  for(const id of [15,16,10,11]){
    h.choose('kind',id);assert.deepEqual(gains(),id===11?[35,...baseline.slice(1)]:baseline);
  }
  h.input('wrist-assist',true);
  assert.deepEqual(gains(),preset);assert.deepEqual(await h.save(),pkg);
  assert.match(h.el('device-info').textContent,/1\.7\.0-n8r8/);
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
  const tuned={...fixed,water_task:{...fixed.water_task,wrist_variable:true}};
  assert.deepEqual(await h.save(),tuned);
  assert.equal(localStorage.getItem(key),cache);
  await h.upload();assert.ok(!h.el('trial-start').disabled);
  h.input('wrist_variable',false);await h.start();
  assert.equal(h.sent.length,1);
  h.input('wrist-assist',false);h.input('wrist-assist',true);
  assert.deepEqual(await h.save(),fixed);
  h.input('wrist_variable',true);
  await h.load(fixed);h.push({});
  assert.deepEqual(await h.save(),fixed);
  await h.upload();assert.deepEqual(h.sent.at(-1).water_task,fixed.water_task);
  assert.match(h.el('command-status').textContent,/固定收腕/);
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
  h.input('wrist_variable',true);h.input('wrist_reverse',true);
  h.push({fresh:true});await flush();
  h.input('wrist-assist',false);h.input('wrist-assist',true);
  assert.ok(h.el('wrist_variable').checked&&h.el('wrist_reverse').checked&&h.el('trial-upload').disabled);
  await h.upload();await h.start();assert.deepEqual(h.sent,[]);
  h.input('wrist_variable',false);await h.upload();
  assert.deepEqual(h.sent[0].water_task,{...example('wrist-16').water_task,wrist_reverse:true});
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
  h.input('wrist_reverse',true);await h.start();assert.ok(h.el('trial-start').disabled);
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
  for(const corrupt of [p=>p.task.wrist_reverse=true,p=>delete p.task.wrist_hold_pct,p=>p.plan_id=99,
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
