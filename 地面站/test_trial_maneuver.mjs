// Offline page tests: no browser, listener, discovery or board transport.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {mount} from './web/pages/trial.js';
import {setState} from './web/store.js';
import {taskProof} from './web/water-review.js';

const example=name=>JSON.parse(readFileSync(new URL('./examples/water-'+name+'.json',import.meta.url)));
const flush=()=>new Promise(resolve=>setImmediate(resolve));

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
  const state={link:{connected:true,age_ms:0,version:'1.6.0-n8r8'},motion:{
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
