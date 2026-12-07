'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const script=fs.readFileSync(path.join(__dirname,'../main/web/index.html'),'utf8').match(/<script>([\s\S]*?)<\/script>/)[1];
const tick=()=>new Promise(resolve=>setImmediate(resolve));
async function settle(){for(let i=0;i<12;i++)await tick();}
function fixture(){
  const elements=new Map(),requests=[];
  const element=id=>{
    if(!elements.has(id))elements.set(id,{value:id==='duration'?'60':id==='identifyChannel'?'1':id.startsWith('d')?'50':'20',checked:false,disabled:false,textContent:'',className:'',appendChild(){},add(){}});
    return elements.get(id);
  };
  const buttons=['off','run','single','dual','identify'].map(element);
  const state={device_id:'beacon-test',protocol:'dumbo_beacons_v1',version:'1.0.0-fh4r2',boot_confirmed:true,
    active:false,running:false,identifying:false,lease_remaining_ms:0,identify_remaining_ms:0,applied_command_id:0,
    channels:Array.from({length:10},(_,i)=>({channel:i+1,configured_enabled:false,configured_frequency_hz:20,configured_duty:.5,enabled:false,frequency_hz:20,duty:.5,output_on:false}))};
  let paused=null,release=null;
  const context={document:{getElementById:element,createElement:()=>({innerHTML:''}),querySelectorAll:selector=>selector.includes(':not')?buttons.filter(x=>x!==element('off')):buttons},
    Option:function(text,value){this.text=text;this.value=value;},setTimeout(){},AbortSignal,
    async fetch(url,options){
      const body=options.body?JSON.parse(options.body):null;
      requests.push({url,body});
      if(body){
        if(body.action===paused){paused=null;await new Promise(resolve=>{release=resolve;});}
        state.applied_command_id++;
        if(body.action==='off'){state.active=state.running=state.identifying=false;state.lease_remaining_ms=state.identify_remaining_ms=0;}
        if(body.action==='configure')for(const cfg of body.channels)Object.assign(state.channels[cfg.channel-1],{configured_enabled:cfg.enabled,configured_frequency_hz:cfg.frequency_hz,configured_duty:cfg.duty});
        if(body.action==='start'){state.active=state.running=true;state.lease_remaining_ms=body.lease_ms;}
        if(body.action==='identify'){state.active=state.identifying=true;state.identify_remaining_ms=body.lease_ms;}
        const ack={accepted:true,device_id:state.device_id,command_id:state.applied_command_id};
        return {ok:true,status:200,text:async()=>JSON.stringify(ack)};
      }
      const snapshot=JSON.stringify(state);
      return {ok:true,status:200,text:async()=>snapshot};
    }};
  vm.runInNewContext(script,context);
  return {element,requests,state,pause(action){paused=action;},release(){assert(release);release();}};
}
async function main(){
  const f=fixture();await settle();
  assert.equal(f.requests.filter(r=>r.body).length,0);
  f.element('single').onclick();f.element('dual').onclick();
  assert.equal(f.requests.filter(r=>r.body).length,0);
  console.log('PASS page_load_poll_and_presets_never_light_outputs');
  await f.element('run').onclick();
  const run=f.requests.filter(r=>r.body).map(r=>r.body);
  assert.deepEqual(run.map(c=>c.action),['off','configure','start']);
  assert.equal(run[1].channels.length,10);assert.deepEqual(run[1].channels.filter(c=>c.enabled).map(c=>c.frequency_hz),[8,13]);
  assert.equal(run[2].lease_ms,60000);
  console.log('PASS explicit_run_configures_all_ten_channels_and_uses_device_lease');
  await f.element('identify').onclick();
  assert.equal(f.requests.filter(r=>r.body).at(-1).body.lease_ms,5000);
  console.log('PASS identify_uses_five_second_device_lease');
  await f.element('off').onclick();
  f.pause('configure');
  const pending=f.element('run').onclick();await settle();
  const stopped=f.element('off').onclick();await settle();
  f.release();await Promise.all([pending,stopped]);
  const actions=f.requests.filter(r=>r.body).map(r=>r.body.action);
  assert.equal(actions.at(-1),'off');assert.equal(f.state.active,false);
  assert.equal(actions.filter(a=>a==='start').length,1);
  console.log('PASS off_cancels_pending_start_and_finishes_after_any_inflight_command');
}
main().catch(error=>{console.error(error);process.exitCode=1;});
