/* DOM state tests only: no browser, network, hardware, or PWM. */
const assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs'),path=require('node:path');
const range=require('./web/servo-range.js');
const baseline={min_angle:100,neutral:700,max_angle:1300,inversion:1};
for(const delta of [-100,0,175,2796]){
  const p=range.shift(baseline,delta);
  assert.equal(p.max_angle-p.min_angle,1200);assert.equal(p.neutral-p.min_angle,600);
  assert.equal(p.neutral,baseline.neutral+delta);
}
for(const delta of [-101,2797,0.5,NaN])assert.throws(()=>range.shift(baseline,delta));
assert.equal(baseline.neutral,700);

const nodes=new Map();
function element(){return {value:'',disabled:false,dataset:{},textContent:'',isConnected:true,classList:{toggle(){}},querySelectorAll(){return []}};}
const liveNodes=new Map();
for(const id of ['live-offset-number','live-offset-slider','live-offset-summary','live-offset-reset'])liveNodes.set(id,element());
liveNodes.set('servo-form',{elements:Object.fromEntries(['min_angle','neutral','max_angle'].map(k=>[k,element()]))});
const draft={channels:[{parameters:{...baseline}}]};
const liveContext={window:{},ServoRange:range,structuredClone,Number,Math,selectedServo:0,servoDraft:draft,servoDirty:false,
 $:id=>liveNodes.get(id),setText:(id,v)=>{if(liveNodes.has(id))liveNodes.get(id).textContent=v;},drawReadback(){},state:{source:'offline'},document:{querySelectorAll(){return []}}};
vm.createContext(liveContext);vm.runInContext(fs.readFileSync(path.join(__dirname,'web/servo-live.js'),'utf8'),liveContext);
liveContext.resetLiveRange();liveContext.shiftLiveRange(100,false);liveContext.shiftLiveRange(200,true);
assert.equal(draft.channels[0].parameters.neutral,900);assert.equal(draft.channels[0].parameters.max_angle,1500);
assert.equal(draft.channels[0].parameters.inversion,1);assert.equal(liveNodes.get('servo-form').elements.min_angle.value,300);
liveContext.shiftLiveRange(0,true);assert.equal(draft.channels[0].parameters.neutral,700);
nodes.set('main',{querySelector(){return {after(){}}}});
const state={source:'live',link:{connected:true,device_id:'fixture'},motion:{boot_id:7,fresh:true,active:false,pwm_enabled:false,internal_imu_mount_available:true},servo_live:{active:false}};
let stored={device_id:'fixture',boot_id:7,angles_deg:[90,0,180],saved:true},posts=[];
const context={state,console,
  $:id=>nodes.get(id),button:(id,label)=>`<button id="${id}">${label}</button>`,
  setText:(id,value)=>{if(nodes.has(id))nodes.get(id).textContent=value;},
  api:async(url,body)=>{assert.equal(url,'/gcs/api/imu/mount');if(body){posts.push(body);stored={...stored,angles_deg:body.angles_deg};}return structuredClone(stored);},
  document:{createElement(){const section=element();Object.defineProperty(section,'innerHTML',{set(html){
    for(const match of html.matchAll(/id="([^"]+)"/g))nodes.set(match[1],element());
    const inputs=[0,1,2].map(i=>nodes.get('imu-angle-'+i));const form=nodes.get('imu-mount-form');
    form.elements=Object.fromEntries(inputs.map((e,i)=>['angle'+i,e]));form.querySelectorAll=()=>inputs;form.reportValidity=()=>true;
  }});return section;}}
};vm.createContext(context);vm.runInContext(fs.readFileSync(path.join(__dirname,'web/imu-mount.js'),'utf8'),context);
(async()=>{
 context.mountImuInstallation();await new Promise(setImmediate);
 const form=nodes.get('imu-mount-form');assert.equal(form.elements.angle0.value,90);
 assert(!form.elements.angle0.disabled);assert(nodes.get('imu-mount-write').disabled);
 form.elements.angle1.value='-15';form.elements.angle1.oninput();assert(!nodes.get('imu-mount-write').disabled);
 state.motion.pwm_enabled=true;context.updateImuInstallation();assert(nodes.get('imu-mount-write').disabled);
 state.motion.pwm_enabled=false;context.updateImuInstallation();await nodes.get('imu-mount-write').onclick();
 assert.equal(posts.length,1);assert.equal(posts[0].device_id,'fixture');assert.equal(posts[0].boot_id,7);
 assert.deepEqual(Array.from(posts[0].angles_deg),[90,-15,180]);assert(nodes.get('imu-mount-write').disabled);
 state.motion.boot_id=8;context.updateImuInstallation();assert(form.elements.angle0.disabled);assert(nodes.get('imu-mount-write').disabled);
 console.log(JSON.stringify({passed:true,hardware_io:false,range_preserved:true,auto_read:true,identity_binding:true,pwm_write_gate:true}));
})().catch(e=>{console.error(e);process.exitCode=1});
