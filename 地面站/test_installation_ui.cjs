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

{
const source=fs.readFileSync(path.join(__dirname,'web/pages/installation.js'),'utf8').replace(/^\uFEFF?import .*\r?\n/,'').replace('export async function mount','async function mount')+'\nthis.mount=mount;this.validate=validate;';
const calls=[], errors=[]; let response, mismatch=false;
const clone=x=>JSON.parse(JSON.stringify(x));
const base={device_id:'dev',boot_id:'boot',revision:'r1',imu:{angles_deg:[1,2,3]},motion:{channel:[0,1,2,3],direction:[1,1,1,1],pwm_half_span_us:[1,2,3,4],center_us:[10,10,10,10,10],trim_us:[0,0,0,0,0],min_us:[0,0,0,0,0],max_us:[100,100,100,100,100],flap_total_deg:90},eyes:{left_eye:0,rpy_deg:[[null,null,null],[null,null,null]],position_mm:[[null,null,null],[null,null,null]]},eyes_supported:true,saved:{},errors:[]};
class Element{constructor(id,root){this.id=id;this.root=root;this.value='';this.dataset={};this.disabled=false;this.textContent='';this._html='';}set innerHTML(v){this._html=v;this.children=[];for(const tag of v.matchAll(/<input\b[^>]*>/g)){const e=new Element('',this.root);for(const m of tag[0].matchAll(/([\w-]+)="([^"]*)"/g)){if(m[1].startsWith('data-'))e.dataset[m[1].slice(5).replace(/-([a-z])/g,(_,c)=>c.toUpperCase())]=m[2];else e[m[1]]=m[2];}this.children.push(e);}if(this.id==='eyes'){const e=new Element('left',this.root);e.value=v.includes('value="1" selected')?'1':'0';e.dataset={group:'eyes',key:'left_eye',index:'0',baseline:e.value};this.root.items.left=e;this.children.push(e);}}get innerHTML(){return this._html;}checkValidity(){return true;}}
class Root{constructor(){this.items={};}set innerHTML(v){for(const m of v.matchAll(/id="([^"]+)"/g))this.items[m[1]]=new Element(m[1],this);this.items.servo.value='0';}querySelector(s){return this.items[s.slice(1)];}querySelectorAll(s){return Object.values(this.items).flatMap(e=>e.children||[]).filter(e=>s==='[data-group]'?e.dataset.group:s==='[data-param-row]'?false:s==='[data-servo-field]'?e.dataset.servoField:false);}}
const context={console,Number,JSON,Array,Object,Error,Blob,URL,document:{createElement:()=>({click(){}})},confirm:()=>true,esc:x=>String(x??''),notify:()=>{},bind:(r,id,fn)=>{r.items[id].onclick=async()=>{try{await fn()}catch(e){errors.push(e.message)}}},api:async(path,body)=>{calls.push({path,body:clone(body||{})});if(path.endsWith('/workspace'))return {fields:{neutral:['中位','',0,4096]},ptk_limits:{neutral:[0,4096]}};if(path.endsWith('/installation')){if(body?.action?.startsWith('save_')){response={...clone(response),revision:'r2',[body.action.slice(5)]:clone(body.value)};}return clone(response)}if(path.endsWith('/servos/read'))return {valid:true,snapshot_id:'x',parameters:{neutral:mismatch?11:10}};if(path.endsWith('/servos/write'))return {};}};
vm.createContext(context);vm.runInContext(source,context);

(async()=>{response=clone(base);response.baseline={kind:'dumbo_installation_baseline',schema_version:1,device_id:'dev',source:'历史档案',imu:null,motion:{channel:[4,3,1,0],center_us:[1500,1500,1500,1500,1500]},eyes:null,servos:[{servo:0,parameters:{neutral:20},source:'历史',verification:'历史读回'}],provenance:{}};let root=new Root();await context.mount(root);const el=(g,k,i)=>root.querySelectorAll('[data-group]').find(e=>e.dataset.group===g&&e.dataset.key===k&&+e.dataset.index===i);el('motion','trim_us',0).value='55';await root.items['baseline-load'].onclick();assert.equal(el('motion','channel',0).value,'4');assert.equal(el('motion','center_us',4).value,'1500');assert.equal(el('motion','trim_us',0).value,'55');assert.equal(calls.filter(c=>c.body.action?.startsWith('save_')).length,0);await root.items['servo-baseline-load'].onclick();assert.match(errors.at(-1),/读取当前舵机/);await root.items['servo-read'].onclick();await root.items['servo-baseline-load'].onclick();assert.equal(root.querySelectorAll('[data-servo-field]')[0].value,'20');assert.equal(calls.filter(c=>c.path.endsWith('/servos/write')).length,0);response.device_id='';root=new Root();await context.mount(root);assert.equal(root.items['baseline-load'].disabled,true);assert.match(root.items['baseline-preview'].textContent,/1500/);assert.equal(el('motion','center_us',4).value,'1500');assert.equal(el('imu','angles_deg',0).value,'');assert.match(root.items.motion.innerHTML,/未知/);assert.match(root.items['servo-fields'].innerHTML,/SERVO1_EEPROM_NEUTRAL/);assert.match(root.items['servo-fields'].innerHTML,/disabled/);assert.equal(root.items['save-imu'].disabled,true);assert.ok(root.items['group-filter']);assert.match(root.items.motion.innerHTML,/data-row-group="motion"/);await root.items['baseline-load'].onclick();assert.match(errors.at(-1),/匹配设备/);response.device_id='other';root=new Root();await context.mount(root);assert.equal(root.items['baseline-load'].disabled,true);console.log('baseline UI tests passed');})().catch(e=>{console.error(e);process.exitCode=1});

}
