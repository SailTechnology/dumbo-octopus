import {api,bind,esc,notify} from '../api.js';
import {store,subscribe,makeLatestSender} from '../store.js';
const WRIST=2;
const fields=['min_angle','neutral','max_angle'];
const positions={min_angle:'最小位置',neutral:'中位',max_angle:'最大位置'};
const pulses={min_pulse_us:500,max_pulse_us:2500};
const endpointKeys=[...fields,...Object.keys(pulses)];
const positionValid=n=>Number.isInteger(n)&&n>=0&&n<=4096;
const ordered=p=>p.min_angle<p.max_angle&&p.min_angle<=p.neutral&&p.neutral<=p.max_angle;
const validPositions=p=>fields.every(k=>positionValid(p[k]))&&ordered(p);

function wristBoard(){
 const {link,capabilities,motion}=store.state;
 const v1=link?.version?link.version.endsWith('-n8r8'):['r66-wrist-v1','r66-wrist-v2'].includes(motion?.water_wrist_assist);
 if(!link?.connected||!link.device_id||!v1)
  throw Error('请连接 V1 旧板（N8R8）再标定 S2');
 if(capabilities?.ptk_servos&&!capabilities.ptk_servos.includes(WRIST))
  throw Error('主板未提供 S2 参数通道');
 return link.device_id;
}
function checkWrist(snapshot){
 const p=snapshot?.parameters;
 if(snapshot?.valid!==true||!snapshot.snapshot_id||snapshot.servo!==WRIST||snapshot.device_id!==wristBoard()||
    !p||!validPositions(p)||!positionValid(p.min_pulse_us)||!positionValid(p.max_pulse_us)||
    p.min_pulse_us>=p.max_pulse_us||![0,1].includes(p.inversion))
  throw Error('S2 设备、通道或 PTK 参数不符，请重新读取');
}
const counts=p=>fields.map(k=>p[k]).join(' / ');
const range=p=>`${p.min_pulse_us}–${p.max_pulse_us} μs`;

let heldSession=null,stopEpoch=0;
export async function mount(root){
 root.innerHTML=`<h1>舵机与保护</h1><div class="actions" id="channels"></div><div class="grid"><div><section class="card">
  <h2 id="servo-title">行程整定与手动保持</h2>
  <div id="wrist-range" hidden>
    <strong>PTK 位置计数 · 目标输入 500–2500 μs</strong>
    <p class="small">抓取固定、新建腕助默认：全展 500 μs，全收 2500 μs。勾选 S2 反向将颠倒腕助方向。任务不改变舵机 EEPROM 反向位。</p>
    <div id="wrist-error" class="bad" role="alert"></div>
  </div>
  <div class="actions"><button id="read">读取当前舵机参数</button><button id="write">写入舵机 EEPROM</button><select id="backups"><option value="">历史备份</option></select><button id="restore">恢复备份</button></div>
  <p id="read-status" class="notice" role="status" style="overflow-wrap:anywhere">先读取通道参数</p>
  <div id="servo-edit"><div class="actions"><button id="hold" class="primary">▶ 开启保持测试（中位）</button><button id="minus">−20 小幅试动</button><button id="plus">+20 小幅试动</button></div>
  <div id="position"></div><p id="preview-status" class="notice">当前正在编辑草稿；点击【开启保持测试】可驱动舵机实时跟随</p><div class="actions"><label>整体平移<input type="number" id="offset" value="0"></label><button id="shift">平移草稿</button><button id="symmetric">按较短侧对称收拢</button></div>
  <details id="servo-advanced"><summary>其他内部参数</summary><div id="advanced" class="actions"></div></details></div></section>
  <section class="card" id="servo-sweep"><h2>板载往复与五路自检</h2><div class="actions"><label>单程时间 / 秒<input id="seconds" type="number" value="2" min="0.1" step="0.1"></label><button id="sweep">▶ 开始板载往复</button><button id="sweep-speed">调整运行速度</button><button id="group-test">五路空载小幅联动测试</button></div><p id="sweep-status">等待状态</p></section></div><div><section class="card"><h2>电气保护与供电</h2><p id="protect" class="notice">等待保护状态</p><div class="actions"><button id="reset">解除故障锁定</button><label>供电模式<select id="power"><option value="battery">电池供电</option><option value="external_supply">外接稳压电源</option></select></label><button id="power-apply">应用供电模式</button><span id="pwm-frequency">PWM 200 Hz</span></div><div class="actions"><label><input type="checkbox" id="protection" disabled><span id="protection-name">保护开关</span></label><button id="protection-apply">应用开关</button><label id="limits-label">五路限流 A<input id="limits" value="5,5,5,5,5"></label><button id="limits-apply">应用电流阈值</button></div><p class="small">停止 PWM 不等于切断舵机电源。</p></section><section class="card"><h2>IMU 安装方向角</h2><div class="actions"><label>Roll °<input id="imu0" type="number" value="0"></label><label>Pitch °<input id="imu1" type="number" value="0"></label><label>Yaw °<input id="imu2" type="number" value="0"></label><button id="imu-read">读取</button><button id="imu-write">写入并读回</button></div><p id="imu-status">尚未读取</p></section>
  <section class="card" id="servo-identity"><h2>通道名称与角色</h2><div class="actions"><label>名称<input id="label"></label><label>角色<input id="role"></label><button id="identity">保存主板档案</button></div></section></div></div>`;
 let selected=heldSession?.servo??0, snapshots={}, drafts={}, ws={}, imu=null;
 // 腕部入口必须显式整块读取；不套用普通 S2 的缓存、草稿或反向设置。
 let wrist=null,backupList=[];
 const currentDraft=()=>wrist?wrist.draft:drafts[selected];
 const currentSnapshot=()=>wrist?wrist.snapshot:snapshots[selected];
 const $=id=>root.querySelector('#'+id);
let sender=makeLatestSender(async x=>{await api('/gcs/api/servos/live',x);
if(root.isConnected)root.querySelector('#preview-status').textContent='预览请求已完成；尚未写入 EEPROM';
},e=>{if(root.isConnected)root.querySelector('#preview-status').textContent='预览未确认：'+e.message+'；可继续拖动或停止。';
});
 store.cancelPreview=()=>{++stopEpoch;heldSession=null;
void sender.cancelAndDrain();
if(root.isConnected)root.querySelector('#preview-status').textContent='预览已取消，请核实 PWM 状态';
};
 async function stopHeld(){
  if(!heldSession)return;
  await sender.cancelAndDrain();
  if(!heldSession)return;
  await api('/gcs/api/servos/live',{action:'stop',servo:heldSession.servo,id:heldSession.id});
  heldSession=null;
  if(wrist)$('preview-status').textContent='已停止保持测试';
 }
 async function select(servo,endpointMode){
  if((wrist||endpointMode)&&root.querySelector('button[data-busy]'))return;
  if(endpointMode&&wrist)return;
  try{
   if(heldSession&&(heldSession.servo!==servo||wrist||endpointMode))await stopHeld();
   $('wrist-error').textContent='';
   if(wrist||endpointMode)$('preview-status').textContent='草稿未写入，保持测试未开启';
   selected=servo;
   wrist=endpointMode?{}:null;
   draw();
  }catch(e){notify('切换前停止未确认：'+e.message,true);}
 }
 function channels(){
  $('channels').innerHTML=Array.from({length:5},(_,i)=>`<button class="channel ${!wrist&&i===selected?'active':''}" data-channel="${i}">S${i} ${esc(ws.servos?.channels?.[i]?.label||'')}<br><small>GPIO${i+4} · ${esc(store.state.channels?.[i]?.current_a??'—')} A · ${snapshots[i]?'已读回':'未读回'}</small></button>`).join('')+
   `<button class="channel ${wrist?'active':''}" id="wrist-endpoints" aria-pressed="${!!wrist}">V1 · S2 腕部端点<br><small>GPIO6 · 500–2500 μs</small></button>`;
  root.querySelectorAll('[data-channel]').forEach(b=>b.onclick=()=>select(Number(b.dataset.channel),false));
  $('wrist-endpoints').onclick=()=>select(WRIST,true);
 }
 function draw(){
  channels();
  const d=currentDraft()||{},snapshot=currentSnapshot(),p=snapshot?.parameters;
  $('servo-title').textContent=wrist?'V1 · S2 腕部端点标定':'行程整定与手动保持';
  $('wrist-range').hidden=!wrist;
  for(const id of ['servo-advanced','servo-sweep','servo-identity'])$(id).hidden=!!wrist;
  $('read').textContent=wrist?'读取 S2 当前 PTK':'读取当前舵机参数';
  $('write').textContent=wrist?'写入 S2 EEPROM':'写入舵机 EEPROM';
  $('servo-edit').hidden=!!wrist&&!snapshot;
  for(const id of ['write','hold','restore','backups'])
   $(id).disabled=!!wrist&&!snapshot;
  showBackups();
  const us=p?.inversion?[2500,1500,500]:[500,1500,2500];
  $('position').innerHTML=wrist&&!snapshot?'':fields.map((k,i)=>{
   const number=`<label>${positions[k]}${wrist?' · '+us[i]+' μs':''}<input type="number" min="0" max="4096" data-number="${k}" value="${esc(d[k]??'')}"></label>`;
   const slider=`<input type="range" min="0" max="4096" aria-label="${positions[k]}微调" data-slider="${k}" value="${esc(d[k]??2048)}"${wrist?' style="min-width:0;width:100%;height:32px;margin:0"':''}>`;
   const steps=[-10,-1,1,10].map(n=>`<button data-step="${k}" data-delta="${n}"${wrist?' style="padding-inline:7px"':''}>${n<0?'−':'+'}${Math.abs(n)}</button>`).join('');
   if(!wrist)return `<div class="actions">${number}${slider}${steps}<button data-jump="${k}">跳到此位置</button></div>`;
   return `<div class="actions">
    <div style="display:grid;align-items:end;grid-template-columns:132px 1fr;flex:1 1 252px;min-width:0">${number}${slider}</div>
    <div style="display:flex;gap:4px;flex-wrap:wrap">${steps}<button data-jump="${k}">预览</button></div>
   </div>`;
  }).join('');
$('advanced').innerHTML=wrist?'':Object.entries(d).filter(([k])=>!fields.includes(k)).map(([k,v])=>`<label>${esc(ws.fields?.[k]?.[0]||k)}<input type="number" data-other="${esc(k)}" value="${esc(v)}"></label>`).join('');
root.querySelectorAll('[data-other]').forEach(e=>e.oninput=()=>{d[e.dataset.other]=Number(e.value);
});
root.querySelectorAll('[data-slider],[data-number]').forEach(e=>e.oninput=()=>change(e.dataset.slider||e.dataset.number,wrist?e.valueAsNumber:Number(e.value),true));
root.querySelectorAll('[data-step]').forEach(b=>b.onclick=()=>change(b.dataset.step,(d[b.dataset.step]??2048)+Number(b.dataset.delta),true));
root.querySelectorAll('[data-jump]').forEach(b=>b.onclick=()=>preview(b.dataset.jump));
const row=ws.servos?.channels?.[selected]||{};
root.querySelector('#label').value=row.label||'';
root.querySelector('#role').value=row.role||'';
if(wrist)$('read-status').textContent=p?`S2 已读回 · ${counts(p)} · 输入 ${range(p)} · 反向 ${p.inversion}`:'S2 等待读取当前 PTK 参数';
else $('read-status').textContent=snapshot?`S${selected} 已读回 · 快照 ${snapshot.snapshot_id}`:`S${selected} 尚未读回`;
}
 function change(k,v,drive){const d=currentDraft();
if(!d){notify('请先读取当前舵机参数',true);
return;
}
if(wrist)$('wrist-error').textContent='';
d[k]=wrist?v:Math.max(0,Math.min(4096,Math.round(v)));
if(positionValid(d[k]))root.querySelector(`[data-slider="${k}"]`).value=d[k];
root.querySelector(`[data-number="${k}"]`).value=Number.isFinite(d[k])?d[k]:'';
if(drive)preview(k);
}
 function preview(k){const p=currentDraft();
if(!p){notify('请先读取舵机参数',true);
return;
}if(wrist?!validPositions(p):!ordered(p)){
$('preview-status').textContent=wrist?'位置计数须为 0–4096 的整数，中位须在两个不同端点之间':'请满足最小位置 ≤ 中位 ≤ 最大位置';
return;
}if(!heldSession||heldSession.servo!==selected){root.querySelector('#preview-status').textContent='当前正在编辑草稿；点击【开启保持测试】可驱动舵机实时跟随';
return;
}sender({action:'preview',servo:selected,id:heldSession.id,field:k,parameters:{min_angle:p.min_angle,neutral:p.neutral,max_angle:p.max_angle}});
}
 function showBackups(){
  const items=backupList.filter(x=>x.servo===selected&&(!wrist||x.device_id===wrist.snapshot?.device_id));
  const previous=$('backups').value;
  $('backups').innerHTML='<option value="">历史备份</option>'+items.map(x=>`<option value="${esc(x.name)}">${esc(x.name)}</option>`).join('');
  if(items.some(x=>x.name===previous))$('backups').value=previous;
 }
 async function backups(){
  backupList=(await api('/gcs/api/servos/backups')).backups||[];
  showBackups();
 }
 function remember(servo,snapshot,committed=false){
  if(wrist){
   checkWrist(snapshot);
   wrist.snapshot=snapshot;
   wrist.draft={...pulses};
   for(const k of fields)wrist.draft[k]=snapshot.parameters[k];
   $('preview-status').textContent='保持测试未开启。试动使用舵机当前参数。';
  }
  if(!wrist||committed){
   snapshots[servo]=snapshot;
   drafts[servo]=structuredClone(snapshot.parameters);
  }
  draw();
 }
 function bindPtk(id,fn){
  bind(root,id,async()=>{
   if(!wrist)return fn();
   // 只冻结当前页面的编辑，顶栏急停仍可用。
   root.inert=true;
   $('wrist-error').textContent='';
   try{
    if((id==='write'||id==='restore')&&store.state.capabilities?.servo_write===false)
     throw Error('主板未开放 S2 EEPROM 写入，当前仅可读取');
    await fn();
   }
   catch(e){$('wrist-error').textContent=e.message;}
   finally{root.inert=false;}
  });
 }
 const readBlock=servo=>api('/gcs/api/servos/read',{servo,action:'block'});
 async function commitPtk(action,body){
  const reviewed=wrist?.snapshot;
  try{
   const result=await api('/gcs/api/servos/'+action,body);
   const s=result.snapshot;
   if((wrist||action==='write')&&(!result.verified||!s?.valid||s.servo!==body.servo))
    throw Error('写入结果未确认，请读回当前参数');
   if(wrist){
    if(result.verified!==true||s.device_id!==reviewed.device_id)throw Error('S2 写入未确认，请重新读取');
    if(action==='write'&&(endpointKeys.some(k=>s.parameters?.[k]!==wrist.draft[k])||
       s.parameters.inversion!==reviewed.parameters.inversion))
     throw Error('S2 独立读回与目标不符，请重新读取');
   }
   remember(body.servo,s,true);
   return result;
  }catch(e){
   // 已提交但结果不明时，不能继续把旧快照当作当前值。
   if(wrist){wrist={};draw();}
   throw e;
  }
 }
 bindPtk('read',async()=>{
  const servo=selected;
  if(wrist){
   wrist={};
   draw();
   wristBoard();
   await stopHeld();
  }
  const r=await readBlock(servo);
  if(!r.valid)throw Error('读取不完整');
  remember(servo,r);
  await backups();
 });
 bindPtk('write',async()=>{
  const servo=selected,baseline=currentSnapshot(),draft=currentDraft(),epoch=stopEpoch;
  if(!baseline?.valid||!draft)throw Error('请先读取当前舵机');
  const before=baseline.parameters;
  let prompt=`确认写入 S${servo} EEPROM？写入前会备份并校验。`;
  if(wrist){
   checkWrist(baseline);
   if(!validPositions(draft))
    throw Error('请核对位置计数（0–4096）：最小位置 ≤ 中位 ≤ 最大位置，端点不能相同');
   prompt=`确认 V1 腕部接在 S2 / GPIO6，备份后写入 EEPROM 并独立读回？\n`+
    `位置计数（最小 / 中位 / 最大）：${counts(before)} → ${counts(draft)}\n`+
    `输入脉宽：${range(before)} → ${range(draft)}；保留反向位 ${before.inversion}`;
  }
  const edits=Object.entries(draft).filter(([key,value])=>value!==before[key]);
  if(!edits.length)throw Error('没有待写入修改');
  if(!confirm(prompt))return;
  if(heldSession)await stopHeld();
  // 保持测试会更换快照。只核对本次要写的字段；S2 的端点和方向必须成组一致。
  const fresh=await readBlock(servo);
  if(epoch!==stopEpoch||!root.isConnected||selected!==servo)throw Error(`S${servo} 写入已取消`);
  if(!fresh.valid||fresh.servo!==servo||fresh.device_id!==baseline.device_id||!fresh.snapshot_id)
   throw Error('舵机读回不匹配，请重新读取');
  if(wrist){
   checkWrist(fresh);
   if([...endpointKeys,'inversion'].some(k=>fresh.parameters[k]!==before[k]))
    throw Error('S2 端点或方向已变化，未写入，请重新读取');
  }else{
   const changed=edits.find(([k])=>fresh.parameters[k]!==before[k]);
   if(changed)throw Error((ws.fields?.[changed[0]]?.[0]||changed[0])+'已在舵机上更改，未写入，请重新读取');
  }
  const result=await commitPtk('write',{servo,parameters:Object.fromEntries(edits),snapshot_id:fresh.snapshot_id});
  if(wrist)$('preview-status').textContent='S2 端点与输入脉宽已独立读回核对，保持测试未开启';
  await backups();
  notify(result.warning||result.message||'写入与读回完成');
 });
 bindPtk('restore',async()=>{
  const name=$('backups').value,servo=selected,epoch=stopEpoch;
  if(!name)throw Error('请选择备份');
  if(wrist)checkWrist(wrist.snapshot);
  if(!confirm(wrist?'确认恢复 S2 整份 EEPROM 备份（含脉宽、反向位等参数）？':`确认恢复 S${servo} 的备份？`))throw Error('已取消恢复');
  if(wrist){
   await stopHeld();
   checkWrist(wrist.snapshot);
   if(epoch!==stopEpoch||!root.isConnected)throw Error('S2 恢复已取消');
  }
  const r=await commitPtk('restore',{servo,name});
  if(wrist)await backups();
  notify(r.warning||'恢复请求已完成');
 });
 bindPtk('hold',async()=>{if(!currentSnapshot())throw Error('请先读取当前通道');
if(wrist)checkWrist(wrist.snapshot);
const epoch=stopEpoch;
const r=await api('/gcs/api/servos/live',{servo:selected,action:'start',field:'neutral'});
if(epoch!==stopEpoch)return;
heldSession={id:r.id,servo:selected};
root.querySelector('#preview-status').textContent='保持测试已开启；拖动只预览';
});
 for(const [id,n] of [['minus',-20],['plus',20]])bind(root,id,async()=>{if(!heldSession)throw Error('请先开启保持测试');
change('neutral',currentDraft().neutral+n,true);
});
 bind(root,'shift',async()=>{const p=currentDraft(),n=Number(root.querySelector('#offset').value);
if(!p||!Number.isInteger(n)||p.min_angle+n<0||p.max_angle+n>4096)throw Error('平移会超出范围或参数未读取');
fields.forEach(k=>p[k]+=n);
draw();
preview('neutral');
});
bind(root,'symmetric',async()=>{const p=currentDraft();
if(!p)throw Error('请先读取');
const span=Math.min(p.neutral-p.min_angle,p.max_angle-p.neutral);
if(span<1)throw Error('中位必须位于端点之间');
p.min_angle=p.neutral-span;
p.max_angle=p.neutral+span;
draw();
});
 bind(root,'sweep',async()=>{
const epoch=stopEpoch;
const r=await api('/gcs/api/servos/live',{action:'oscillate',servo:selected,half_period_s:Number(root.querySelector('#seconds').value)});
if(epoch!==stopEpoch)return;
heldSession={id:r.id,servo:selected};
notify('往复请求已完成');
});
bind(root,'sweep-speed',async()=>{if(!heldSession)throw Error('请先启动往复');
await api('/gcs/api/servos/live',{action:'sweep_speed',servo:selected,id:heldSession.id,half_period_s:Number(root.querySelector('#seconds').value)});
});
 const group=(action,extra={})=>api('/gcs/api/servos/group',{action,...extra});
bind(root,'group-test',async()=>{await group('test');
notify('五路自检请求已完成');
});
bind(root,'reset',async()=>{await group('reset_fault');
notify('解除请求已完成');
});
bind(root,'power-apply',()=>group('power_mode',{mode:root.querySelector('#power').value}));
const protection=root.querySelector('#protection');
let protectionDirty=false;
protection.onchange=()=>{protectionDirty=true;};
bind(root,'protection-apply',async()=>{
 if(protection.disabled)throw Error('请等待主板回读');
 const enabled=protection.checked;
 const result=await group('current_protection',{enabled});
 let actual=result.protection;
 if(!actual){
   // The fast command receipt carries no servo group. Read the board once, without resending.
   const board=await api('/gcs/api/trial');
   if(board.device_id!==result.device_id||board.boot_id!==result.boot_id)throw Error('保护开关回读会话已变化');
   actual={enabled:board.protection_enabled,latched:board.protection_latched,
     reason:board.servo_reason,overcurrent_stop_supported:board.overcurrent_stop_supported};
 }
 protectionDirty=false;
 showProtection(actual);
 if(actual.enabled!==enabled)throw Error('保护开关读回不一致');
 notify(enabled?'已读回保护开启':'已读回保护关闭');
});
function showProtection(p){
 const modern=p?.overcurrent_stop_supported===false;
 const known=typeof p?.enabled==='boolean';
 if(!known)protectionDirty=false;
 if(!protectionDirty)protection.checked=p?.enabled===true;
 protection.disabled=!known;
 root.querySelector('#protection-name').textContent=modern?'电源保护':known?'软件过流保护':'保护开关';
 root.querySelector('#limits-label').hidden=root.querySelector('#limits-apply').hidden=modern||!known;
 const mode=modern?(p.enabled?'电源保护已开启，过流仅记录':'电源保护已关闭，电流、低压和供电采样异常仅记录，不拦启动也不停机'):
   known?'软件过流保护'+(p.enabled?'已开启':'已关闭'):'等待主板回读';
 root.querySelector('#protect').textContent=(p?.latched?'保护已锁定 · '+p.reason+' · ':'')+mode;
}
bind(root,'limits-apply',async()=>{const current_limit_a=root.querySelector('#limits').value.split(',').map(Number);
if(current_limit_a.length!==5||current_limit_a.some(v=>!Number.isFinite(v)||v<=0))throw Error('请输入五个正数阈值');
await group('configure',{current_limit_a,hold_ms:100});
});
 bind(root,'imu-read',async()=>{imu=await api('/gcs/api/imu/mount');
imu.angles_deg.forEach((v,i)=>root.querySelector('#imu'+i).value=v);
root.querySelector('#imu-status').textContent='已读取安装角';
});
bind(root,'imu-write',async()=>{if(!imu)throw Error('请先读取安装角');
imu=await api('/gcs/api/imu/mount',{device_id:imu.device_id,boot_id:imu.boot_id,angles_deg:[0,1,2].map(i=>Number(root.querySelector('#imu'+i).value))});
root.querySelector('#imu-status').textContent='写入并读回完成';
});
bind(root,'identity',async()=>{await api('/gcs/api/servos/identity',{servo:selected,label:root.querySelector('#label').value,role:root.querySelector('#role').value});
notify('通道档案已保存');
});
 const update=s=>{if(!root.isConnected)return;
showProtection(s.servo_group?.protection??s.protection);
root.querySelector('#sweep-status').textContent=`往复：${s.servo_live?.oscillating?'运行中':'未确认运行'} · 位置 ${s.servo_live?.position??'—'}`;
};
const unsub=subscribe(update);
root._dispose=()=>{void sender.cancelAndDrain();
unsub();
};
try{ws=await api('/gcs/api/workspace');
snapshots={...(ws.readbacks||{})};
for(const [k,v] of Object.entries(snapshots))if(v?.valid)drafts[k]=structuredClone(v.parameters);
draw();
await backups();
}catch(e){draw();
notify(e.message,true);
}
}

