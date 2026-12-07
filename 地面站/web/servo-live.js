'use strict';
let ownedLiveId=null,livePending=null,livePreviewPending=null,liveSending=false,livePreviewSending=false,liveTimer=null,liveGeneration=0,liveHeartbeat=false,liveMessage='';
const liveNames={min_angle:'最小位置',neutral:'中位',max_angle:'最大位置'};
function mountServoLive(){
  if(selectedServo!==4)return;
  const baseline=workspace.readbacks?.['4']?.parameters||{},values=servoDraft.channels[4].parameters;
  const section=document.createElement('section');section.className='panel servo-live-panel';
  section.innerHTML=`<div class="panel-header"><div><h2 class="panel-title">位置调整</h2><div class="panel-subtitle">拖动看位置，松开自动保存</div></div><div class="page-actions">${button('servo-live-start','开始调参','play','primary')}${button('servo-live-stop','停止','stop','danger')}</div></div><div class="panel-body"><div class="live-position-grid">${Object.entries(liveNames).map(([key,name])=>`<div class="live-position"><div class="live-position-title"><b>${name}</b><input id="live-number-${key}" type="number" min="0" max="4096" step="1" aria-label="${name}数值" placeholder="未读取" value="${values[key]??baseline[key]??''}"><button class="button compact live-view" data-field="${key}" type="button">到这里</button></div><div class="live-slider-row"><button type="button" class="button compact live-step" data-field="${key}" data-step="-1" aria-label="${name}减一">−</button><input type="range" id="live-slider-${key}" aria-label="${name}实时滑块" data-live-field="${key}" min="0" max="4096" step="1" value="${values[key]??baseline[key]??2048}"><button type="button" class="button compact live-step" data-field="${key}" data-step="1" aria-label="${name}加一">+</button></div></div>`).join('')}</div><div class="live-feedback" id="servo-live-feedback">点击开始调参，会自动读取当前参数。</div><p class="tiny muted">停止后保留最后保存值。要回退，可在下方恢复历史参数。</p></div>`;
  document.querySelector('#main .split').before(section);
  for(const el of section.querySelectorAll('[data-live-field]')){
    el.oninput=()=>setLiveValue(el.dataset.liveField,Number(el.value));
    el.onchange=()=>queueLive(el.dataset.liveField,true);
  }
  for(const key of Object.keys(liveNames)){
    $('live-number-'+key).oninput=e=>{if(e.target.value!=='')setLiveValue(key,Number(e.target.value));};
    $('live-number-'+key).onchange=()=>queueLive(key,true);
  }
  for(const el of section.querySelectorAll('.live-step'))el.onclick=()=>{const k=el.dataset.field;setLiveValue(k,Number($('live-slider-'+k).value)+Number(el.dataset.step));queueLive(k,true);};
  for(const el of section.querySelectorAll('.live-view'))el.onclick=()=>queueLive(el.dataset.field,true);
  $('servo-live-start').onclick=()=>task($('servo-live-start'),async()=>{
    if(state?.source!=='live'||!state?.link.connected){$('source-button').click();return;}
    liveMessage='正在读取当前参数…';updateServoLive();
    const result=await api('/gcs/api/servos/live',{servo:4,action:'start',field:'neutral'});
    ownedLiveId=result.id;liveGeneration++;state=await api('/gcs/api/state');
    const w=await api('/gcs/api/workspace');workspace.readbacks=w.readbacks;
    servoDraft.channels[4].parameters={...result.parameters};
    for(const [k,v] of Object.entries(result.parameters))$('servo-form').elements[k].value=v;
    liveMessage='';syncLiveSliders();updateServoLive();drawReadback();
  });
  $('servo-live-stop').onclick=()=>task($('servo-live-stop'),async()=>{await stopServoLive();state=await api('/gcs/api/state');liveMessage='已停止，参数已保留';await loadPtkBackups();updateServoLive();});
  syncLiveSliders();updateServoLive();
}
function syncLiveSliders(){
  for(const key of Object.keys(liveNames)){
    const v=servoDraft.channels[4].parameters[key];
    if($('live-slider-'+key)&&v!==null){$('live-slider-'+key).value=v;$('live-number-'+key).value=v;}
  }
}
function setLiveValue(key,value){
  if(!Number.isFinite(value))return;value=Math.max(0,Math.min(4096,Math.round(value)));
  servoDraft.channels[4].parameters[key]=value;$('servo-form').elements[key].value=value;
  servoDirty=true;syncLiveSliders();drawReadback();queueLive(key,false);
}
function queueLive(field,commit=false){
  if(!ownedLiveId||!state?.servo_live?.active)return;
  const parameters=Object.fromEntries(Object.keys(liveNames).map(k=>[k,servoDraft.channels[4].parameters[k]]));
  if(parameters.min_angle>=parameters.max_angle||parameters.neutral<parameters.min_angle||parameters.neutral>parameters.max_angle){liveMessage='最小位置 ≤ 中位 ≤ 最大位置';updateServoLive();return;}
  liveMessage='';livePreviewPending={field,parameters};flushLivePreview();
  if(commit){livePending={field,parameters};clearTimeout(liveTimer);liveTimer=setTimeout(flushLive,120);}
}
async function flushLivePreview(){
  if(livePreviewSending||liveSending||!livePreviewPending||!ownedLiveId)return;
  const update=livePreviewPending,id=ownedLiveId,generation=liveGeneration;livePreviewPending=null;livePreviewSending=true;updateServoLive();
  try{const r=await api('/gcs/api/servos/live',{servo:4,action:'preview',id,...update});if(generation===liveGeneration){state.servo_live=r;liveMessage='';}}
  catch(error){if(generation===liveGeneration){liveMessage=error.message;if(error.status!==400){ownedLiveId=null;livePending=null;livePreviewPending=null;}}}
  finally{livePreviewSending=false;if(livePreviewPending)flushLivePreview();else if(livePending)flushLive();updateServoLive();}
}
async function flushLive(){
  if(liveSending||livePreviewSending||!livePending||!ownedLiveId)return;
  const update=livePending,id=ownedLiveId,generation=liveGeneration;livePending=null;liveSending=true;updateServoLive();
  try{
    const r=await api('/gcs/api/servos/live',{servo:4,action:'update',id,...update});
    if(generation!==liveGeneration)return;
    workspace.readbacks['4']=r.snapshot;state.servo_live=r.session;state.ptk_snapshot_id=r.snapshot.snapshot_id;liveMessage='';drawReadback();
  }catch(error){if(generation===liveGeneration){liveMessage='保存未完成：'+error.message;ownedLiveId=null;livePending=null;livePreviewPending=null;}}
  finally{liveSending=false;if(livePreviewPending)flushLivePreview();else if(livePending)flushLive();updateServoLive();}
}
async function stopServoLive(){
  const id=ownedLiveId;ownedLiveId=null;livePending=null;livePreviewPending=null;liveGeneration++;clearTimeout(liveTimer);
  return api('/gcs/api/servos/live',{servo:4,action:'stop',id});
}
function updateServoLive(){
  if(!$('servo-live-start'))return;
  const active=Boolean(state?.servo_live?.active),owned=active&&state.servo_live.id===ownedLiveId;
  if(!$('servo-live-start').dataset.pending){$('servo-live-start').disabled=active;$('servo-live-start').innerHTML=icon('play')+(state?.source==='live'&&state?.link.connected?'开始调参':'连接设备');}
  if(!$('servo-live-stop').dataset.pending)$('servo-live-stop').disabled=!active;
  for(const el of document.querySelectorAll('.live-view'))el.disabled=!owned;
  if(liveMessage){setText('servo-live-feedback',liveMessage);return;}
  const session=state?.servo_live;
  if(owned){const value=(livePreviewSending||livePreviewPending?servoDraft.channels[4].parameters:session.requested_parameters||session.parameters)?.[session.field];setText('servo-live-feedback',`${liveSending?'正在保存':livePreviewSending||livePreviewPending?'正在预览':'已响应'} · ${liveNames[session.field]} ${value??'—'} · 电流 ${fmt(state.channels?.[4]?.current_a,3)} A`);}
  else if(active)setText('servo-live-feedback','S4 正在另一页面调参，点击停止即可结束。');
}
setInterval(async()=>{
  if(!ownedLiveId||liveSending||livePreviewSending||livePending||livePreviewPending||liveHeartbeat)return;
  liveHeartbeat=true;
  try{await api('/gcs/api/servos/live',{servo:4,action:'heartbeat',id:ownedLiveId});}
  catch(error){ownedLiveId=null;livePending=null;livePreviewPending=null;liveMessage=error.message;updateServoLive();}
  finally{liveHeartbeat=false;}
},450);
window.addEventListener('pagehide',()=>{if(ownedLiveId)navigator.sendBeacon('/gcs/api/servos/live',new Blob([JSON.stringify({servo:4,action:'stop'})],{type:'application/json'}));});
window.mountServoLive=mountServoLive;window.updateServoLive=updateServoLive;window.stopServoLive=stopServoLive;
