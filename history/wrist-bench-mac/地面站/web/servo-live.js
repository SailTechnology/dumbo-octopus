'use strict';
let ownedLiveId=null,livePending=null,livePreviewPending=null,liveSending=false,livePreviewSending=false,liveTimer=null,liveGeneration=0,liveHeartbeat=false,liveMessage='';
let liveRangeBase=null;
const liveNames={min_angle:'最小位置',neutral:'中位',max_angle:'最大位置'};
function mountServoLive(){
  const baseline=workspace.readbacks?.[String(selectedServo)]?.parameters||{},values=servoDraft.channels[selectedServo].parameters;
  const section=document.createElement('section');section.className='panel servo-live-panel';
  section.innerHTML=`<div class="panel-header"><div><h2 class="panel-title">位置调整</h2><div class="panel-subtitle">拖动看位置，松开自动保存</div></div><div class="page-actions">${button('servo-live-start','开启位置测试','play','primary')}${button('servo-live-stop','停止','stop','danger')}</div></div><div class="panel-body"><div class="live-position-grid">${Object.entries(liveNames).map(([key,name])=>`<div class="live-position"><div class="live-position-title"><div><b>${name}</b>${servoParameterHint(key)}</div><input id="live-number-${key}" type="number" min="0" max="4096" step="1" aria-label="${name}数值" placeholder="未读取" value="${values[key]??baseline[key]??''}"><button class="button compact live-view" data-field="${key}" type="button">到这里</button></div><div class="live-slider-row"><button type="button" class="button compact live-step" data-field="${key}" data-step="-1" aria-label="${name}减一">−</button><input type="range" id="live-slider-${key}" aria-label="${name}实时滑块" data-live-field="${key}" min="0" max="4096" step="1" value="${values[key]??baseline[key]??2048}"><button type="button" class="button compact live-step" data-field="${key}" data-step="1" aria-label="${name}加一">+</button></div></div>`).join('')}</div><section class="live-range-offset"><div><h3>对称标定与整体偏移</h3><button id="live-symmetric" class="button" type="button">以当前中位收拢为正负对称</button><p>最小位置、中位、最大位置同步加上相同偏移，保留行程宽度和中位比例。</p></div><div class="live-offset-controls"><label for="live-offset-number">相对本次基准 / 参数单位<input id="live-offset-number" type="number" step="1" value="0" aria-label="整体行程偏移"></label><input id="live-offset-slider" type="range" step="1" value="0" aria-label="整体行程偏移滑块"><button id="live-offset-reset" class="button" type="button">回到本次基准</button></div><p id="live-offset-summary" role="status"></p><p class="tiny muted">开启位置测试后，拖动预览中位，松开保存三项；未开始时只修改本机草稿。这里平移的是舵机内部位置行程。</p></section><div class="page-actions"><button type="button" class="button direction-test" data-sign="-1">负向小幅试动</button><button type="button" class="button direction-test" data-sign="1">正向小幅试动</button></div><div class="live-feedback" id="servo-live-feedback">停机时可直接读写参数。开启位置测试后，舵机会移动到中位。</div><p class="tiny muted">停止后保留最后保存值。要回退，可在下方恢复历史参数。</p></div>`;
  section.querySelector('.panel-subtitle').textContent='拖动只预览，写入舵机需单独确认';
  for(const p of section.querySelectorAll('p')) if(p.textContent.includes('松开保存三项')) p.textContent='开启位置测试后拖动只预览；未开启测试时只修改本机草稿。写入舵机须单独确认。';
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
  for(const el of section.querySelectorAll('.direction-test'))el.onclick=()=>task(el,async()=>{
    const session=state?.servo_live;if(!session?.active||session.id!==ownedLiveId)throw Error('请先开始当前通道调参');
    if(liveSending||livePreviewSending||livePending||livePreviewPending)throw Error('请等待当前操作完成');
    const p=session.parameters,target=Math.max(p.min_angle,Math.min(p.max_angle,p.neutral+Number(el.dataset.sign)*20));
    livePreviewSending=true;updateServoLive();
    try{state.servo_live=await api('/gcs/api/servos/live',{servo:session.servo,action:'preview',id:session.id,field:'neutral',parameters:{neutral:target}});liveMessage='已发送小幅位置预览，未修改舵机参数';}
    finally{livePreviewSending=false;updateServoLive();}
  });
  $('servo-live-start').onclick=()=>task($('servo-live-start'),async()=>{
    if(state?.source!=='live'||!state?.link.connected){$('source-button').click();return;}
    liveMessage='正在读取当前参数…';updateServoLive();
    const result=await api('/gcs/api/servos/live',{servo:selectedServo,action:'start',field:'neutral'});
    ownedLiveId=result.id;liveGeneration++;state=await api('/gcs/api/state');
    const w=await api('/gcs/api/workspace');workspace.readbacks=w.readbacks;
    servoDraft.channels[selectedServo].parameters={...result.parameters};
    for(const [k,v] of Object.entries(result.parameters))$('servo-form').elements[k].value=v;
    liveMessage='';syncLiveSliders();resetLiveRange();updateServoLive();drawReadback();
  });
  $('servo-live-stop').onclick=()=>task($('servo-live-stop'),async()=>{await stopServoLive();state=await api('/gcs/api/state');liveMessage='已停止，参数已保留';await loadPtkBackups();updateServoLive();});
  for(const id of ['live-offset-number','live-offset-slider']){
    $(id).oninput=e=>{if(e.target.value!=='')shiftLiveRange(Number(e.target.value),false);};
    $(id).onchange=e=>{if(e.target.value!=='')shiftLiveRange(Number(e.target.value),true);};
  }
  $('live-offset-reset').onclick=()=>shiftLiveRange(0,true);
  $('live-symmetric').onclick=()=>{
    try{const p=servoDraft.channels[selectedServo].parameters;
      Object.assign(p,ServoRange.symmetric(p));
      for(const k of Object.keys(liveNames))$('servo-form').elements[k].value=p[k];
      servoDirty=true;syncLiveSliders();drawReadback();queueLive('neutral',true);
      liveMessage='已保留中位，以较短一侧设置对称端点。未开启测试时仅更新草稿，需写入舵机。';updateServoLive();
    }catch(e){liveMessage=e.message;updateServoLive();}
  };
  mountFlapCenter(section);
  window.mountServoSweep?.(section);
  syncLiveSliders();resetLiveRange();updateServoLive();
}
function syncLiveSliders(rebase=true){
  for(const key of Object.keys(liveNames)){
    const v=servoDraft.channels[selectedServo].parameters[key];
    if($('live-slider-'+key)&&v!==null){$('live-slider-'+key).value=v;$('live-number-'+key).value=v;}
  }
  if(rebase)resetLiveRange();
}
function setLiveValue(key,value){
  if(!Number.isFinite(value))return;value=Math.max(0,Math.min(4096,Math.round(value)));
  servoDraft.channels[selectedServo].parameters[key]=value;$('servo-form').elements[key].value=value;
  servoDirty=true;syncLiveSliders();resetLiveRange();drawReadback();queueLive(key,false);
}
function resetLiveRange(){
  const p=servoDraft.channels[selectedServo].parameters;
  try{const b=ServoRange.bounds(p);liveRangeBase=structuredClone(p);for(const id of ['live-offset-number','live-offset-slider']){if($(id)){$(id).min=b.min;$(id).max=b.max;$(id).value=0;$(id).disabled=false;}}showLiveRange(0);}
  catch(e){liveRangeBase=null;for(const id of ['live-offset-number','live-offset-slider','live-offset-reset','live-symmetric'])if($(id))$(id).disabled=true;setText('live-offset-summary','开启位置测试或读取有效参数后可整体平移。');}
}
function showLiveRange(delta){
  const p=servoDraft.channels[selectedServo].parameters;
  setText('live-offset-summary',`偏移 ${delta>=0?'+':''}${delta} · 最小 ${p.min_angle} / 中位 ${p.neutral} / 最大 ${p.max_angle} · 行程宽度 ${p.max_angle-p.min_angle}`);
}
function shiftLiveRange(delta,commit){
  try{
    const shifted=ServoRange.shift(liveRangeBase,delta),p=servoDraft.channels[selectedServo].parameters;
    Object.assign(p,shifted);for(const [k,v] of Object.entries(shifted))$('servo-form').elements[k].value=v;
    for(const id of ['live-offset-number','live-offset-slider'])$(id).value=delta;
    servoDirty=true;syncLiveSliders(false);showLiveRange(delta);drawReadback();queueLive('neutral',commit);
  }catch(e){liveMessage=e.message;updateServoLive();}
}
function queueLive(field,commit=false){
  if(!ownedLiveId||!state?.servo_live?.active)return;
  const parameters=Object.fromEntries(Object.keys(liveNames).map(k=>[k,servoDraft.channels[selectedServo].parameters[k]]));
  if(parameters.min_angle>=parameters.max_angle||parameters.neutral<parameters.min_angle||parameters.neutral>parameters.max_angle){liveMessage='最小位置 ≤ 中位 ≤ 最大位置';updateServoLive();return;}
  liveMessage='';livePreviewPending={field,parameters};flushLivePreview();
  // 拖动及松手只预览；EEPROM 写入必须通过单独的写入按钮确认。
}
async function flushLivePreview(){
  if(livePreviewSending||liveSending||!livePreviewPending||!ownedLiveId)return;
  const update=livePreviewPending,id=ownedLiveId,generation=liveGeneration;livePreviewPending=null;livePreviewSending=true;updateServoLive();
  try{const r=await api('/gcs/api/servos/live',{servo:selectedServo,action:'preview',id,...update});if(generation===liveGeneration){state.servo_live=r;liveMessage='';}}
  catch(error){if(generation===liveGeneration){liveMessage='预览未确认：'+error.message+'；可继续调整或停止输出。';}}
  finally{livePreviewSending=false;if(livePreviewPending)flushLivePreview();else if(livePending)flushLive();updateServoLive();}
}
async function flushLive(){
  if(liveSending||livePreviewSending||!livePending||!ownedLiveId)return;
  const update=livePending,id=ownedLiveId,generation=liveGeneration;livePending=null;liveSending=true;updateServoLive();
  try{
    const r=await api('/gcs/api/servos/live',{servo:selectedServo,action:'update',id,...update});
    if(generation!==liveGeneration)return;
    workspace.readbacks[String(r.snapshot.servo)]=r.snapshot;state.servo_live=r.session;state.ptk_snapshot_id=r.snapshot.snapshot_id;
    if(r.output_error){ownedLiveId=null;livePending=null;livePreviewPending=null;liveMessage='参数已保存并通过读回，但输出已停止：'+r.output_error;}
    else liveMessage='';drawReadback();
  }catch(error){if(generation===liveGeneration){liveMessage='保存未完成：'+error.message;ownedLiveId=null;livePending=null;livePreviewPending=null;}}
  finally{liveSending=false;if(livePreviewPending)flushLivePreview();else if(livePending)flushLive();updateServoLive();}
}
async function stopServoLive(){
  const id=ownedLiveId;ownedLiveId=null;livePending=null;livePreviewPending=null;liveGeneration++;clearTimeout(liveTimer);
  return api('/gcs/api/servos/live',{servo:state?.servo_live?.servo??selectedServo,action:'stop',id});
}
function updateServoLive(){
  if(!$('servo-live-start'))return;
  const centering=!!state?.flap_center?.active;
  updateFlapCenter();
  const active=Boolean(state?.servo_live?.active)||centering,owned=active&&!centering&&state.servo_live.id===ownedLiveId;
  const oscillating=active&&!!state?.servo_live?.oscillating;
  if($('servo-select'))$('servo-select').disabled=active||Boolean($('servo-live-start').dataset.pending)||Boolean($('servo-identity-save')?.dataset.pending)||Boolean(window.isPtkBusy?.())||liveSending||livePreviewSending;
  if(!$('servo-live-start').dataset.pending){$('servo-live-start').disabled=active||Boolean(window.isPtkBusy?.());$('servo-live-start').innerHTML=icon('play')+(state?.source==='live'&&state?.link.connected?'保持中位':'连接设备');}
  if(!$('servo-live-stop').dataset.pending)$('servo-live-stop').disabled=centering;
  for(const el of document.querySelectorAll('.live-view'))el.disabled=!owned||oscillating;
  for(const el of document.querySelectorAll('[data-live-field],.live-step,[id^=live-number-]'))el.disabled=centering||oscillating;
  for(const el of document.querySelectorAll('.direction-test'))el.disabled=!owned||oscillating||liveSending||livePreviewSending||!!livePending||!!livePreviewPending;
  for(const id of ['live-offset-number','live-offset-slider','live-offset-reset','live-symmetric'])if($(id))$(id).disabled=oscillating||!liveRangeBase||(active&&!owned)||liveSending||!!$('servo-live-start').dataset.pending;
  window.updateServoSweep?.();
  window.updateServoWorkbench?.();
  if(oscillating){setText('servo-live-feedback','往复摆动期间限位保持不变；停止后可继续调整。');return;}
  if(liveMessage){setText('servo-live-feedback',liveMessage);return;}
  const session=state?.servo_live;
  if(owned){const value=(livePreviewSending||livePreviewPending?servoDraft.channels[session.servo].parameters:session.requested_parameters||session.parameters)?.[session.field];setText('servo-live-feedback',`${liveSending?'正在保存':livePreviewSending||livePreviewPending?'正在预览':'已响应'} · S${session.servo} ${liveNames[session.field]} ${value??'—'} · 电流 ${fmt(state.channels?.[session.servo]?.current_a,3)} A`);}
  else if(centering)setText('servo-live-feedback',state.flap_center.message);
  else if(active)setText('servo-live-feedback',`S${session.servo} 正在另一页面调参，点击停止即可结束。`);
}
/* Manual PWM hold requires no browser heartbeat or page-close stop. */

window.mountServoLive=mountServoLive;window.updateServoLive=updateServoLive;window.stopServoLive=stopServoLive;
