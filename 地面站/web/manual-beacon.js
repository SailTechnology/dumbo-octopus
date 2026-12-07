/* Ten independent carrier controls; no presets or automatic reassignment. */
let frequencyRegistry,beaconDecoderDraft={window_s:.75,update_interval_ms:100};
function beaconsPage(){
  $('main').innerHTML=heading('信标灯','十路分别设置频率、占空比和启用状态，应用时保持你填写的数值。','','BEACONS / MANUAL CONTROL')+'<div id="optical-content"></div>';
  renderBeacon();
}
async function renderBeacon(){
  $('optical-content').innerHTML='<div class="empty">正在读取十路设置…</div>';
  try{const b=await api('/gcs/api/beacon');if(page!=='beacons')return;beaconData=b;if(!beaconDirty){beaconPlan=structuredClone(b.plan);const d=b.station?.draft?.decoder;if(d)beaconDecoderDraft={window_s:d.window_s,update_interval_ms:d.update_interval_ms};}buildBeacon();}catch(e){$('optical-content').textContent=e.message;}
}
function buildBeacon(){
  const b=beaconData,l=b.status?.limits||{frequency_min_hz:1,frequency_max_hz:100,duty_min:.05,duty_max:.5};
  $('optical-content').innerHTML=`<section class="panel"><div class="panel-header"><div><h2 class="panel-title">十路手动控灯</h2><p class="panel-subtitle">主板和光学眼不在线时也可独立使用。启用、频率和占空比均由你填写。</p></div><span id="beacon-link-tag"></span></div><div class="panel-body"><div class="beacon-main-controls">${button('beacon-run','应用并开灯','play','primary')}${button('beacon-off','全部关灯','stop','danger')}${button('beacon-save','保存草稿')}${button('beacon-configure','应用配置（不开灯）')}<span id="beacon-output-tag"></span></div><p id="beacon-error" class="tiny muted"></p><div class="tiny muted"><span id="beacon-version"></span><span id="beacon-led-state"></span><span id="beacon-lease"></span><span id="beacon-command-id" hidden></span></div><div class="form-actions">${button('beacon-enable-all','全部启用')}${button('beacon-disable-all','全部取消启用')}<span class="tiny muted">只修改下方草稿；点击“应用并开灯”生效。</span></div><div class="table-wrap"><table class="data-table" id="beacon-table"><thead><tr><th>启用</th><th>通道</th><th>名称</th><th>频率 / Hz</th><th>占空比 / %</th><th>单灯</th></tr></thead><tbody>${beaconPlan.map((r,i)=>`<tr data-beacon-row="${i}"><td><input aria-label="H${r.channel} 启用" type="checkbox" data-beacon-field="enabled" ${r.enabled?'checked':''}></td><td>H${r.channel}</td><td><input aria-label="H${r.channel} 名称" data-beacon-field="label" value="${esc(r.label)}"></td><td><input aria-label="H${r.channel} 频率" data-beacon-field="frequency_hz" type="number" min="${l.frequency_min_hz}" max="${l.frequency_max_hz}" step=".001" value="${r.frequency_hz??''}"></td><td><input aria-label="H${r.channel} 占空比" data-beacon-field="duty" type="number" min="${l.duty_min*100}" max="${l.duty_max*100}" step=".1" value="${Number((r.duty*100).toFixed(3))}"></td><td><button type="button" class="button compact beacon-identify" data-channel="${r.channel}">辨认 H${r.channel}</button></td></tr>`).join('')}</tbody></table></div><p class="tiny muted">当前信标接口范围：${l.frequency_min_hz}～${l.frequency_max_hz} Hz，占空比 ${l.duty_min*100}～${l.duty_max*100}%。允许同频或全部关闭；同频灯无法在接收端独立辨认。</p></div></section>
  <section class="panel editor-section"><div class="panel-header"><h2 class="panel-title">接收与运行设置</h2></div><div class="panel-body"><div class="field-grid"><label>解调窗口 / 秒<input id="beacon-window" type="number" min=".1" max="10" step=".01" value="${beaconDecoderDraft.window_s}"></label><label>解调更新间隔 / ms<input id="beacon-update" type="number" min="50" max="2000" step="1" value="${beaconDecoderDraft.update_interval_ms}"></label><label>运行方式<select id="beacon-mode"><option value="continuous">持续运行</option><option value="timed">定时停止</option></select></label><label id="beacon-duration-field" hidden>定时秒数<input id="beacon-duration" type="number" value="10" min="1" max="3600"></label></div><p class="tiny muted">接收端使用启用通道的实际载频，不改写其他通道。串扰和采样率诊断只提示，不阻止控灯。</p></div></section>
  <details class="panel editor-section"><summary class="panel-body">信标连接信息</summary><div class="panel-body"><form id="beacon-connect-form"><div class="field-grid"><label>信标地址<input name="url" value="${esc(b.target.url||'http://172.20.10.13')}" required></label><label>设备 ID（自动识别）<input name="device_id" value="${esc(b.target.device_id)}"></label></div><div class="form-actions"><button class="button" id="beacon-connect" type="submit">连接信标</button></div></form></div></details><div class="quick-grid editor-section"><a class="quick-link" href="#calibrate">双眼标定与采点 ${icon('arrow')}</a><a class="quick-link" href="#layout">信标位置布置 ${icon('arrow')}</a></div>`;
  $('beacon-connect-form').onsubmit=e=>{e.preventDefault();task($('beacon-connect'),async()=>{const f=e.target;await api('/gcs/api/beacon/connect',{url:f.elements.url.value,device_id:f.elements.device_id.value});toast('信标已连接');await renderBeacon();});};
  $('beacon-table').oninput=()=>{readBeaconTable();beaconDirty=true;};
  for(const id of ['beacon-window','beacon-update'])$(id).oninput=()=>{readBeaconTable();beaconDirty=true;};
  for(const [id,enabled] of [['beacon-enable-all',true],['beacon-disable-all',false]])$(id).onclick=()=>{readBeaconTable();beaconPlan.forEach(r=>r.enabled=enabled);beaconDirty=true;document.querySelectorAll('[data-beacon-field="enabled"]').forEach(el=>el.checked=enabled);};
  $('beacon-mode').onchange=e=>$('beacon-duration-field').hidden=e.target.value==='continuous';
  $('beacon-save').onclick=()=>task($('beacon-save'),async()=>{readBeaconTable();await api('/gcs/api/beacon/save',{channels:beaconPlan,decoder:beaconDecoderDraft});beaconDirty=false;toast('十路设置已保存，未点灯');});
  document.querySelectorAll('.beacon-identify').forEach(el=>el.onclick=()=>beaconCommand(el,'identify',{channel:Number(el.dataset.channel)}));
  $('beacon-configure').onclick=()=>beaconCommand($('beacon-configure'),'configure');
  $('beacon-run').onclick=()=>beaconCommand($('beacon-run'),'run',{continuous:$('beacon-mode').value==='continuous',lease_ms:$('beacon-mode').value==='continuous'?3600000:Number($('beacon-duration').value)*1000});
  $('beacon-off').onclick=()=>beaconCommand($('beacon-off'),'off');updatePage();
}
function readBeaconTable(){
  document.querySelectorAll('[data-beacon-row]').forEach(el=>{const row=beaconPlan[Number(el.dataset.beaconRow)];el.querySelectorAll('[data-beacon-field]').forEach(input=>{const key=input.dataset.beaconField;row[key]=key==='enabled'?input.checked:key==='label'?input.value:input.value===''?null:Number(input.value)/(key==='duty'?100:1);});});
  if($('beacon-window'))beaconDecoderDraft={window_s:Number($('beacon-window').value),update_interval_ms:Number($('beacon-update').value)};
}
async function beaconCommand(el,action,extra={}){return task(el,async()=>{
  if(action!=='off')readBeaconTable();const form=$('beacon-connect-form');
  const response=await api('/gcs/api/beacon/command',{action,...extra,...(action!=='off'?{channels:beaconPlan,decoder:beaconDecoderDraft,target:{url:form.elements.url.value,device_id:form.elements.device_id.value}}:{})});
  beaconDirty=false;beaconData={...beaconData,...response};state=await api('/gcs/api/state');updatePage();toast(action==='off'?'信标已关灯':action==='run'?'已应用十路设置并开灯':'操作已完成');
});}
