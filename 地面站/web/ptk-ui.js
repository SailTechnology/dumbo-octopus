'use strict';
let ptkPending=null,ptkBusy=false;
function runPtkTask(el,action){if(ptkBusy)return;return task(el,async()=>{ptkBusy=true;refreshControls();try{return await action();}finally{ptkBusy=false;refreshControls();}});}
window.runPtkTask=runPtkTask;window.isPtkBusy=()=>ptkBusy;

function ptkValidRecord(){
  const r=workspace?.readbacks?.[String(selectedServo)];
  return state?.source==='live'&&state.link.connected&&r?.valid&&r.device_id===state.link.device_id&&r.snapshot_id===state.ptk_snapshot_id?r:null;
}
function mountPtkTools(){
  if(!$('servo-preview'))return;
  ptkPending=null;
  $('servo-preview').onclick=e=>{e.preventDefault();runPtkTask($('servo-preview'),async()=>{
    captureServoForm();if(!$('servo-form').reportValidity())return;
    const r=ptkValidRecord();if(!r)throw Error('请先整块读取当前舵机参数');
    const changes=Object.fromEntries(Object.entries(servoDraft.channels[selectedServo].parameters).filter(([k,v])=>v!==null&&v!==r.parameters[k]));
    if(!Object.keys(changes).length)throw Error('参数没有变化，无需写入');
    const p=await api('/gcs/api/servos/preview',{servo:selectedServo,parameters:changes,snapshot_id:r.snapshot_id});
    ptkPending={servo:selectedServo,parameters:changes,snapshot_id:r.snapshot_id};
    showPtkReview('核对 S'+selectedServo+' 参数修改',p.changes,p.formal_write_available);
  });};
  const section=document.createElement('details');section.className='panel ptk-backups';
  section.innerHTML=`<summary class="panel-body">恢复历史参数 / 导入导出</summary><div class="panel-header"><div><h2 class="panel-title">参数备份与恢复</h2><div class="panel-subtitle">每次写入前自动保存原始 38 字节参数块</div></div>${button('ptk-backup-refresh','刷新备份','folder')}</div><div class="panel-body"><div class="page-actions"><select id="ptk-backup-list" aria-label="S${selectedServo} 参数备份"><option value="">正在读取…</option></select>${button('ptk-download','导出备份','download')}${button('ptk-restore','恢复所选参数','sliders')}</div><p id="ptk-status" class="tiny muted">整块读取 → 复制到草稿并修改 → 预览差异 → 写入 → 独立读回。未知字段保留原值。</p></div>`;
  $('main').append(section);
  $('ptk-backup-refresh').onclick=()=>task($('ptk-backup-refresh'),loadPtkBackups);
  $('ptk-download').onclick=()=>{const name=$('ptk-backup-list').value;if(name)download('/gcs/api/servos/backup?name='+encodeURIComponent(name));};
  $('ptk-restore').onclick=()=>runPtkTask($('ptk-restore'),async()=>{
    const name=$('ptk-backup-list').value;if(!name)return;
    const result=await api('/gcs/api/servos/restore',{servo:selectedServo,name});
    workspace.readbacks[String(result.snapshot.servo)]=result.snapshot;state=await api('/gcs/api/state');
    servoDraft.channels[selectedServo].parameters={...result.snapshot.parameters};
    for(const [k,v] of Object.entries(result.snapshot.parameters))$('servo-form').elements[k].value=v;
    syncLiveSliders();drawReadback();toast('已恢复所选参数');
  });
  section.addEventListener('toggle',()=>{if(section.open)loadPtkBackups().catch(e=>toast(e.message,true));});
  window.mountServoLive?.();
  loadPtkBackups().catch(e=>setText('ptk-status',e.message));
}
async function loadPtkBackups(){
  const {backups}=await api('/gcs/api/servos/backups');if(!$('ptk-backup-list'))return;
  const rows=backups.filter(r=>r.servo===selectedServo&&(!state?.link.device_id||r.device_id===state.link.device_id));
  $('ptk-backup-list').innerHTML=rows.length?rows.map(r=>`<option value="${esc(r.name)}">${esc(new Date(r.time).toLocaleString('zh-CN'))} · ${r.verified?'写入已核对':'待核对'} · ${r.session_baseline?'开始调参前':esc(Object.keys(r.changes||{}).map(k=>workspace.fields[k]?.[0]||k).join(' / '))}</option>`).join(''):'<option value="">尚无当前设备的写前备份</option>';
  refreshPtkControls();
}
function showPtkReview(title,changes,available){
  let dialog=$('ptk-review');if(!dialog){dialog=document.createElement('dialog');dialog.id='ptk-review';document.body.append(dialog);}
  dialog.innerHTML=`<div class="dialog-title"><div><span class="eyebrow">S${selectedServo} / GPIO${selectedServo+4}</span><h2>${esc(title)}</h2></div><button type="button" class="icon-button" id="ptk-review-close" aria-label="关闭">×</button></div><div class="table-wrap"><table class="data-table"><thead><tr><th>参数</th><th>当前读回</th><th>目标值</th></tr></thead><tbody>${changes.map(c=>`<tr><td>${esc(workspace.fields[c.field]?.[0]||c.field)}</td><td>${esc(c.before)}</td><td class="different">${esc(c.after)}</td></tr>`).join('')}</tbody></table></div><p class="tiny muted">写入前再次读取并核对当前参数；自动备份，写后独立读回。调中点可能改变舵机保持位置，请保持空载。</p><p class="form-error" id="ptk-review-result">${available?'':'当前主控固件未开放正式保存，请先升级。'}</p><div class="dialog-actions">${button('ptk-review-cancel','取消')}${button('ptk-apply',ptkPending.restore?'确认恢复备份':'确认写入舵机','check','primary')}</div>`;
  $('ptk-review-close').onclick=$('ptk-review-cancel').onclick=()=>dialog.close();
  $('ptk-apply').disabled=!available;
  $('ptk-apply').onclick=()=>runPtkTask($('ptk-apply'),async()=>{
    setText('ptk-review-result','正在核对、备份和写入，请等待结果…');
    try{
      const data=ptkPending.restore?{servo:ptkPending.servo,name:ptkPending.name}:{servo:ptkPending.servo??selectedServo,parameters:ptkPending.parameters,snapshot_id:ptkPending.snapshot_id};
      const result=await api('/gcs/api/servos/'+(ptkPending.restore?'restore':'write'),data);
      workspace.readbacks[String(result.snapshot.servo)]=result.snapshot;state=await api('/gcs/api/state');drawReadback();dialog.close();
      setText('ptk-status',result.message);toast(result.message);await loadPtkBackups();
    }catch(error){ptkPending=null;setText('ptk-review-result',error.message+'。请重新读取当前参数后核对；不会自动重发写入。');throw error;}
  });
  dialog.showModal();
}
function refreshPtkControls(){
  if(!$('servo-preview'))return;
  const valid=Boolean(ptkValidRecord())&&!ptkBusy&&!state?.servo_live?.active,write=valid&&state.capabilities.servo_write,backup=Boolean($('ptk-backup-list')?.value);
  if(!$('servo-preview').dataset.pending)$('servo-preview').disabled=!valid;
  if($('ptk-restore')&&!$('ptk-restore').dataset.pending)$('ptk-restore').disabled=state?.source!=='live'||!state?.capabilities.servo_write||!backup||Boolean(state?.servo_live?.active);
  if($('servo-copy')&&(ptkBusy||state?.servo_live?.active))$('servo-copy').disabled=true;
  window.updateServoLive?.();
  if($('servo-apply')&&!$('servo-apply').dataset.pending)$('servo-apply').disabled=!(state?.capabilities.ptk_servos||[4]).includes(selectedServo)||state?.source!=='live'||ptkBusy;
  if($('ptk-download'))$('ptk-download').disabled=!backup;
  if($('ptk-apply')&&!$('ptk-apply').dataset.pending)$('ptk-apply').disabled=!ptkPending||!ptkValidRecord()||!state?.capabilities.servo_write;
}
window.mountPtkTools=mountPtkTools;window.refreshPtkControls=refreshPtkControls;
