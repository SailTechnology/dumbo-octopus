'use strict';
let paramView=null,paramDirty=false,paramServo=null,paramGroup='common';
function paramValue(c,p,i){return i===null?c[p.key]:c[p.key][i];}
function paramCapture(){
  const c=structuredClone(paramView.draft);
  for(const input of document.querySelectorAll('[data-param]')){
    const p=paramView.schema.parameters.find(p=>p.key===input.dataset.param),i=input.dataset.index;
    const v=p.type==='bool'?input.checked:Number(input.value);
    if(p.type!=='bool'&&(input.value.trim()===''||!Number.isFinite(v)))throw Error(p.label+' 需要有效数值');
    if(i==='')c[p.key]=v;else c[p.key][Number(i)]=v;
  }return c;
}
function paramBinding(){const b=paramView.board||{};return {draft_revision:paramView.draft_revision,device_id:b.device_id,boot_id:b.boot_id,parameter_revision:b.parameter_revision};}
function paramRenderRows(config){
  $('parameter-rows').innerHTML=paramView.schema.parameters.filter(p=>!p.hidden).map(p=>{
    const list=Array.isArray(p.default)?p.default.map((_,i)=>i):[null];
    return list.map(i=>{const v=paramValue(config,p,i),key=p.key+(i===null?'':'['+i+']'),attrs=`data-param="${p.key}" data-index="${i===null?'':i}" aria-label="${esc(key)}"`;
      let input=p.choices?`<select ${attrs}>${Object.entries(p.choices).map(([k,label])=>`<option value="${k}" ${Number(k)===v?'selected':''}>${esc(label)}</option>`).join('')}</select>`:p.type==='bool'?`<input type="checkbox" ${attrs} ${v?'checked':''}>`:`<input type="number" ${attrs} value="${v}" step="${p.type==='float'?'any':'1'}" style="width:130px">`;
      return `<tr data-key="${p.key}" data-group="${p.group}" data-search="${esc((key+' '+p.label+' '+p.group).toLowerCase())}"><td><b>${esc(p.label)}${i===null?'':` · ${i}`}</b><small style="display:block">${esc(key)}</small></td><td>${esc(p.group)}</td><td>${input} ${esc(p.unit)}</td><td data-board-key="${p.key}" data-board-index="${i===null?'':i}">—</td><td>${p.live?'运行中可应用':'停止后应用'}</td></tr>`;
    }).join('');
  }).join('');
  for(const input of document.querySelectorAll('[data-param]'))input.oninput=()=>{paramDirty=true;updateParametersLive();renderServoAlignment();};
  paramDirty=false;paramFilter();updateParametersLive();renderServoAlignment();
}
function paramFilter(){
 const q=($('param-search')?.value||'').toLowerCase();
 const common=['frequency_hz','amplitude_us','twist_us','bias_us','waveform_id','stroke_fraction'];
 for(const row of document.querySelectorAll('#parameter-rows tr')){
  const inGroup=paramGroup==='all'||(paramGroup==='common'?common.includes(row.dataset.key):paramGroup==='output'?['舵机输出','输出映射'].includes(row.dataset.group):['控制','传统 PD','级联 PID','惯性辅助','统一控制','模型先验','深度保持'].includes(row.dataset.group));
  row.hidden=q?!row.dataset.search.includes(q):!inGroup;
 }
 for(const b of document.querySelectorAll('[data-param-group]'))b.classList.toggle('active',b.dataset.paramGroup===paramGroup);
 if($('param-technical'))$('param-technical').hidden=paramGroup!=='control'&&paramGroup!=='all';
}

async function paramRequest(action,extra={},replace=false){
  const result=await api('/gcs/api/parameters',{action,...paramBinding(),...extra});
  paramView=result;
  if(replace)paramRenderRows(result.draft);
  paramProfiles();updateParametersLive();return result;
}
function paramProfiles(){if(!$('param-profile'))return;const selected=$('param-profile').value;$('param-profile').innerHTML='<option value="">选择已保存方案</option>'+Object.keys(paramView.profiles).map(n=>`<option>${esc(n)}</option>`).join('');$('param-profile').value=selected;}
async function parametersPage(){
  const response=await api('/gcs/api/parameters');if(page!=='parameters')return;paramView=response;paramServo=null;
  $('main').innerHTML=heading('动作调参','修改参数 → 应用修改 → 开始动作。满意后保存到主板，断电也保留。',button('param-stop','停止全部输出','stop','danger'))+
    `<section id="servo-alignment" class="panel alignment-panel"></section><div class="workbench-tabs">${[["common","常用动作"],["output","行程与方向"],["control","控制算法"],["all","全部参数"]].map(([k,v])=>`<button data-param-group="${k}">${v}</button>`).join('')}</div><section class="panel"><div class="panel-body"><div class="param-toolbar">${button('param-read','读取主板')}${button('param-apply','应用修改','check','primary')}${button('param-save','保存到主板')}${button('param-local','保存草稿')}${button('param-load','主板值载入草稿')}${button('param-start','开始动作','play')}<a href="#motion" class="button">动作预演 / 三维观察</a><a href="#settings" class="button">IMU 安装方向</a></div><p id="param-status" role="status"></p><div class="param-profiles"><input id="param-search" placeholder="搜索参数名称、分组或代码" aria-label="搜索参数"><select id="param-profile" aria-label="参数方案"></select><input id="param-name" placeholder="新方案名称" aria-label="新方案名称">${button('param-profile-save','保存方案')}${button('param-export','导出')}${button('param-import','导入')}</div></div><div class="table-wrap" style="max-height:55vh;overflow:auto"><table class="data-table"><thead><tr><th>参数</th><th>分组</th><th>待应用值</th><th>主板值</th><th>生效时机</th></tr></thead><tbody id="parameter-rows"></tbody></table></div></section>
    <section id="param-technical" class="panel param-technical" hidden style="margin-top:20px"><div class="panel-body"><h2>控制器实时观测</h2><p id="param-control-live">等待主板数据</p><pre id="param-pid"></pre><p class="tiny muted">角速度 PID 与级联姿态控制是待实机整定的算法。舵机没有角度反馈；这里显示的是控制量与 PWM 指令。</p></div></section>
    <section class="panel parameter-servo-duplicate" style="margin-top:20px"><div class="panel-body"><h2>停机直接写舵机</h2><p>先读取当前舵机，修改后一次写入并自动备份、独立读回；无需先开启运动测试。</p><div class="page-actions"><select id="param-servo-channel" aria-label="舵机通道">${Array.from({length:5},(_,i)=>`<option value="${i}">S${i} ${esc(workspace?.servos?.channels?.[i]?.label||'')}</option>`).join('')}</select>${button('param-servo-read','读取舵机')}${button('param-servo-write','写入修改','check')}<a href="#servos" class="button">手动位置测试 / 电流设置</a></div><form id="param-servo-form" class="field-grid" style="margin-top:18px"></form><p id="param-servo-status" role="status">未读取</p></div></section>`;
  for(const b of document.querySelectorAll('[data-param-group]'))b.onclick=()=>{paramGroup=b.dataset.paramGroup;paramFilter();};
  $('param-search').oninput=paramFilter;
  $('param-read').onclick=()=>task($('param-read'),async()=>{await paramRequest('read');toast('已读取；保留当前编辑');});
  $('param-apply').onclick=()=>task($('param-apply'),async()=>{await paramRequest('apply',{config:paramCapture()},true);toast('已应用，独立读回通过');});
  $('param-local').onclick=()=>task($('param-local'),async()=>{await paramRequest('draft',{config:paramCapture()},true);toast('草稿已保存');});
  $('param-save').onclick=()=>task($('param-save'),async()=>{if(paramDirty)throw Error('请先应用修改，再保存主板当前值');await paramRequest('save');toast('主板断电保存已确认');});
  $('param-load').onclick=()=>task($('param-load'),()=>paramRequest('load_board',{},true));
  $('param-stop').onclick=()=>task($('param-stop'),async()=>{await api('/gcs/api/stop',{});await paramRequest('read');});
  $('param-start').onclick=()=>task($('param-start'),async()=>{
    const config=paramCapture();await paramRequest('read');
    await api('/gcs/api/motion',{action:'start',boot_id:paramView.board.boot_id,config});
    await paramRequest('read');toast('动作已启动，点击停止全部输出结束');
  });
  $('param-profile-save').onclick=()=>task($('param-profile-save'),async()=>{await paramRequest('profile',{name:$('param-name').value,config:paramCapture()});toast('方案已保存');});
  $('param-profile').onchange=()=>{const p=paramView.profiles[$('param-profile').value];if(p){paramRenderRows(p.config);paramDirty=true;updateParametersLive();}};
  $('param-export').onclick=()=>task($('param-export'),async()=>{const blob=new Blob([JSON.stringify({kind:'dumbo_parameters',schema_version:1,config:paramCapture()},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='dumbo-parameters.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);});
  $('param-import').onclick=()=>importFile(text=>{const p=JSON.parse(text);if(p.kind!=='dumbo_parameters'||p.schema_version!==1||!p.config||Object.keys(p.config).sort().join()!=Object.keys(paramView.draft).sort().join())throw Error('参数文件版本或字段不匹配');paramRenderRows(p.config);paramDirty=true;updateParametersLive();toast('已载入待应用值，尚未写入设备');});
  $('param-servo-channel').onchange=()=>{paramServo=null;$('param-servo-form').innerHTML='';setText('param-servo-status','请读取当前通道');updateParametersLive();};
  $('param-servo-form').onsubmit=e=>e.preventDefault();
  $('param-servo-read').onclick=()=>task($('param-servo-read'),async()=>{paramServo=await api('/gcs/api/servos/read',{servo:Number($('param-servo-channel').value),action:'block'});paramServoForm();});
  $('param-servo-write').onclick=()=>task($('param-servo-write'),async()=>{
    if(!paramServo?.valid)throw Error('先读取当前舵机');const changes={};
    for(const input of $('param-servo-form').elements){const v=Number(input.value);if(!input.reportValidity()||!Number.isInteger(v))throw Error('舵机参数需要有效整数');if(v!==paramServo.parameters[input.name])changes[input.name]=v;}
    if(!Object.keys(changes).length)throw Error('参数没有变化');
    const result=await api('/gcs/api/servos/write',{servo:paramServo.servo,snapshot_id:paramServo.snapshot_id,parameters:changes});paramServo=result.snapshot;paramServoForm();toast('舵机写入和独立读回通过');
  });
  paramProfiles();paramRenderRows(paramView.draft);
  if(state?.source==='live')try{await paramRequest('read');}catch(e){toast(e.message,true);}
}
function paramServoForm(){
  if(!paramServo?.valid){setText('param-servo-status','读取无效，请检查设备连接');return;}
  $('param-servo-form').innerHTML=Object.entries(paramServo.parameters).filter(([k])=>workspace.fields[k]).map(([k,v])=>{const f=workspace.fields[k],limits=workspace.ptk_limits?.[k];return `<label>${esc(f[0])} / ${esc(f[1])}<input name="${k}" type="number" min="${limits?.[0]??f[2]}" max="${limits?.[1]??f[3]}" step="${k==='stall_time_ms'?100:1}" value="${v}" required></label>`;}).join('');
  setText('param-servo-status',`S${paramServo.servo} 实际读回 · 修改后点击写入`);updateParametersLive();
}
function updateParametersLive(){
  if(page!=='parameters'||!$('param-status')||!paramView)return;
  const m=state?.motion||{},b=paramView.board||{},fresh=state?.source==='live'&&m.fresh;
  const drift=fresh&&(m.boot_id!==b.boot_id||m.parameter_revision!==b.parameter_revision);
  setText('param-status',`${paramDirty?'有未应用编辑':'草稿就绪'} · ${b.parameter_schema===1?`主板修订 ${b.parameter_revision} · ${b.parameters_saved?'已断电保存':'RAM 值未保存'}`:'尚未读取 0.8.0 参数接口'}${drift?' · 主板值已改变，请读取':''}`);
  for(const cell of document.querySelectorAll('[data-board-key]')){const value=b.config?.[cell.dataset.boardKey];cell.textContent=Array.isArray(value)?value[Number(cell.dataset.boardIndex)]:value??'—';}
  const setDisabled=(id,v)=>{if($(id)&&!$(id).dataset.pending)$(id).disabled=v;};
  setDisabled('param-start',!fresh||m.active!==false||m.pwm_enabled!==false);
  setDisabled('param-save',!fresh||m.pwm_enabled!==false||paramDirty||drift);
  setDisabled('param-apply',!fresh||b.parameter_schema!==1||drift);
  setDisabled('param-servo-read',!fresh||m.pwm_enabled!==false);
  setDisabled('param-servo-write',!fresh||m.pwm_enabled!==false||!paramServo?.valid);
  setText('param-control-live',fresh?`${m.active?'运行中':'输出停止'} · ${m.pose_valid?'IMU 有效':'IMU 无有效样本'} · ${m.saturated?'输出触限':'未触限'} · 相位 ${fmt(m.phase_rad,2)}`:'主板数据已过期，控制状态未知');
  setText('param-pid',fresh?JSON.stringify({rate_target:m.rate_target_dps,rate_measured:m.body_rate_dps,P:m.pid_p,I:m.pid_i,D:m.pid_d,FF:m.pid_ff,correction_us:m.correction_us},null,2):'—');
}

function renderServoAlignment(){
  const panel=$('servo-alignment');if(!panel)return;
  let c;try{c=paramCapture();}catch(e){return;}
  panel.innerHTML=`<div class="panel-header"><div><h2 class="panel-title">舵机对齐 · 标定与运动学共用</h2><p class="panel-subtitle">① 校准舵机内部中位与对称端点 → ② 导入实际 PWM 范围 → ③ 应用并保存到主板</p></div><a class="button" href="#servos">舵机内部标定</a></div><div class="panel-body"><p>Roll：−90° ↔ 0° ↔ +90°。Flap：−${c.flap_total_deg/2}° ↔ 0° ↔ +${c.flap_total_deg/2}°，总行程 ${c.flap_total_deg}°（两侧共用，可在行程与方向中调整）。</p><div class="alignment-grid">${['左 Roll','左 Flap','右 Roll','右 Flap'].map((name,i)=>{const ch=c.channel[i],zero=c.center_us[ch]+c.trim_us[ch],span=c.pwm_half_span_us[i],half=i%2?c.flap_total_deg/2:90,actual=Math.min(span,zero-c.min_us[ch],c.max_us[ch]-zero);return `<article class="alignment-card"><h3>${name} <span>S${ch}</span></h3><p>方向 ${c.direction[i]>0?'+1':'−1'} · 零点 ${zero} μs</p><div class="alignment-scale"><b>−${half}°</b><b>0°</b><b>+${half}°</b></div><div class="alignment-track"><i></i></div><div class="alignment-scale"><span>${zero-c.direction[i]*span} μs</span><span>${zero} μs</span><span>${zero+c.direction[i]*span} μs</span></div><p>正负半行程 ${span} μs${actual<span?` · 输出限幅 ±${actual} μs`:''}</p><button class="button" data-align-import="${i}">从 S${ch} 实际读回同步 PWM</button></article>`;}).join('')}</div><p class="alignment-hint">PWM 占空比围绕中位等量增减；左右安装反向由方向 ±1 表示。角度是标定换算的指令角度，没有机械角度反馈。</p><p id="alignment-status" role="status"></p></div>`;
  for(const button of panel.querySelectorAll('[data-align-import]'))button.onclick=()=>task(button,async()=>{
    const i=Number(button.dataset.alignImport),draft=paramCapture(),ch=draft.channel[i];
    const record=await api('/gcs/api/servos/read',{servo:ch,action:'block'}),p=record.parameters;
    if(!record.valid||!p||!Number.isInteger(p.min_pulse_us)||!Number.isInteger(p.max_pulse_us)||p.min_pulse_us>=p.max_pulse_us)throw Error('实际 PWM 读回无效');
    const center=Math.round((p.min_pulse_us+p.max_pulse_us)/2);
    const span=Math.min(center-p.min_pulse_us,p.max_pulse_us-center);
    draft.center_us[ch]=center;draft.trim_us[ch]=0;draft.min_us[ch]=p.min_pulse_us;draft.max_us[ch]=p.max_pulse_us;draft.pwm_half_span_us[i]=span;
    paramRenderRows(draft);paramDirty=true;updateParametersLive();
    setText('alignment-status',`S${ch} 已同步到待应用值；请应用修改并保存到主板。安装方向保持当前设置，请核对。`);
  });
}
