'use strict';
const $ = id => document.getElementById(id);
const icon = name => `<svg aria-hidden="true"><use href="#i-${name}"/></svg>`;
const esc = value => String(value ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const fmt = (value, digits=2) => typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : '—';
const sourceName = s => ({offline:'未连接设备',demo:'旧版演示记录',live:'实机观测',replay:'记录回放'}[s] || '等待连接');
const titles = {tools:'工具',parameters:'动作调参',motion:'运动试验',overview:'机器人工作台',engineering:'工程试验',servos:'舵机调参',monitor:'光学监视',diagnostics:'原始信号诊断',calibrate:'双眼标定',beacons:'信标灯',fusion:'光学惯性融合',layout:'信标布置',simulation:'视野与 EKF 预演',sensors:'传感器观测',mission:'任务规划',records:'记录与回放',settings:'安装与设备'};
const actionNames = {waypoint:'航点',hold:'定点停留',observe:'光学观测',grasp:'抓取',surface:'上浮'};
let state, workspace, page='overview', selectedServo=4, servoDraft, mission, missionDirty=false, servoDirty=false;
let beaconData, beaconPlan, beaconDirty=false, opticalTab='signal', toastTimer, requestBusy=false;
let series=[], lastSource='', lastTick=0, preview=null, previewStarted=0, pollFailures=0, fileHandler, missionSelected=0, missionHeadingMode=false;

async function api(path, body) {
  const response = await fetch(path, body === undefined ? {cache:'no-store'} : {method:'POST', headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const data = await response.json();
  if (!response.ok){const error=new Error(typeof data.error==='string'?data.error:`请求失败 ${response.status}`);error.status=response.status;throw error;}
  return data;
}
function toast(message, error=false) {
  $('toast').textContent=message; $('toast').className='show'+(error?' error':'');
  clearTimeout(toastTimer); toastTimer=setTimeout(()=>$('toast').className='',error?7000:4500);
}
async function task(button, action) {
  if(button?.disabled) return;
  if(button) {button.disabled=true;button.dataset.pending='true';}
  try { await action(); } catch(error) { toast(error.message,true); }
  finally { if(button && button.isConnected) {button.disabled=false;delete button.dataset.pending;} refreshControls(); }
}
function download(url) { const a=document.createElement('a');a.href=url;a.download='';a.click(); }
function importFile(handler, extension='.json') {fileHandler=handler;$('file-input').accept=extension;$('file-input').value='';$('file-input').click();}
$('file-input').addEventListener('change',async event=>{const file=event.target.files[0];if(!file)return;try{await fileHandler(await file.text(),file.name);}catch(error){toast(error.message,true);}});
const heading = (title,subtitle,actions='',eyebrow='DUMBO / CONTROL STATION') => `<div class="page-heading"><div><span class="eyebrow">${eyebrow}</span><h1>${title}</h1><p>${subtitle}</p></div><div class="page-actions">${actions}</div></div>`;
const button = (id,label,ico='',style='')=>`<button id="${id}" class="button ${style}">${ico?icon(ico):''}${label}</button>`;
const tag = (label,color='')=>`<span class="tag ${color}">${esc(label)}</span>`;
const metric = (label,id,unit,note,ico)=>`<div class="metric"><div class="metric-label">${label}</div><div class="metric-value"><span id="${id}">—</span><small>${unit}</small></div><div class="metric-note">${note}</div><span class="metric-accent">${icon(ico)}</span></div>`;
const chartPanel = (name,id,subtitle,labels,colors=['#61d8d1','#ffad60','#8ebeff']) => `<section class="panel"><div class="panel-header"><div><h2 class="panel-title">${name}</h2><div class="panel-subtitle">${subtitle}</div></div><div class="legend">${labels.map((x,i)=>`<span style="--color:${colors[i]}">${x}</span>`).join('')}</div></div><div class="chart-wrap"><canvas class="chart" id="${id}" aria-label="${name}"></canvas></div></section>`;

function robotScene() {
  return `<div class="cad-stage"><canvas id="overview-cad" class="cad-canvas" aria-label="实际 V1 总装三维模型，可拖动旋转和滚轮缩放"></canvas><div class="cad-message">正在加载 V1 原生总装…</div><div class="cad-controls"><button class="cad-tool" id="cad-reset">复位视角</button><button class="cad-tool" id="cad-shell" aria-pressed="false">切换半透明</button></div></div>`;
}

function overviewPage() {
  $('main').innerHTML=heading('机器人工作台','先连接与检查，再进入运动试验；舵机维护、光学实验与记录独立管理。',`<span class="mode-note" id="overview-mode">未连接设备 · 等待真实数据</span>${button('quick-record','开始记录','folder')}`,'WORKSPACE / OVERVIEW')+
  `<div class="metrics">${metric('电池电压','m-voltage','V','保留原始换算 · 尚未整机标定','wave')}${metric('舵机总电流','m-current','A','五路独立观测','sliders')}${metric('当前深度','m-depth','cm','深度传感器待接入','route')}${metric('IMU 温度','m-temp','°C','ICM-45686','wave')}</div>
  <div class="overview-grid"><section class="panel scene-panel"><div class="panel-header"><div><h2 class="panel-title">V1 原生总装</h2><div class="panel-subtitle">D296 腕膜 · 10 mm 钢根 · V10 绞盘</div></div><span class="scene-tag" id="scene-label">V1 / ORIGINAL CAD</span></div>${robotScene()}<div class="scene-footer"><span>ROLL <b id="roll-read">—</b></span><span>PITCH <b id="pitch-read">—</b></span><span>YAW <b id="yaw-read">—</b></span><span class="scene-axis">IMU 实时姿态 / 指令关节 / 可拖动视角</span></div></section>
  <section class="panel"><div class="panel-header"><h2 class="panel-title">系统状态</h2><a class="button link" href="#settings">诊断 ${icon('arrow')}</a></div><div class="health-list" id="health-list"></div><div class="health-bottom"><span>主控输出</span><span id="pwm-label">未知</span></div></section></div>
  <div class="lower-grid">${chartPanel('姿态趋势','overview-chart','最近 60 秒 / °',['Roll','Pitch','Yaw'])}<section class="panel"><div class="panel-header"><div><h2 class="panel-title">五路舵机电流</h2><div class="panel-subtitle">瞬时负载观测 / A</div></div><a class="button link" href="#servos">调参 ${icon('arrow')}</a></div><div class="current-grid">${Array.from({length:5},(_,i)=>`<div class="current-column"><div class="current-track"><i id="bar-${i}"></i></div><span>S${i}</span><strong id="amp-${i}">—</strong></div>`).join('')}</div><div class="panel-footnote">柱高以 1 A 为显示满量程；电流不直接等于输出扭矩。</div></section></div>
  <div class="quick-grid">${[['motion','play','开始运动试验','实时三维、发生器、姿态辅助与灯光'],['servos','sliders','舵机调参与管理','中位、增益、行程与参数草稿'],['engineering','eye','最近工程与算法对照','研究场景、完整对照和存档轨迹'],['mission','route','建立一次探索任务','规划场地航线与观测节点']].map(([url,ico,name,sub])=>`<a href="#${url}" class="quick-link"><span class="quick-icon">${icon(ico)}</span><span class="quick-copy">${name}<span>${sub}</span></span>${icon('arrow')}</a>`).join('')}</div>`;
  mountWorkbench();
  const cad=window.mountCad('overview-cad');window.overviewCad=cad;$('cad-reset').onclick=()=>cad?.reset();$('cad-shell').onclick=()=>{if(cad){cad.shell=!cad.shell;cad.canvas.dataset.shell=cad.shell?'transparent':'opaque';cad.draw();$('cad-shell').textContent=cad.shell?'切换不透明':'切换半透明';$('cad-shell').setAttribute('aria-pressed',String(cad.shell));}};
  $('quick-record').onclick=()=>task($('quick-record'),async()=>{await api('/gcs/api/record/start',{});toast('记录已开始，数据来源会随文件保存');});
}

function servoParameterHint(key){
  const f=workspace.fields[key],limit=workspace.ptk_limits?.[key]||[f[2],f[3]],step=key==='stall_time_ms'?100:1;
  const unit=f[1]||'参数值';
  return '<small class="servo-parameter-range">范围 '+limit[0]+'～'+limit[1]+' '+esc(unit)+' · 步长 '+step+(key==='inversion'?' · 0 正向 / 1 反向':'')+'</small>';
}
function servoPage(){
  const row=servoDraft.channels[selectedServo],other=Object.keys(workspace.fields).filter(k=>!['neutral','min_angle','max_angle'].includes(k));
  $('main').innerHTML=heading('舵机调参','先读取并修改参数；需要观察位置时，再开启手动测试。',`<select id="servo-select" aria-label="选择舵机">${servoDraft.channels.map(c=>`<option value="${c.id}" ${c.id===selectedServo?'selected':''}>S${c.id} · ${esc(c.label)}</option>`).join('')}</select>`)+
  `<div class="split servo-details"><section class="panel" id="servo-advanced"><div class="panel-header"><h2 class="panel-title">舵机参数</h2></div><div class="panel-body"><div class="panel-header"><h2 class="panel-title" id="servo-title">S${selectedServo} / ${esc(row.label)}</h2><span id="readback-tag"></span></div><form id="servo-form"><div class="field-grid"><label>名称<input name="label" value="${esc(row.label)}" required></label><label>用途<input name="role" value="${esc(row.role)}"></label></div><div class="page-actions">${button('servo-identity-save','保存名称到主板','check')}</div><p class="tiny muted">参数可显示主板保存的上次读回；修改前请重新读取舵机。</p>${['neutral','min_angle','max_angle'].map(k=>`<label ${'hidden'}>${workspace.fields[k][0]}${servoParameterHint(k)}<input type="${'hidden'}" name="${k}" min="0" max="4096" step="1" value="${row.parameters[k]??''}" placeholder="未读取"></label>`).join('')}<div class="field-grid editor-section">${other.map(k=>{const f=workspace.fields[k],l=workspace.ptk_limits?.[k];return `<label>${f[0]}${servoParameterHint(k)}<input name="${k}" type="number" min="${l?.[0]??f[2]}" max="${l?.[1]??f[3]}" step="${k==='stall_time_ms'?100:1}" value="${row.parameters[k]??''}" placeholder="未读取"></label>`;}).join('')}</div><p class="tiny muted">位置范围为舵机计数，不是角度。最小位置 ≤ 中位 ≤ 最大位置，最小位置必须小于最大位置；最小脉宽必须小于最大脉宽。以上为当前允许输入范围。</p><div class="form-actions">${button('servo-apply','应用参数','check','primary')}${button('servo-save','只存草稿')}${button('servo-read','重新读取','link')}${button('servo-copy','使用读回值')}<span class="muted" id="servo-apply-status"></span></div><div hidden><select id="ptk-action"><option value="block">整块读取</option></select></div><details class="editor-section"><summary>查看读回与原始记录</summary><p id="readback-note" class="tiny muted"></p><table id="readback-table"></table><pre id="ptk-raw"></pre></details></form><div class="page-actions editor-section">${button('servo-import','导入草稿','folder')}${button('servo-export','导出草稿','download')}${button('servo-preview','查看修改差异')}</div></div></section></div>`;
  $('servo-select').onchange=e=>{captureServoForm();selectedServo=Number(e.target.value);servoPage();updatePage();};
  $('servo-form').onsubmit=e=>e.preventDefault();
  $('servo-identity-save').onclick=e=>{e.preventDefault();task($('servo-identity-save'),async()=>{updateServoLive();captureServoForm();const row=servoDraft.channels[selectedServo];await api('/gcs/api/servos/identity',{servo:selectedServo,label:row.label,role:row.role});toast(`S${selectedServo} 名称已保存到主板并核对`);});};
  $('servo-form').oninput=()=>{servoDirty=true;captureServoForm();drawReadback();};
  $('servo-save').onclick=e=>{e.preventDefault();task($('servo-save'),async()=>{captureServoForm();servoDraft=await api('/gcs/api/servos/save',servoDraft);servoDirty=false;toast('草稿已保存');});};
  $('servo-export').onclick=()=>task($('servo-export'),async()=>{captureServoForm();servoDraft=await api('/gcs/api/servos/save',servoDraft);servoDirty=false;download('/gcs/api/export?kind=servos');});
  $('servo-import').onclick=()=>importFile(async content=>{servoDraft=await api('/gcs/api/servos/save',JSON.parse(content));servoDirty=false;servoPage();updatePage();toast('草稿已导入');});
  $('servo-read').onclick=e=>{e.preventDefault();(window.runPtkTask||task)($('servo-read'),async()=>{const result=await api('/gcs/api/servos/read',{servo:selectedServo});workspace.readbacks[String(result.servo)]=result;state=await api('/gcs/api/state');drawReadback();toast(result.valid?'已读取舵机参数':'读取不完整',!result.valid);});};
  $('servo-copy').onclick=e=>{e.preventDefault();const r=workspace.readbacks[String(selectedServo)];if(r?.valid){servoDraft.channels[selectedServo].parameters={...r.parameters};servoPage();updatePage();}};
  $('servo-apply').onclick=e=>{e.preventDefault();(window.runPtkTask||task)($('servo-apply'),async()=>{
    captureServoForm();if(!$('servo-form').reportValidity())return;
    if(state?.servo_live?.active)await stopServoLive();
    const r=await api('/gcs/api/servos/read',{servo:selectedServo});if(!r.valid)throw Error('未能读取当前参数');
    const changes=Object.fromEntries(Object.entries(servoDraft.channels[selectedServo].parameters).filter(([k,v])=>v!==null&&v!==r.parameters[k]));
    if(!Object.keys(changes).length){toast('参数已是当前值');return;}
    const result=await api('/gcs/api/servos/write',{servo:selectedServo,parameters:changes,snapshot_id:r.snapshot_id});workspace.readbacks[String(selectedServo)]=result.snapshot;state=await api('/gcs/api/state');drawReadback();setText('servo-apply-status','已保存到舵机');toast('参数已保存');
  });};
  window.mountPtkTools?.();drawReadback();window.mountServoGroup?.();mountServoSections();
}
function captureServoForm(){if(!$('servo-form'))return;const form=$('servo-form'),row=servoDraft.channels[selectedServo];row.label=form.elements.label.value;row.role=form.elements.role.value;for(const key of Object.keys(workspace.fields)){const v=form.elements[key].value;row.parameters[key]=v===''?null:Number(v);}}
function drawReadback(){if(!$('readback-table'))return;const record=workspace.readbacks[String(selectedServo)],valid=record?.valid===true && (!record.snapshot_id||record.snapshot_id===state?.ptk_snapshot_id) && record.device_id===state?.link.device_id && state?.source==='live';$('readback-tag').innerHTML=tag(valid?'完整回读已校验':'尚无有效回读',valid?'green':'');$('readback-note').textContent=valid?'左侧草稿与本次实机回读不同的值以橙色标出。':'完整回读通过前保持未知；不会把通信成功当作参数读取成功。';$('readback-table').innerHTML=Object.entries(workspace.fields).map(([key,f])=>{const v=valid?record.parameters[key]:null;return `<tr><td>${f[0]}</td><td class="${v!==null&&servoDraft.channels[selectedServo].parameters[key]!==null&&v!==servoDraft.channels[selectedServo].parameters[key]?'different':''}">${v??'—'}</td></tr>`;}).join('');$('servo-copy').disabled=!valid;$('ptk-raw').textContent=record?JSON.stringify(record.response,null,2):'尚无实机回包';}

function legacyPage(kind){
  const config={monitor:['光学眼实时监视','双灯方向、距离、Kalman、亮度、参考点与手动录制。','/test'],diagnostics:['原始信号诊断','四象限原始码、电压曲线、雷达、暗参考及连接诊断。','/diagnostics'],calibrate:['双眼标定','暗态、均匀光、方向采点、安装外参与独立复验。','/station'],fusion:['光学惯性融合','使用当前标定工程进行融合观测与联合原始数据记录。','/fusion']}[kind];
  $('main').innerHTML=heading(config[0],config[1],`<button id="legacy-refresh" class="button">刷新当前工作台</button><a class="button" href="/api/station/export?kind=workspace">${icon('download')}导出标定工程</a>`,'OPTICAL / SHARED WORKSPACE')+`<iframe class="legacy-frame" title="${esc(config[0])}" src="${config[2]}?embedded=1"></iframe>`;
  $('legacy-refresh').onclick=()=>document.querySelector('.legacy-frame').contentWindow.location.reload();
}
function sensorPage() {
  $('main').innerHTML=heading('传感器观测','显示新鲜观测与数据来源，缺失或陈旧的数据保持未知。',`<a class="button" href="/api/export.csv">${icon('download')}导出光学原始帧</a>`,'TELEMETRY / SENSORS')+
  `<section class="panel" style="margin-bottom:20px"><div class="panel-header"><h2 class="panel-title">硬件采样与手动载频</h2><a class="button" href="#beacons">修改十路频率</a></div><div class="panel-body"><p>IMU 固件 ODR：800 Hz（固定）。载频按信标页的逐路设置同步，采样与谐波检查仅作提示。</p><div id="sensor-sampling" class="sampling-info">正在读取实际眼板采样率…</div></div></section><div class="chart-grid">${chartPanel('姿态角','rpy-chart','最近 60 秒 / °',['Roll','Pitch','Yaw'])}${chartPanel('加速度','accel-chart','最近 60 秒 / m·s⁻²',['X','Y','Z'])}${chartPanel('角速度','gyro-chart','最近 60 秒 / rad·s⁻¹',['X','Y','Z'])}${chartPanel('五路电流','current-chart','最近 60 秒 / A',['S0','S1','S2','S3','S4'],['#248c79','#c7a15f','#6d9fae','#a18db3','#d1847e'])}</div><section class="panel"><div class="panel-header"><h2 class="panel-title">传感器清单</h2><span class="tiny muted">实机能力以固件回读为准</span></div><div class="table-wrap" style="margin-top:18px"><table class="data-table"><thead><tr><th>设备</th><th>连接</th><th>状态</th><th>说明</th></tr></thead><tbody id="sensor-registry"></tbody></table></div></section><details class="panel" style="margin-top:20px"><summary class="panel-body tiny muted">查看当前遥测快照</summary><pre id="state-json"></pre></details>`;
  api('/gcs/api/frequency-plans').then(f=>{if(page==='sensors')drawSamplingStatus(f.sampling);}).catch(e=>toast(e.message,true));

}

function drawSamplingStatus(report){setText('sensor-sampling',(report.eyes||[]).map(e=>`眼板 0x${(0x44+e.eye).toString(16).toUpperCase()}：${e.rate_hz===null?'无新鲜采样':fmt(e.rate_hz,1)+' Hz'}`).join(' · ')+'。'+(report.ready?'载频与前九次 PWM 谐波/采样混叠配置检查通过。':(report.issues||[]).join('；')));}
function missionPage() {
  $('main').innerHTML=heading('任务规划','在场地坐标系中规划航线、深度和观测动作。',button('mission-import','导入任务','folder')+button('mission-export','导出任务','download')+button('mission-save','保存任务','check','primary'),'MISSIONS / LOCAL PLANNER')+
  `<div class="notice amber">当前主控尚未实现任务上传与执行。这里可以编辑、校验、保存与本机预演；场地边界是规划约束，不是已部署的机器人围栏。</div><div class="mission-layout"><section class="panel"><div class="panel-header"><div><h2 class="panel-title ${missionDirty?'unsaved':''}" id="mission-title">${esc(mission.name)}</h2><div class="panel-subtitle">点击布点 / 空白拖画航段 / 拖橙色箭头尖调整朝向</div></div><span class="tag green">LOCAL XY</span></div><svg id="mission-map" class="mission-map" viewBox="0 0 700 355" role="img" aria-label="可编辑场地航点图"></svg><div class="map-help"><b>画航线：</b>连续点击布点，或在空白处按住拖出新航段。<b>调方向：</b>拖橙色箭头尖；拖圆点移动航点。青色箭头表示行进方向。</div><div class="map-toolbar">${button('mission-add','添加航点','plus')}${button('mission-undo','撤销')}${button('mission-redo','重做')}${button('mission-auto-heading','当前点沿线朝向','arrow')}${button('mission-preview','航线动画','play')}<a class="button" href="#simulation">视野与 EKF 预演</a><span class="muted" id="preview-label">等待规划</span></div></section><section class="panel"><div class="mission-info"><div><label>任务名称<input id="mission-name" maxlength="80" value="${esc(mission.name)}"></label><label style="margin-top:14px">坐标原点 / 方向说明<input id="mission-origin" maxlength="240" value="${esc(mission.origin)}"></label><div class="editor-section">场地与规划约束</div><div class="field-grid">${[['x_min','X 最小 / m'],['x_max','X 最大 / m'],['y_min','Y 最小 / m'],['y_max','Y 最大 / m'],['max_depth_m','最大深度 / m'],['max_speed_mps','最大速度 / m/s']].map(([key,label])=>`<label>${label}<input data-limit="${key}" type="number" step=".01" value="${mission.limits[key]}"></label>`).join('')}</div></div><div style="margin-top:15px"><div class="stat-row"><span>节点数量</span><b id="mission-count">0</b></div><div class="stat-row"><span>路径长度</span><b id="mission-distance">—</b></div><div class="stat-row"><span>理想时长</span><b id="mission-duration">—</b></div><div class="mission-help">X / Y 按场地登记方向；深度向下为正。距离与时间从首节点起算，不含机器人到首点、加减速与抓取执行时间。</div><button class="button" disabled title="等待主控实现任务协议" style="width:100%">上传机器人 · 待接口</button></div></div></section></div>
  <section class="panel"><div class="panel-header"><h2 class="panel-title">任务序列</h2><span class="tiny muted">顺序执行草案</span></div><div class="table-wrap" style="margin-top:18px"><table class="data-table"><thead><tr><th>#</th><th>动作</th><th>X / m</th><th>Y / m</th><th>深度 / m</th><th>速度 / m/s</th><th>航向 / °</th><th>停留 / s</th><th></th></tr></thead><tbody id="mission-points"></tbody></table></div></section>`;
  $('mission-name').oninput=()=>{mission.name=$('mission-name').value;dirtyMission();};$('mission-origin').oninput=()=>{mission.origin=$('mission-origin').value;dirtyMission();};
  document.querySelectorAll('[data-limit]').forEach(el=>el.onchange=()=>{mission.limits[el.dataset.limit]=Number(el.value);dirtyMission();drawMission();});
  $('mission-add').onclick=()=>addWaypoint(mission.points.at(-1)?.x??0,mission.points.at(-1)?.y??0);
  $('mission-save').onclick=()=>task($('mission-save'),async()=>{captureMissionInputs();const result=await api('/gcs/api/mission/save',mission);mission=result.mission;missionDirty=false;$('mission-title').classList.remove('unsaved');drawMission();toast('任务已保存到本机，尚未上传机器人');});
  $('mission-export').onclick=()=>task($('mission-export'),async()=>{captureMissionInputs();await api('/gcs/api/mission/save',mission);missionDirty=false;download('/gcs/api/export?kind=mission');});
  $('mission-import').onclick=()=>importFile(async text=>{const result=await api('/gcs/api/mission/save',JSON.parse(text));mission=result.mission;missionDirty=false;missionPage();updatePage();toast('任务已导入并校验');});
  $('mission-preview').onclick=()=>{if(preview){stopPreview();return;}if(!mission.points.length){toast('先添加至少一个航点',true);return;}task($('mission-preview'),async()=>{captureMissionInputs();await api('/gcs/api/mission/save',mission);missionDirty=false;previewStarted=performance.now();preview=setInterval(drawMission,80);$('mission-preview').innerHTML=icon('stop')+'停止预演';drawMission();});};
  renderMissionPoints();bindMissionMap();drawMission();
}
function recordsPage(){
  $('main').innerHTML=heading('记录与回放','把观测、来源和试验配置一起留存，支持离线复盘。',button('record-import','导入 JSONL 回放','folder')+`<a class="button" href="/gcs/api/workspace/export">${icon('download')}导出工程配置包</a>`+`<a class="button" href="/gcs/api/export?kind=events">${icon('download')}导出事件</a>`,'EXPERIMENTS / RECORDS')+
  `<section class="panel record-hero"><span class="record-orb" id="record-orb">${icon('folder')}</span><div><h2 id="record-title">准备好记录一次试验</h2><p id="record-description">5 Hz 目标采样的观测快照；持续写入本机，点击结束记录时停止。光学原始帧与联合融合记录可在标定台导出。</p></div><div class="page-actions">${button('record-start','开始记录','play','primary')}${button('record-stop','结束记录','stop')}</div></section>
  <section class="panel" style="margin-bottom:20px"><div class="panel-header"><h2 class="panel-title">本地试验记录</h2>${button('records-refresh','刷新列表')}</div><div class="table-wrap" style="margin-top:16px"><table class="data-table"><thead><tr><th>记录文件</th><th>大小</th><th>操作</th></tr></thead><tbody id="records-list"></tbody></table></div><div class="replay-box" id="replay-box" hidden>${button('replay-play','播放','play')}<input id="replay-seek" type="range" min="0" max="1" value="0" step=".05" aria-label="回放进度"><span class="tiny muted" id="replay-time">0 / 0 s</span><select id="replay-speed" style="width:80px" aria-label="回放速度"><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select></div></section>
  <div id="record-context-summary" class="panel context-summary" style="margin-bottom:20px">新记录附带场地、信标、参数和标定修订，回放时可核对当时配置。</div><section class="panel"><div class="panel-header"><h2 class="panel-title">工作区事件</h2><span class="tiny muted">连接 · 参数 · 任务 · 标定</span></div><div style="height:10px"></div><div id="event-list"></div></section>`;
  $('record-start').onclick=()=>task($('record-start'),async()=>{await api('/gcs/api/record/start',{});toast('已开始记录，文件保留数据来源与工程配置');});
  $('record-stop').onclick=()=>task($('record-stop'),async()=>{await api('/gcs/api/record/stop',{});await refreshRecordList();toast('记录已结束，可下载或回放');});
  $('records-refresh').onclick=()=>task($('records-refresh'),refreshRecordList);
  $('record-import').onclick=()=>importFile(async content=>{await api('/gcs/api/replay/load',{content});series=[];toast('已载入回放，实物控制已停用');},'.jsonl');
  $('replay-play').onclick=()=>task($('replay-play'),async()=>{await api('/gcs/api/replay/control',{playing:!state.replay.playing});});
  $('replay-seek').oninput=()=>task(null,async()=>api('/gcs/api/replay/control',{position_s:Number($('replay-seek').value)}));
  $('replay-speed').onchange=()=>task(null,async()=>api('/gcs/api/replay/control',{speed:Number($('replay-speed').value)}));
  mountBoardLogs();
  refreshRecordList().catch(e=>toast(e.message,true));
}
async function refreshRecordList(){const data=await api('/gcs/api/workspace');if(!$('records-list'))return;workspace.records=data.records;$('records-list').innerHTML=data.records.length?data.records.map(row=>`<tr><td>${esc(row.name)}</td><td>${fmt(row.bytes/1024,1)} KB</td><td><div class="page-actions"><button class="button compact" data-replay="${esc(row.name)}">回放</button><a class="button compact" href="/gcs/api/record?name=${encodeURIComponent(row.name)}">JSONL</a><a class="button compact" href="/gcs/api/record.csv?name=${encodeURIComponent(row.name)}">CSV</a></div></td></tr>`).join(''):'<tr><td colspan="3"><div class="empty">尚无试验记录，点击“开始记录”保存当前来源的观测。</div></td></tr>';document.querySelectorAll('[data-replay]').forEach(el=>el.onclick=()=>task(el,async()=>{await api('/gcs/api/replay/load',{name:el.dataset.replay});series=[];toast('回放已载入，可播放或拖动进度');}));}

function settingsPage(){
  $('main').innerHTML=heading('安装与设备','设置 IMU 安装方向，查看主板配置与连接状态。',button('settings-connect','连接机器人','link','primary'),'SYSTEM / CONNECTION')+
  `<div class="settings-grid"><section class="panel"><div class="panel-header"><h2 class="panel-title">机器人主控</h2><span id="settings-link-tag">${tag('未连接')}</span></div><div class="panel-body" id="device-info"></div></section><section class="panel"><div class="panel-header"><h2 class="panel-title">设备能力</h2><span class="tag">由当前版本决定</span></div><div class="panel-body"><div class="definition"><span>观测接口</span><b>IMU / 双光学眼 / 五路电流</b></div><div class="definition"><span>舵机读取</span><b>S0～S4 · 完整参数块读取</b></div><div class="definition"><span>舵机写入 / 运动</span><b>S0～S4 参数保存 / 中位与两端实时调整</b></div><div class="definition"><span>任务上传执行</span><b>等待主控实现</b></div><div class="definition"><span>信标</span><b>独立 R8 / 十路 HTTP 控制</b></div><div class="definition"><span>软件停止</span><b>全部 PWM 停止 + 独立信标关灯</b></div></div></section></div><section class="panel"><div class="panel-header"><h2 class="panel-title">试验工作流</h2></div><div class="panel-body"><div class="notice">1. 核对并连接机器人 → 2. 连接信标、同步频率 → 3. 完成暗态和方向标定 → 4. 记录观测、规划场地任务 → 5. 导出并回放。主控的 OTA 维护入口继续保留在原固件工具中。</div><p class="tiny muted">软件停止只覆盖已接入的软件通道，不能切断设备电源。当前没有水深、漏水或独立位置真值接口，这些状态保持未接入。工作区保存前自动保留旧版，原始试验记录按来源区分。</p><div class="page-actions"><a class="button" href="#beacons">${icon('eye')}连接协作信标</a><a class="button" href="#records">${icon('folder')}试验记录</a><a class="button" href="#diagnostics">原始光学诊断 ${icon('arrow')}</a></div></div></section>`;
  mountImuInstallation();
  $('settings-connect').onclick=()=>$('connect-dialog').showModal();
}

function drawPlot(id,keys,colors=['#61d8d1','#ffad60','#8ebeff']) {
  const canvas=$(id);if(!canvas)return;const rect=canvas.getBoundingClientRect();if(!rect.width)return;const dpr=window.devicePixelRatio||1;canvas.width=Math.round(rect.width*dpr);canvas.height=Math.round(rect.height*dpr);const ctx=canvas.getContext('2d');ctx.scale(dpr,dpr);const width=rect.width,height=rect.height,pad={l:35,r:12,t:10,b:25};let points=series.filter(p=>p.time>=performance.now()/1000-60);let values=points.flatMap(p=>keys.map(key=>p[key]).filter(Number.isFinite));if(!values.length){ctx.fillStyle='#bbd0e4';ctx.font='13px Segoe UI';ctx.textAlign='center';ctx.fillText('等待真实观测数据',width/2,height/2);return;}let min=Math.min(...values),max=Math.max(...values);if(max-min<.1){min-=.05;max+=.05;}const margin=(max-min)*.15;min-=margin;max+=margin;ctx.font='12px Segoe UI';ctx.lineWidth=.6;for(let i=0;i<4;i++){const y=pad.t+(height-pad.t-pad.b)*i/3;ctx.strokeStyle='#29485f';ctx.beginPath();ctx.moveTo(pad.l,y);ctx.lineTo(width-pad.r,y);ctx.stroke();ctx.fillStyle='#bbd0e4';ctx.textAlign='right';ctx.fillText((max-(max-min)*i/3).toFixed(max-min<3?2:0),pad.l-8,y+3);}ctx.fillStyle='#bbd0e4';ctx.textAlign='left';ctx.fillText('−60 s',pad.l,height-7);ctx.textAlign='right';ctx.fillText('现在',width-pad.r,height-7);const now=performance.now()/1000;keys.forEach((key,i)=>{ctx.beginPath();ctx.strokeStyle=colors[i];ctx.lineWidth=1.5;let pen=false;points.forEach(p=>{if(!Number.isFinite(p[key])){pen=false;return;}const x=pad.l+(p.time-(now-60))/60*(width-pad.l-pad.r),y=pad.t+(max-p[key])/(max-min)*(height-pad.t-pad.b);if(!pen){ctx.moveTo(x,y);pen=true;}else ctx.lineTo(x,y);});ctx.stroke();});if(!values.length){ctx.fillStyle='#bbd0e4';ctx.textAlign='center';ctx.fillText('等待有效观测',width/2,height/2);}}

function setText(id,value){if($(id))$(id).textContent=value;}
function updatePage(){if(!state)return;const s=state,t=s.telemetry||{},r=t.rpy||[];
  window.StationMotion?.update(s,{serviceUp:pollFailures<=2});
  $('source-label').textContent=s.source==='live'&&!s.link.connected?'主板无新数据':sourceName(s.source);$('source-button').classList.toggle('live',s.source==='live'&&s.link.connected);$('source-button').querySelector('.dot').className='dot'+(s.source==='live'&&s.link.connected?'':' amber');$('footer-dot').className='dot'+(s.source==='live'&&s.link.connected?'':' amber');
  setText('footer-status',s.source==='live'?(s.link.connected?'主板已连接':'主板离线 / 等待新数据'):s.source==='replay'?`回放 · 原始来源 ${sourceName(s.replay?.source)}`:'未连接设备 · 等待真实数据');
  window.ControllerDiscovery?.render(s);
  setText('footer-detail',s.recording.active?`正在记录 ${s.recording.count} 帧 · ${sourceName(s.recording.source)}`:'所有数据保存在本机');
  if(page==='overview'){
    updateWorkbenchStatus();
    setText('m-voltage',fmt(s.power.pack_v));setText('m-current',fmt(s.power.total_current_a));setText('m-depth',fmt(Number.isFinite(t.depth_cm)?t.depth_cm:Number.isFinite(t.depth_m)?t.depth_m*100:null));setText('m-temp',fmt(t.temperature_c,1));
    ['roll-read','pitch-read','yaw-read'].forEach((id,i)=>setText(id,fmt(r[i],1)+'°'));if($('robot-body'))$('robot-body').setAttribute('transform',`rotate(${Number.isFinite(r[0])?Math.max(-20,Math.min(20,r[0])):0} 350 200)`);
    setText('scene-label','V1 / ORIGINAL CAD');
    setText('overview-mode',s.source==='offline'?'未连接设备 · 等待真实数据':s.source==='replay'?`记录回放 · ${sourceName(s.replay?.source)} · 非现场`:s.link.connected?(s.servo_live?.active?`S${s.servo_live.servo} 实时调参中`:'实机观测'):'主板离线 · 数据已失效');
    const liveConnected=s.source==='live'&&s.link.connected,eyeStatus=i=>s.source==='replay'?'回放 / 非现场':s.source==='offline'?'未连接':s.eyes.items[i]?.connected?'在线':'无新数据';
    const health=[['wave','惯性测量单元',s.source==='replay'?'回放 / 非现场':s.sensors.imu],['eye','左光学眼 / 0x44',eyeStatus(0)],['eye','右光学眼 / 0x45',eyeStatus(1)],['sliders','舵机控制',!liveConnected?'未连接 / 待回读':s.capabilities.servo_write?'S0～S4 参数读写已就绪':s.capabilities.ptk_read?'舵机参数可读':'等待能力回读'],['link','独立光学信标',s.beacon?.connected?'已连接':'未连接'],['route','深度与漏水','未接入']];
    $('health-list').innerHTML=health.map(([ico,name,value])=>`<div class="health-row"><span class="name">${icon(ico)}${name}</span>${tag(value,/在线|已连接|已就绪/.test(value)?'green':'')}</div>`).join('');setText('pwm-label',s.source==='replay'?'回放 / 非现场':s.sensors.pwm_enabled===false?'停发 PWM':s.sensors.pwm_enabled===true?'PWM 已使能':'未知');
    s.channels.forEach((c,i)=>{setText('amp-'+i,fmt(c.current_a,2));if($('bar-'+i))$('bar-'+i).style.height=(Number.isFinite(c.current_a)?Math.max(0,Math.min(100,c.current_a*100)):0)+'%';});drawPlot('overview-chart',['r','p','y']);
  }
  if(page==='servos'){s.channels.forEach((c,i)=>setText('servo-current-'+i,fmt(c.current_a)));drawReadback();window.updateServoGroup?.();}
  if(page==='optics'&&opticalTab==='signal')s.eyes.items.forEach((eye,i)=>{if($('eye-tag-'+i))$('eye-tag-'+i).innerHTML=tag(eye.connected?(s.source==='demo'?'演示信号':'有新数据'):'无新数据',eye.connected?(s.source==='demo'?'amber':'green'):'');const mapping={A:1,B:0,C:3,D:2};Object.entries(mapping).forEach(([name,k])=>setText(`eye-${i}-${name}`,fmt(eye.volts?.[k],3)));setText('eye-age-'+i,eye.connected?`数据来源：${sourceName(s.source)}；方向标定状态以标定工程为准`:'尚无有效原始帧，电压与方向保持未知');});
  if(page==='beacons'){
    const b=s.beacon||{},status=b.status||{};if($('beacon-link-tag'))$('beacon-link-tag').innerHTML=tag(b.connected?'身份已核对':'未连接',b.connected?'green':'');if($('beacon-output-tag'))$('beacon-output-tag').innerHTML=tag(b.connected?(status.identifying?'辨认中':status.running?'编码运行':'输出关闭'):'状态未知',status.active?'amber':'');setText('beacon-lease',b.connected?(b.continuous?'持续运行':fmt((status.identifying?status.identify_remaining_ms:status.lease_remaining_ms)/1000,1)+' s'):'');setText('beacon-command-id',b.connected?status.applied_command_id??'—':'—');setText('beacon-version',b.connected?b.device_status?.version||'':'');setText('beacon-led-state',b.connected?({ready:'就绪 / 绿色心跳',booting:'启动',connecting:'等待联网',ota:'无线升级',fault:'故障'}[b.device_status?.status_leds?.state]||b.device_status?.status_leds?.state||'未提供'):'—');setText('beacon-error',b.connected?'':b.error?'当前未连接；点击开灯会自动连接。':'点击开灯即可连接并运行。');
  }
  if(page==='sensors'){
    drawPlot('rpy-chart',['r','p','y']);drawPlot('accel-chart',['ax','ay','az']);drawPlot('gyro-chart',['gx','gy','gz']);drawPlot('current-chart',['c0','c1','c2','c3','c4'],['#248c79','#c7a15f','#6d9fae','#a18db3','#d1847e']);
    const rows=[['ICM-45686','SPI / 800 Hz 固件采样',s.sensors.imu,'六轴惯导；无绝对航向保证'],['左 / 右 PDA5927','I²C / 0x44、0x45',s.eyes.items.every(x=>x.connected)?sourceName(s.source):'部分或全部无数据','独立暗态与方向标定'],['INA3221 × 2','I²C / 0x40、0x41',s.channels.every(x=>x.valid)?sourceName(s.source):'数据不完整','五路高侧电流；原始换算'],['电池 ADC','主板 ADC',s.power.fresh?sourceName(s.source):'无新数据','不借电池时间戳刷新旧电流'],['深度 / 压力','待接入','未接入','水深保持未知'],['漏水检测','待接入','未接入','没有接口时不显示“正常”']];
    $('sensor-registry').innerHTML=rows.map(row=>`<tr>${row.map(x=>`<td>${esc(x)}</td>`).join('')}</tr>`).join('');setText('state-json',JSON.stringify(s,null,2));
  }
  if(page==='records'){
    const context=s.replay?.context;setText('record-context-summary',context?`记录配置：${context.name||'未命名任务'} · ${context.points} 个航点 · ${context.beacons} 盏信标 · 标定修订 ${context.calibration_revision??'未知'}`:'新记录附带场地、信标、参数和标定修订，回放时可核对当时配置。');
    setText('record-title',s.recording.active?'正在记录这次试验':s.source==='replay'?'离线回放已载入':'准备好记录一次试验');$('record-orb')?.classList.toggle('recording',s.recording.active);if(s.recording.active)setText('record-description',`${sourceName(s.recording.source)} · ${s.recording.count} 帧 · ${s.recording.name}`);
    if($('replay-box'))$('replay-box').hidden=s.source!=='replay';if(s.replay){setText('replay-time',`${fmt(s.replay.position_s,1)} / ${fmt(s.replay.duration_s,1)} s`);if(document.activeElement!==$('replay-seek')){$('replay-seek').max=s.replay.duration_s;$('replay-seek').value=s.replay.position_s;}$('replay-play').innerHTML=icon(s.replay.playing?'stop':'play')+(s.replay.playing?'暂停':'播放');}
    $('event-list').innerHTML=s.events.map(e=>`<div class="event-row"><span class="dot ${e.level==='warning'?'amber':''}" style="margin-top:7px"></span><time>${new Date(e.time).toLocaleTimeString('zh-CN',{hour12:false})}</time><div class="event-copy">${esc(e.title)}<small>${esc(e.detail)}</small></div></div>`).join('');
  }
  if(page==='settings'){
    updateImuInstallation();
    if($('settings-link-tag'))$('settings-link-tag').innerHTML=tag(s.link.connected?'身份已核对':sourceName(s.source),s.link.connected?'green':'amber');
    const data=[['数据来源',sourceName(s.source)],['设备 ID',s.link.device_id||'尚未连接'],['固件版本',s.link.version||'—'],['主板地址',s.link.url||'—'],['信号强度',fmt(s.link.rssi_dbm,0)+' dBm'],['状态年龄',fmt(s.link.age_ms,0)+' ms'],['IMU 新鲜度',t.imu_valid?'有效':'未取得新鲜样本']];$('device-info').innerHTML=data.map(([k,v])=>`<div class="definition"><span>${k}</span><b>${esc(v)}</b></div>`).join('');
  }
  window.updateMotionLive?.();
  window.updateParametersLive?.();
  refreshControls();
}
function refreshControls(){window.updateMotionControls?.();window.refreshPtkControls?.();const live=state?.source==='live',recording=state?.recording.active;if($('servo-read'))$('servo-read').disabled=!(state?.capabilities.ptk_servos||[4]).includes(selectedServo)||!live||!state?.capabilities.ptk_read||window.isPtkBusy?.()||state?.servo_live?.active;if($('ptk-action')){const cap=workspace?.capability?.actions||'';for(const option of $('ptk-action').options)option.disabled=option.value!=='block'&&!cap.includes(option.value);}if($('record-start'))$('record-start').disabled=recording||state?.source==='replay';if($('record-stop'))$('record-stop').disabled=!recording;if($('quick-record'))$('quick-record').disabled=recording||state?.source==='replay';const connected=state?.beacon?.connected;if($('capture-start'))$('capture-start').disabled=!connected||!state?.link.connected;document.querySelectorAll('[data-pending="true"]').forEach(el=>el.disabled=true);}

function route(){let [target,sub]=location.hash.slice(1).split('/');
  $('main').classList.remove('servo-workbench');
  if(page==='motion')window.leaveMotionPage?.().catch(e=>toast(e.message,true));
  if(page==='engineering'){stopEngineeringPlayback();engineeringToken++;}
  if(target==='optics'){location.replace('#'+({beacon:'beacons',calibrate:'calibrate',fusion:'fusion',signal:'monitor'}[sub]||'monitor'));return;}
  if($('servo-form'))captureServoForm();if(page==='mission')captureMissionInputs();
  if(page==='simulation'){pauseSimulation();clearTimeout(simulationJobTimer);}

  window.disposeCad?.();if($('beacon-table'))readBeaconTable();if(page==='mission')stopPreview();
  page=target in titles?target:'overview';$('breadcrumb').textContent=titles[page];
  document.querySelectorAll('[data-page]').forEach(el=>el.classList.toggle('active',el.dataset.page===page));const advanced=document.querySelector('.advanced-nav');if(advanced?.querySelector(`[data-page="${page}"]`))advanced.open=true;
  const pages={tools:toolsPage,parameters:parametersPage,overview:overviewPage,motion:motionPage,engineering:engineeringPage,servos:servoPage,monitor:()=>legacyPage('monitor'),diagnostics:()=>legacyPage('diagnostics'),calibrate:()=>legacyPage('calibrate'),beacons:beaconsPage,fusion:()=>legacyPage('fusion'),sensors:sensorPage,mission:missionPage,records:recordsPage,settings:settingsPage,layout:layoutPage,simulation:simulationPage};
  pages[page]();window.StationMotion?.mount(page);updatePage();window.scrollTo(0,0);
}
window.addEventListener('message',e=>{if(e.origin!==location.origin||e.source!==document.querySelector('.legacy-frame')?.contentWindow)return;
  if(e.data?.type==='gcs:navigate'&&e.data.page in titles)location.hash=e.data.page;
  if(e.data?.type==='gcs:connect'){if(e.data.url)$('connect-form').elements.url.value=e.data.url;$('connect-dialog').showModal();}
  if(e.data?.type==='gcs:draft-changed'){beaconDirty=false;layoutDirty=false;beaconPlan=null;layout=null;api('/gcs/api/frequency-plans').then(f=>{frequencyRegistry=f;});}
});
async function poll(){try{const next=await api('/gcs/api/state');pollFailures=0;if(next.source!==lastSource){series=[];lastSource=next.source;stopPreview();}state=next;const now=performance.now()/1000;if(now-lastTick>.35){lastTick=now;const t=state.telemetry;const sample={time:now,r:t.rpy?.[0],p:t.rpy?.[1],y:t.rpy?.[2],ax:t.accel?.[0],ay:t.accel?.[1],az:t.accel?.[2],gx:t.gyro?.[0],gy:t.gyro?.[1],gz:t.gyro?.[2]};state.channels.forEach((c,i)=>sample['c'+i]=c.current_a);series.push(sample);series=series.filter(p=>p.time>now-61);}updatePage();if(page==='beacons'&&$('capture-progress')&&Math.floor(now)%2===0){const latest=await api('/api/station/status');setText('capture-progress',latest.capture.message+(latest.capture.state==='running'?` · ${latest.capture.collected}/5`:''));}}catch(error){pollFailures++;if(pollFailures>2){setText('footer-status','本地服务已断开，请重新启动地面站');$('source-label').textContent='服务断开';$('source-button').classList.remove('live');if(state){state.source='offline';state.link.connected=false;state.telemetry={};state.power={};state.sensors={...state.sensors,imu:'无新数据',pwm_enabled:null};state.eyes={...state.eyes,items:state.eyes.items.map(e=>({...e,connected:false,volts:null}))};state.beacon={...state.beacon,connected:false,status:{}};state.channels=state.channels.map(c=>({...c,current_a:null,valid:false}));series=[];updatePage();setText('footer-status','本地服务已断开，请重新启动地面站');setText('source-label','服务断开');}['servo-read','servo-preview','ptk-apply','ptk-restore','beacon-run','beacon-configure','beacon-off','capture-start'].forEach(id=>{if($(id))$(id).disabled=true;});}}finally{setTimeout(poll,150);}}
$('source-button').onclick=async()=>{$('connect-dialog').showModal();try{const b=await api('/gcs/api/beacon'),f=$('connect-form');f.elements.beacon_url.value=b.target.url||'http://172.20.10.13';f.elements.beacon_device_id.value=b.target.device_id||'';}catch(error){setText('connect-error',error.message);}};
document.querySelectorAll('[data-close]').forEach(el=>el.onclick=()=>$(el.dataset.close).close());
$('connect-form').onsubmit=e=>{e.preventDefault();const form=e.target,submit=form.querySelector('[type=submit]');task(submit,async()=>{setText('connect-error','正在分别核对主板与信标…');const result=await api('/gcs/api/connect',{source:'live',url:form.elements.url.value,device_id:form.elements.device_id.value,beacon:form.elements.connect_beacon.checked?{url:form.elements.beacon_url.value,device_id:form.elements.beacon_device_id.value}:undefined});workspace=await api('/gcs/api/workspace');state=await api('/gcs/api/state');series=[];const c=result.connections;if(c){setText('connect-error',`主板：${c.board.connected?'在线':c.board.message}；信标：${c.beacon.connected?'在线':c.beacon.message}`);if(c.board.connected||c.beacon.connected){$('connect-dialog').close();toast(c.both_connected?'主板与信标已连接':c.board.connected?'主板已连接，信标暂未连接':'信标已连接，主板暂未连接');}else toast('设备未连接，请检查供电、网络和地址',true);}else{$('connect-dialog').close();toast('主板身份已核对');}updatePage();});};
$('disconnect-button').onclick=()=>task($('disconnect-button'),async()=>{await api('/gcs/api/connect',{source:'offline'});state=await api('/gcs/api/state');series=[];$('connect-dialog').close();updatePage();toast('机器人已断开，观测值保持未知');});
$('stop-button').onclick=()=>task($('stop-button'),async()=>{window.cancelMotionLease?.();ownedLiveId=null;livePending=null;livePreviewPending=null;liveGeneration++;stopPreview();clearInterval(simulationTimer);simulationTimer=null;if($('sim-play'))$('sim-play').innerHTML=icon('play')+'播放';const result=await api('/gcs/api/stop',{});toast(result.message,!result.ok);});
window.addEventListener('pagehide',()=>{
  const save=(path,data)=>navigator.sendBeacon(path,new Blob([JSON.stringify(data)],{type:'application/json'}));
  if(servoDirty&&servoDraft)save('/gcs/api/servos/save',servoDraft);
  if(missionDirty&&mission)save('/gcs/api/mission/save',mission);
  if(layoutDirty&&layout&&beaconPlan)save('/gcs/api/layout/save',{layout,channels:beaconPlan});
  else if(beaconDirty&&beaconPlan)save('/gcs/api/beacon/save',{channels:beaconPlan,decoder:beaconDecoderDraft});
});
window.addEventListener('hashchange',()=>workspace&&route());
window.addEventListener('resize',()=>updatePage());
setInterval(()=>setText('clock',new Date().toLocaleString('zh-CN',{month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit',hour12:false})),1000);
document.addEventListener('DOMContentLoaded',async()=>{try{workspace=await api('/gcs/api/workspace');frequencyRegistry=await api('/gcs/api/frequency-plans');const connection=workspace.connections||{},form=$('connect-form');if(connection.robot?.url)form.elements.url.value=connection.robot.url;if(connection.robot?.device_id)form.elements.device_id.value=connection.robot.device_id;if(connection.beacon?.url)form.elements.beacon_url.value=connection.beacon.url;if(connection.beacon?.device_id)form.elements.beacon_device_id.value=connection.beacon.device_id;servoDraft=structuredClone(workspace.servos);mission=structuredClone(workspace.mission);state=await api('/gcs/api/state');route();poll();}catch(error){$('main').innerHTML=`<div class="empty">地面站启动失败：${esc(error.message)}<br>请重新运行启动脚本。</div>`;toast(error.message,true);}},{once:true});

function toolsPage(){
 const entries=[['motion','动作预演','三维观察、波形预演与运动记录'],['sensors','传感器','姿态、角速度、电流和采样状态'],['monitor','光学监视','双眼原始信号与光学观测'],['beacons','信标灯','连接和配置光学信标'],['calibrate','双眼标定','采集并保存标定数据'],['fusion','光学惯性融合','融合状态与观测'],['layout','信标布置','编辑场地和信标位置'],['diagnostics','信号诊断','检查原始信号'],['simulation','视野预演','检查场地可见范围'],['mission','任务规划','编辑航点与任务'],['engineering','工程试验','其他实验工具']];
 $('main').innerHTML=heading('工具','按需要打开；日常调参使用左侧的动作和舵机。')+'<div class="tools-grid">'+entries.map(([p,t,d])=>`<a class="tool-card" href="#${p}"><h2>${t}</h2><p>${d}</p></a>`).join('')+'</div>';
}

function mountServoSections(){
 window.mountServoWorkbench?.();
}
