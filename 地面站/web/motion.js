'use strict';
let motionViewer=null,motionDraft=MotionMath.defaults(),motionPreview=null,motionPreviewTimer=null;
let motionOwner=null,motionHeartbeatTimer=null,motionGeneration=0,motionStarting=false,motionFrequencyPending=false;
let motionStartingAutonomous=false;
const motionLedStates={
  idle:['待机','蓝色呼吸'],servo_manual:['手动舵机','紫色常亮'],fin_generator:['普通拍动','青色随拍频明暗'],
  attitude_assist:['通信姿态辅助','绿色单闪'],autonomous_stabilize:['入水限时自稳','绿色双闪'],
  motion_finishing:['入水自稳最后 3 秒','黄色双闪'],motion_limited:['输出受限，仍在运行','黄色快闪'],
  motion_complete:['到时结束，PWM 已停','白色慢闪'],motion_stopped:['手动停止，PWM 已停','蓝色常亮'],
  motion_fault:['保护或故障停机','红色快闪'],updating:['固件升级','白色快闪'],optical_led_test:['光学灯测试','专用编码闪烁']
};
function movementLedLegend(){return Object.entries(motionLedStates).filter(([key])=>key!=='optical_led_test').map(([key,[label,pattern]])=>`<div data-led-state="${key}"><span>${label}</span><b>${pattern}</b></div>`).join('');}
const motionTargets=[['target_roll_deg','目标横滚 / °',-20,20,1],['target_pitch_deg','目标俯仰 / °',-20,20,1]];
const motionFields=[['frequency_hz','起始拍动频率 / Hz',.1,1.5,.01],['amplitude_us','共同拍幅 / μs',0,80,1],['twist_us','转盘周期幅值 / μs',0,60,1],['bias_us','推进偏置 / μs',-40,40,1],['yaw_rate_dps','目标转速 / °/s',-30,30,1],['duration_s','试验时长 / s',1,60,1]];
const motionAdvanced=[['frequency_slew_hz_s','频率变化上限 / Hz/s',.05,1,.05],['ramp_s','渐入时间 / s',1,10,.5],['slew_us_s','输出速度上限 / μs/s',10,300,10],['kp_roll','横滚 P / μs/°',-3,3,.1],['kd_roll','横滚 D',-2,2,.05],['kp_pitch','俯仰 P / μs/°',-3,3,.1],['kd_pitch','俯仰 D',-2,2,.05],['kd_yaw','偏航角速度 D',-2,2,.05]];
function motionInputs(rows){return rows.map(([key,label,min,max,step])=>`<label>${label}<input name="${key}" type="number" min="${min}" max="${max}" step="${step}" value="${motionDraft[key]}" required></label>`).join('');}
function captureMotion(){
  const form=$('motion-form');if(!form)return structuredClone(motionDraft);
  if(!form.reportValidity())throw Error('请检查运动参数范围');
  const c=structuredClone(motionDraft);for(const [key] of [...motionFields,...motionAdvanced,...motionTargets])c[key]=Number(form.elements[key].value);
  c.stabilize=form.elements.stabilize.checked;
  c.autonomous=form.elements.autonomous.checked;
  if(c.autonomous&&!c.stabilize)throw Error('入水限时自稳需要开启姿态控制');
  for(let i=0;i<4;i++){c.channel[i]=Number(form.elements['channel'+i].value);c.direction[i]=Number(form.elements['direction'+i].value);}
  for(let i=0;i<5;i++)c.center_us[i]=Number(form.elements['center'+i].value);
  for(let i=0;i<3;i++)c.mount_deg[i]=Number(form.elements['mount'+i].value);
  if(new Set(c.channel).size!==4)throw Error('四个鳍轴不能重复使用同一通道');motionDraft=c;return c;
}
async function motionPage(){
  const generation=++motionGeneration;
  try {const saved=await api('/gcs/api/motion');if(page!=='motion'||generation!==motionGeneration)return;motionDraft=saved.draft;}catch(e){toast(e.message,true);}
  if(page!=='motion')return;
  $('main').innerHTML=heading('运动试验','横列双旋翼式分配 · 连续变频双鳍发生器 · 实时姿态与关节显示',button('motion-record','开始记录','folder')+`<a href="#servos" class="button">舵机参数</a>`,'ROBOT / MOTION')+
    `<div class="motion-steps"><span>① 核对通道与方向</span><span>② 预演动作</span><span>③ 小幅试验与记录</span></div><div class="motion-grid"><section class="panel motion-view" id="motion-view"><div class="panel-header motion-topline"><h2 class="panel-title">实时机体与鳍片</h2><span id="motion-source" class="motion-source">等待设备数据</span></div><div class="cad-stage"><canvas id="motion-cad" aria-label="实时姿态与舵机指令三维模型"></canvas><div class="cad-message">加载本地装配模型…</div></div><div class="motion-rpy">${['ROLL','PITCH','YAW'].map((v,i)=>`<div><span>${v}${i===2?' · 相对航向':''}</span><b id="motion-rpy-${i}">—</b></div>`).join('')}</div><div id="motion-state" class="motion-state">主板未连接</div><div class="panel-body"><div class="page-actions">${button('motion-preview','离线动作预演','play')}${button('motion-preview-stop','结束预演')}${button('motion-view-reset','复位视角')}</div><div id="preview-angles" hidden><p class="motion-note">手动改变预演机体姿态，观察姿态辅助修正。这里只演示控制指令与运动学，不求解水动力。</p><div class="preview-attitude">${['Roll','Pitch','Yaw'].map((n,i)=>`<label>${n} / °<input id="preview-angle-${i}" type="range" min="-30" max="30" step="1" value="0"></label>`).join('')}</div></div><p class="motion-note">机体跟随 IMU 实测姿态；鳍片与绞盘显示 PWM 换算的指令角度，默认 1000 μs / 90°。实际角度反馈未接入，腕膜变形未建模。</p></div></section>
    <section class="panel motion-controls"><div class="panel-header"><h2 class="panel-title">发生器与姿态辅助</h2><span id="motion-mode-tag" class="tag">待机</span></div><form id="motion-form" class="panel-body"><label class="motion-check"><input name="autonomous" type="checkbox" ${motionDraft.autonomous?'checked':''}>入水限时自稳：失联后继续，到时停止</label><p class="motion-note">水平自稳目标默认 0° / 0°，偏航抑制转动；不包含定深或定点。开始即动作，不检测是否已入水。</p><div class="field-grid">${motionInputs(motionTargets)}</div><label class="motion-check"><input name="stabilize" type="checkbox" ${motionDraft.stabilize?'checked':''}>启用姿态自稳：跟踪横滚 / 俯仰目标，抑制偏航转动</label><div class="field-grid">${motionInputs(motionFields)}</div><p class="motion-note">共同拍幅作为升力基底；共同转盘偏置调推进方向；左右差动修正姿态和转向。输出保持 1400～1600 μs，小幅测试起步。</p><section class="motion-frequency" aria-label="运行中变频"><h3>运行中变频</h3><div class="motion-frequency-values"><div><span>发生器当前</span><strong id="motion-frequency-current">—</strong></div><div><span>已接受目标</span><strong id="motion-frequency-confirmed">—</strong></div><div><span>变化上限</span><strong id="motion-frequency-rate">—</strong></div></div><div class="motion-frequency-input"><label>目标拍动频率 / Hz<input id="motion-frequency-target" data-motion-frequency type="number" min="0.1" max="1.5" step="0.01" value="${motionDraft.frequency_hz}" required disabled></label>${button('motion-frequency-apply','应用目标频率')}</div><input id="motion-frequency-slider" data-motion-frequency type="range" aria-label="目标拍动频率" min="0.1" max="1.5" step="0.01" value="${motionDraft.frequency_hz}" disabled><p id="motion-frequency-note" class="motion-note"></p></section><details><summary>安装、方向与控制增益</summary><div class="field-grid" style="margin-top:14px">${motionInputs(motionAdvanced)}</div><p class="motion-note">安装角定义：机体坐标转到 IMU 坐标的 Z-Y-X 旋转；机体 +X 向前、+Y 向左、+Z 向上。先确认正负方向，再开闭环。</p><div class="field-grid">${['Roll','Pitch','Yaw'].map((n,i)=>`<label>安装 ${n} / °<input name="mount${i}" type="number" min="-180" max="180" step=".1" value="${motionDraft.mount_deg[i]}" required></label>`).join('')}</div><div class="motion-map" style="margin-top:14px">${['A1 转盘','B1 拍动','A2 转盘','B2 拍动'].map((name,i)=>`<div><label>${name}<select name="channel${i}">${[0,1,2,3].map(n=>`<option value="${n}" ${n===motionDraft.channel[i]?'selected':''}>S${n}</option>`).join('')}</select></label><label>方向<select name="direction${i}"><option value="1" ${motionDraft.direction[i]===1?'selected':''}>+1</option><option value="-1" ${motionDraft.direction[i]===-1?'selected':''}>−1</option></select></label></div>`).join('')}</div><div class="field-grid">${[0,1,2,3,4].map(i=>`<label>S${i} 中位 / μs<input name="center${i}" type="number" min="1450" max="1550" step="1" value="${motionDraft.center_us[i]}" required></label>`).join('')}</div></details><label class="motion-check"><input id="motion-map-confirm" type="checkbox">已现场核对四个鳍轴的通道、方向和中位；S4 保持设置中位</label><label class="motion-check"><input id="motion-attitude-confirm" type="checkbox">已核对 IMU 安装方向及姿态修正方向（闭环必选）</label><label id="motion-autonomous-consent" class="motion-check" hidden><input id="motion-autonomous-confirm" type="checkbox">确认运行时长与修正方向；失联或关闭页面后仍自稳，水下无线停止可能无效，已安排可回收测试</label><div class="motion-actions">${button('motion-save','保存试验配置')}${button('motion-start','开始实机试验','play','primary')}${button('motion-stop','停止发生器与全部 PWM','stop','danger')}</div><progress id="motion-progress" class="motion-progress" max="1" value="0"></progress><p id="motion-policy" class="motion-policy"></p><p id="motion-message" role="status" class="motion-note"></p></form></section></div>
    <section class="panel"><div class="panel-header"><h2 class="panel-title">五路输出与电流</h2><span class="tiny muted">实测角度：未提供 · 指令角度：名义换算</span></div><div class="table-wrap"><table class="data-table motion-table"><thead><tr><th>通道</th><th>职责</th><th>PWM 指令</th><th>指令角度 / °</th><th>实测角度</th><th>电流 / A</th></tr></thead><tbody id="motion-channel-table"></tbody></table></div></section>
    <section class="panel" style="margin-top:20px"><div class="panel-header"><h2 class="panel-title">灯光与电池</h2><span id="motion-battery-voltage" class="tiny muted">—</span></div><div class="panel-body motion-leds"><div class="motion-led"><strong><i id="motion-small-led"></i>小灯 · 电量</strong><p>≥4.0 V 绿；3.8～4.0 V 黄；≤3.8 V 红闪。按较低电芯判断，≤3.6 V 主控深睡。</p></div><div class="motion-led"><strong><i id="motion-large-led"></i>大灯 · 运动状态</strong><p id="motion-large-led-state" role="status">未读取大灯状态</p><div class="motion-led-legend">${movementLedLegend()}</div><p>0.7.3 灯语。绿灯表示自稳控制运行；是否已平衡要看实际姿态。黄快闪表示最近 1 秒出现输出受限，最后 3 秒优先黄双闪。断网不改变主板本地灯语。</p></div></div></section>`;
  motionViewer=window.mountCad('motion-cad');if(motionViewer)motionViewer.focusRobot=true;
  $('motion-form').onsubmit=e=>e.preventDefault();
  $('motion-form').oninput=()=>updateMotionControls();
  $('motion-form').elements.autonomous.onchange=()=>{
    if($('motion-form').elements.autonomous.checked)$('motion-form').elements.stabilize.checked=true;
    $('motion-autonomous-confirm').checked=false;updateMotionControls();
  };
  $('motion-frequency-slider').oninput=()=>{$('motion-frequency-target').value=$('motion-frequency-slider').value;};
  $('motion-frequency-target').oninput=()=>{if($('motion-frequency-target').checkValidity())$('motion-frequency-slider').value=$('motion-frequency-target').value;};
  $('motion-frequency-apply').onclick=()=>task($('motion-frequency-apply'),setMotionFrequency);
  $('motion-save').onclick=()=>task($('motion-save'),async()=>{await api('/gcs/api/motion/save',captureMotion());toast('试验配置已保存');});
  $('motion-start').onclick=()=>task($('motion-start'),startMotion);
  $('motion-stop').onclick=()=>task($('motion-stop'),()=>stopMotion(true));
  $('motion-preview').onclick=()=>task($('motion-preview'),startMotionPreview);
  $('motion-preview-stop').onclick=()=>{stopMotionPreview();updateMotionLive();};
  $('motion-view-reset').onclick=()=>{motionViewer?.reset();if(motionViewer)motionViewer.focusRobot=true;};
  $('motion-record').onclick=()=>task($('motion-record'),async()=>{await api(state?.recording?.active?'/gcs/api/record/stop':'/gcs/api/record/start',{});toast('记录状态已更新');});
  updateMotionLive();
}
function motionScene(viewer,rpy,pulses,config){
  if(!viewer)return;const angles=MotionMath.angles(pulses,config);
  viewer.focusRobot=true;viewer.setScene({reference:[0,0,0],robot_position_m:[0,0,0],beacons:[],closeup:true,floor_z_m:viewer.metadata?.bounds_min_m?.[1]-.014||-.16,body_rotation:MotionMath.rotation(rpy||[0,0,0]),joint_angles_deg:angles});
  viewer.canvas.dataset.pose=JSON.stringify(rpy);viewer.canvas.dataset.joints=JSON.stringify(angles);
}
function updateMotionControls(){
  if(!$('motion-start'))return;
  const m=state?.motion||{},online=state?.source==='live'&&m.fresh&&m.ready,closed=$('motion-form').elements.stabilize.checked;
  const autonomous=$('motion-form').elements.autonomous.checked;
  const targets=motionTargets.some(([key])=>Number($('motion-form').elements[key].value)!==0);
  $('motion-start').disabled=!online||m.active!==false||m.pwm_enabled!==false||motionStarting||!!motionOwner||!!motionPreview||!$('motion-map-confirm').checked||(closed&&(!$('motion-attitude-confirm').checked||!m.pose_valid))||!!state?.servo_group?.protection?.latched||(autonomous&&(!closed||!m.autonomous_stabilize_available||!$('motion-autonomous-confirm').checked))||(targets&&!m.attitude_targets_available);
  $('motion-stop').disabled=state?.source!=='live'&&!motionPreview;
  $('motion-preview').disabled=!!motionOwner||motionStarting||m.active===true;
  $('motion-preview-stop').disabled=!motionPreview;
  const frequencyAllowed=!!motionPreview||!!(motionOwner&&online&&m.active===true&&m.variable_frequency_available&&m.boot_id===motionOwner.boot_id&&m.session_id===motionOwner.session_id);
  for(const e of $('motion-form').querySelectorAll('input,select'))e.disabled=e.hasAttribute('data-motion-frequency')?(!frequencyAllowed||motionFrequencyPending):(!!motionOwner||motionStarting||m.active===true||!!motionPreview);
  if(autonomous)$('motion-form').elements.stabilize.disabled=true;
  $('motion-autonomous-consent').hidden=!autonomous;
  setText('motion-start',autonomous?'开始入水限时自稳':'开始实机试验');
  setText('motion-policy',autonomous?'入水限时自稳：失联、隐藏或关闭页面后继续运行；到时或保护触发即停。水下停止命令可能无法送达。':'通信续租试验：800 ms 无续租即停；切换页面或隐藏窗口即停止。单次最长 60 s。');
  $('motion-frequency-apply').disabled=!frequencyAllowed||motionFrequencyPending;
  $('motion-save').disabled=!!motionOwner||motionStarting||m.active===true||!!motionPreview;
  setText('motion-frequency-note',motionPreview?'预演中可随时调频，模型保持连续拍动。':m.fresh&&!m.variable_frequency_available?'当前固件不支持运行中变频，需升级至 0.7.1。':motionOwner?'设置目标后点击应用；拍幅保持不变，试验倒计时继续。':'开始离线预演或本页实机试验后，可在这里平滑调频。');
  setText('motion-record',state?.recording?.active?'结束记录':'开始记录');
}
function drawMotionValues(rpy,pulses,config,isPreview=false){
  ['0','1','2'].forEach((i)=>setText('motion-rpy-'+i,Number.isFinite(rpy?.[i])?fmt(rpy[i],1)+'°':'—'));
  const role=['A1 转盘','B1 拍动','A2 转盘','B2 拍动'];
  if($('motion-channel-table'))$('motion-channel-table').innerHTML=Array.from({length:5},(_,i)=>{
    const logical=config.channel.indexOf(i),angle=Number.isFinite(pulses?.[i])?(pulses[i]-config.center_us[i])*(i===4?1:config.direction[logical])/(1000/90):null;
    return `<tr><td>S${i}</td><td>${i===4?'腕部 / 绞盘':role[logical]}</td><td>${Number.isFinite(pulses?.[i])?fmt(pulses[i],0)+' μs':'—'}</td><td>${fmt(angle,2)}</td><td>未提供</td><td>${isPreview?'—':fmt(state?.channels?.[i]?.current_a,3)}</td></tr>`;
  }).join('');
}
function updateMotionLive(){
  const m=state?.motion||{},fallback=m.protocol!=='dumbo_motion_v1'&&state?.source==='live'&&state?.telemetry?.imu_valid;
  const rpy=m.fresh&&m.pose_valid?m.body_rpy_deg:fallback?state.telemetry.rpy:null;
  const pulses=m.fresh?m.pulse_us:null,config=m.config||motionDraft;
  if(page==='overview'){
    if(rpy)motionScene(window.overviewCad,rpy,pulses,config);
    if(window.overviewCad)window.overviewCad.canvas.style.opacity=rpy?'1':'.55';
    setText('scene-label',rpy?'IMU 实时姿态 · PWM 指令关节':'无新姿态 · 模型暂停');
  }
  if(page!=='motion'||!$('motion-source'))return;
  if(!motionPreview){
    if(rpy||pulses?.some(Number.isFinite))motionScene(motionViewer,rpy,pulses,config);
    $('motion-view').classList.toggle('motion-stale',!rpy&&!pulses?.some(Number.isFinite));
    $('motion-source').className='motion-source';setText('motion-source',rpy?'IMU 实时姿态 / 指令关节':'无新姿态 · 模型暂停');
    drawMotionValues(rpy,pulses,config);
    const independent=motionOwner?.autonomous||config.autonomous;
    const message=!m.fresh?(state?.source==='live'?(independent?'自稳状态未知 · 失联不自动停机 · 等待重连确认':'运动遥测过期或固件不支持 · 等待新数据'):'主板未连接 · 可先离线预演'):m.active?`${config.autonomous?'入水限时自稳':config.stabilize?'姿态辅助':'手动发生器'} · 剩余 ${fmt(m.remaining_ms/1000,1)} s · ${m.saturated?'输出受限':'包络内'} · 遥测 ${fmt(m.receive_age_ms,0)} ms`:`PWM ${m.pwm_enabled?'手动输出':'已停止'} · ${motionReason(m.reason)}`;
    setText('motion-state',message);setText('motion-mode-tag',m.active?'运行中':'待机');
    $('motion-progress').value=m.active?1-m.remaining_ms/(config.duration_s*1000):0;
  }
  const leds=state?.status_leds||{};for(const [id,rgb,ready] of [['motion-small-led',leds.onboard_rgb,leds.onboard_driver_ready],['motion-large-led',leds.external_rgb,leds.external_driver_ready]])if($(id))$(id).style.background=rgb&&ready!==false?`rgb(${rgb.map(v=>Math.min(255,v*2.5)).join(',')})`:'#425364';
  const ledState=motionLedStates[leds.state];
  setText('motion-large-led-state',leds.external_driver_ready===false?'大灯驱动异常，灯语未确认':ledState?`${ledState[0]} · ${leds.movement_policy_version>=2?ledState[1]:'旧版灯语，请升级至 0.7.3'}`:'未读取大灯状态');
  for(const row of document.querySelectorAll('[data-led-state]'))row.classList.toggle('active',leds.movement_policy_version>=2&&leds.external_driver_ready!==false&&row.dataset.ledState===leds.state);
  const g=state?.servo_group||{};setText('motion-battery-voltage',state?.link?.connected?`电芯 ${fmt(g.cell1_v,3)} / ${fmt(g.cell2_v,3)} V`:'电芯电压未知');
  if(motionOwner&&m.fresh&&(m.boot_id!==motionOwner.boot_id||m.session_id>motionOwner.session_id||(m.session_id===motionOwner.session_id&&m.active===false))){clearTimeout(motionHeartbeatTimer);motionOwner=null;motionGeneration++;}
  updateMotionControls();
  updateMotionFrequency();
}
function resetMotionFrequencyInput(frequency){for(const id of ['motion-frequency-slider','motion-frequency-target'])if($(id))$(id).value=frequency;}
function updateMotionFrequency(){
  if(!$('motion-frequency-current'))return;
  const m=state?.motion||{},s=motionPreview||(m.fresh&&m.active&&m.variable_frequency_available?m:null);
  setText('motion-frequency-current',s?fmt(s.current_frequency_hz,2)+' Hz':'—');
  setText('motion-frequency-confirmed',s?fmt(s.config.frequency_hz,2)+' Hz':'—');
  setText('motion-frequency-rate',s?fmt(s.config.frequency_slew_hz_s,2)+' Hz/s':'—');
}
async function setMotionFrequency(){
  const input=$('motion-frequency-target');if(!input.reportValidity())throw Error('目标频率范围为 0.1～1.5 Hz');
  const target=Number(input.value);
  if(motionPreview){if(!MotionMath.setFrequency(motionPreview,target))throw Error('目标频率无效');updateMotionFrequency();return;}
  const m=state?.motion,owner=motionOwner,epoch=motionGeneration;
  if(!owner||!m?.fresh||!m.active||!m.variable_frequency_available)throw Error('当前会话不可调频');
  motionFrequencyPending=true;updateMotionControls();
  try{
    const r=await api('/gcs/api/motion',{action:'set_frequency',...owner,frequency_hz:target});
    if(epoch!==motionGeneration||motionOwner!==owner)return;
    if(!r.accepted||r.boot_id!==owner.boot_id||r.session_id!==owner.session_id)throw Error('调频应答与运行会话不一致');
    if((r.server_ms||0)>=(state.motion.server_ms||0))state.motion={...r,fresh:true,receive_age_ms:0};
    setText('motion-message',`目标频率已接受：${fmt(target,2)} Hz；发生器平滑过渡。`);updateMotionLive();
  }catch(e){if(epoch===motionGeneration){await stopMotion(true);throw e;}}
  finally{motionFrequencyPending=false;updateMotionControls();}
}
function motionReason(reason){return ({idle:'待机',running:'运行',motion_complete:'限时结束',motion_manual_stop:'手动停止',manual_stop:'手动停止',connection_timeout:'连接超时停止',motion_lease_expired:'续租超时停止',motion_imu_stale:'姿态数据无效，已停止',motion_tilt_limit:'倾角超过 35°，已停止',motion_timing_fault:'控制时序异常，已停止',motion_driver_error:'PWM 驱动异常',ota:'升级已停止输出'}[reason]||reason||'等待状态');}
async function startMotion(){
  const config=captureMotion(),epoch=++motionGeneration;motionStarting=true;motionStartingAutonomous=config.autonomous;updateMotionControls();
  resetMotionFrequencyInput(config.frequency_hz);
  try{
    const result=await api('/gcs/api/motion',{action:'start',config,boot_id:state.motion.boot_id,mapping_confirmed:$('motion-map-confirm').checked,attitude_confirmed:$('motion-attitude-confirm').checked,autonomous_confirmed:$('motion-autonomous-confirm').checked});
    if(epoch!==motionGeneration||page!=='motion'||(document.hidden&&!config.autonomous)){await api('/gcs/api/motion',{action:'stop'});return;}
    motionOwner={boot_id:result.boot_id,session_id:result.session_id,autonomous:config.autonomous};state.motion={...result,fresh:true};
    setText('motion-message',config.autonomous?`入水自稳已启动，目标横滚 ${config.target_roll_deg}° / 俯仰 ${config.target_pitch_deg}°；${config.duration_s} 秒到时停止。`:'主板已接受；本页保持可见以续租。');
    if(config.autonomous)return;
    const heartbeat=async()=>{
      if(!motionOwner||epoch!==motionGeneration)return;
      try{const r=await api('/gcs/api/motion',{action:'heartbeat',...motionOwner});if(epoch!==motionGeneration)return;state.motion={...r,fresh:true,receive_age_ms:0};updateMotionLive();if(r.active)motionHeartbeatTimer=setTimeout(heartbeat,180);else motionOwner=null;}
      catch(e){if(epoch===motionGeneration){toast('运动续租中断：'+e.message,true);await stopMotion(true);}}
    };
    motionHeartbeatTimer=setTimeout(heartbeat,100);
  }catch(e){await stopMotion(true);throw e;}finally{motionStarting=false;motionStartingAutonomous=false;updateMotionControls();}
}
function cancelMotionLease(){motionGeneration++;clearTimeout(motionHeartbeatTimer);motionOwner=null;stopMotionPreview();}
async function stopMotion(send=false){
  const owned=!!motionOwner,independent=motionOwner?.autonomous||state?.motion?.config?.autonomous;cancelMotionLease();
  if(state?.source==='live'&&(send||owned))try{const r=await api('/gcs/api/motion',{action:'stop'});state.motion={...r,fresh:true};setText('motion-message','发生器与全部 PWM 停止已确认。');}catch(e){setText('motion-message',independent?'停止应答未确认；入水自稳可能继续，到原定时限或保护触发才停。':'停止应答未确认；不再续租，主控 800 ms 到期停发。');throw e;}
  updateMotionLive();
}
function stopMotionPreview(){clearInterval(motionPreviewTimer);motionPreviewTimer=null;motionPreview=null;if($('preview-angles'))$('preview-angles').hidden=true;}
async function startMotionPreview(){
  const c=captureMotion();await api('/gcs/api/motion/save',c);stopMotionPreview();motionPreview=MotionMath.begin(c);
  resetMotionFrequencyInput(c.frequency_hz);updateMotionFrequency();
  setText('motion-mode-tag','离线预演');setText('motion-message','预演中；频率只影响本页模型。');
  $('preview-angles').hidden=false;$('motion-view').classList.remove('motion-stale');$('motion-source').className='motion-source preview';setText('motion-source','离线动作预演 · 合成输入');
  motionPreviewTimer=setInterval(()=>{
    if(!motionPreview||page!=='motion'){stopMotionPreview();return;}
    const rpy=[0,1,2].map(i=>Number($('preview-angle-'+i).value));MotionMath.advance(motionPreview,.02,rpy);
    // Render at 25 Hz, integrate the same 50 Hz generator used by the board.
    if(Math.round(motionPreview.time*50)%2===0){motionScene(motionViewer,rpy,motionPreview.output_us,c);drawMotionValues(rpy,motionPreview.output_us,c,true);updateMotionFrequency();setText('motion-state',`预演 ${fmt(motionPreview.time,1)} / ${c.duration_s} s · ${motionPreview.saturated?'输出受限':'包络内'} · 未连接硬件输出`);$('motion-progress').value=motionPreview.time/c.duration_s;}
    if(motionPreview.time>=c.duration_s){stopMotionPreview();updateMotionLive();}
  },20);updateMotionControls();
}
function leaveMotionPage(){
  if(motionOwner?.autonomous&&!motionStarting){cancelMotionLease();return Promise.resolve();}
  return stopMotion();
}
window.addEventListener('pagehide',()=>{const active=(motionOwner&&!motionOwner.autonomous)||(motionStarting&&!motionStartingAutonomous);cancelMotionLease();if(active)navigator.sendBeacon('/gcs/api/motion',new Blob([JSON.stringify({action:'stop'})],{type:'application/json'}));});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&((motionOwner&&!motionOwner.autonomous)||(motionStarting&&!motionStartingAutonomous)))stopMotion(true).catch(e=>toast(e.message,true));if(document.hidden)stopMotionPreview();});
window.motionPage=motionPage;window.updateMotionLive=updateMotionLive;window.stopMotion=stopMotion;window.cancelMotionLease=cancelMotionLease;

window.updateMotionControls=updateMotionControls;
window.leaveMotionPage=leaveMotionPage;
