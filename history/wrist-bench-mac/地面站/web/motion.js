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
const motionTargets=[['target_roll_deg','目标横滚 / °',null,null,'any'],['target_pitch_deg','目标俯仰 / °',null,null,'any']];
const motionFields=[['frequency_hz','拍动频率 / Hz',0,null,'any'],['amplitude_us','共同拍幅 / μs',null,null,'any'],['twist_us','转盘幅值 / μs',null,null,'any'],['bias_us','推进偏置 / μs',null,null,'any'],['yaw_rate_dps','目标转速 / °/s',null,null,'any']];
const motionAdvanced=[['kp_roll','横滚 P / μs/°',null,null,'any'],['kd_roll','横滚 D',null,null,'any'],['kp_pitch','俯仰 P / μs/°',null,null,'any'],['kd_pitch','俯仰 D',null,null,'any'],['kp_yaw','航向 P / μs/°',null,null,'any'],['kz_position','竖直位移 P / μs/m',null,null,'any'],['kz_velocity','竖直速度 D / μs/(m/s)',null,null,'any'],['kz_accel','竖直加速度 / μs/(m/s²)',null,null,'any'],['kd_yaw','偏航 D',null,null,'any']];
function motionInputs(rows){return rows.map(([key,label,min,max,step])=>`<label>${label}<input name="${key}" type="number" ${min===null?'':'min="'+min+'"'} ${max===null?'':'max="'+max+'"'} step="${step}" value="${motionDraft[key]}" required></label>`).join('');}
function captureMotion(){
  const form=$('motion-form');if(!form)return structuredClone(motionDraft);
  if(!form.reportValidity())throw Error('请检查运动参数范围');
  const c=structuredClone(motionDraft);for(const [key] of [...motionFields,...motionAdvanced,...motionTargets])c[key]=Number(form.elements[key].value);
  c.stabilize=form.elements.stabilize.checked;
  c.inertial_assist=form.elements.inertial_assist.checked;
  if(c.inertial_assist&&!c.stabilize)throw Error('惯性稳态辅助需要同时启用姿态自稳');
  c.autonomous=false;for(const key of ['duration_s','ramp_s','slew_us_s','frequency_slew_hz_s'])c[key]=0;
  if(c.autonomous&&!c.stabilize)throw Error('入水限时自稳需要开启姿态控制');
  for(let i=0;i<4;i++){c.channel[i]=Number(form.elements['channel'+i].value);c.direction[i]=Number(form.elements['direction'+i].value);}
  for(let i=0;i<5;i++)c.center_us[i]=Number(form.elements['center'+i].value);
  if(new Set(c.channel).size!==4)throw Error('四个鳍轴不能重复使用同一通道');motionDraft=c;return c;
}
async function motionPage(){
  const generation=++motionGeneration;
  try {const saved=await api('/gcs/api/motion');if(page!=='motion'||generation!==motionGeneration)return;motionDraft=saved.draft;}catch(e){toast(e.message,true);}
  if(page!=='motion')return;
  $('main').innerHTML=heading('运动试验','横列双旋翼式分配 · 连续变频双鳍发生器 · 实时姿态与关节显示',button('motion-record','开始记录','folder')+`<a href="#servos" class="button">舵机参数</a>`,'ROBOT / MOTION')+
    `<div class="motion-steps"><span>① 核对通道与方向</span><span>② 预演动作</span><span>③ 小幅试验与记录</span></div><div class="motion-grid"><section class="panel motion-view" id="motion-view"><div class="panel-header motion-topline"><h2 class="panel-title">实时机体与鳍片</h2><span id="motion-source" class="motion-source">等待设备数据</span></div><div class="cad-stage"><canvas id="motion-cad" aria-label="实时姿态与舵机指令三维模型"></canvas><div class="cad-message">加载本地装配模型…</div></div><div class="motion-rpy">${['ROLL','PITCH','YAW'].map((v,i)=>`<div><span>${v}${i===2?' · 相对航向':''}</span><b id="motion-rpy-${i}">—</b></div>`).join('')}</div><div id="motion-state" class="motion-state">主板未连接</div><div class="panel-body"><div class="page-actions">${button('motion-preview','离线动作预演','play')}${button('motion-preview-stop','结束预演')}${button('motion-view-reset','复位视角')}</div><div id="preview-angles" hidden><p class="motion-note">手动改变预演机体姿态，观察姿态辅助修正。这里只演示控制指令与运动学，不求解水动力。</p><div class="preview-attitude">${['Roll','Pitch','Yaw'].map((n,i)=>`<label>${n} / °<input id="preview-angle-${i}" type="number" step="any" value="0"></label>`).join('')}</div></div><p class="motion-note">机体跟随 IMU 姿态；Yaw 为本次上电的相对航向，没有绝对航向参考。姿态短暂延迟时最多保留 1 秒显示，失效后暂停。鳍片与绞盘显示 PWM 换算的指令角度，Roll ±90°；Flap 默认 ±60°（总行程可调）；零点包含中位偏移，统一使用动作页对称 PWM 标定。实际角度反馈未接入，腕膜变形未建模。</p></div></section>
    <section class="panel motion-controls"><div class="panel-header"><h2 class="panel-title">发生器与姿态辅助</h2><span id="motion-mode-tag" class="tag">待机</span></div><form id="motion-form" class="panel-body"><label class="motion-check" hidden><input name="autonomous" type="checkbox" ${motionDraft.autonomous?'checked':''}>入水限时自稳：失联后继续，到时停止</label><p class="motion-note">横滚 / 俯仰目标默认 0° / 0°；启动时记住相对航向，目标转速为 0 时保持朝向。惯性辅助使用 1 秒窗口，尽量抑制升沉；不等于长期定深或定点。启动后持续运行，手动停止；无需续约，切换页面或断网不会停止。</p><div class="field-grid">${motionInputs(motionTargets)}</div><label class="motion-check"><input name="stabilize" type="checkbox" ${motionDraft.stabilize?'checked':''}>启用姿态自稳：保持横滚 / 俯仰与相对航向</label><label class="motion-check"><input name="inertial_assist" type="checkbox" ${motionDraft.inertial_assist?'checked':''}>启用短时惯性稳态辅助：1 秒竖直加速度窗口 + 惯导速度 / 位移反馈</label><p class="motion-note">开始时应保持静止，启动位置作为相对零点、初速度假定为零；不在水中自动做零速修正。前三项竖直增益是待实测初值，正值假设增大拍幅可增加向上作用力。数据中断后辅助失效，需手动停止再开始；姿态自稳和拍动沿用原模式继续。</p><p id="motion-inertial-state" class="motion-note">等待惯性状态</p><div class="field-grid">${motionInputs(motionFields)}</div><p class="motion-note">双正弦拍动：Flap 与转盘相差四分之一周期，连续衔接。共同拍幅作为升力基底；共同转盘偏置调推进方向；左右差动修正姿态和转向。调试幅频和时长限制已取消；仅保留 PWM 硬件有效范围 0～4096 μs、电流保护默认关闭（电流继续显示，可在舵机页开启）；电压不触发停机。</p><section class="motion-frequency" aria-label="运行中变频"><h3>运行中变频</h3><div class="motion-frequency-values"><div><span>发生器当前</span><strong id="motion-frequency-current">—</strong></div><div><span>已接受目标</span><strong id="motion-frequency-confirmed">—</strong></div><div><span>变化上限</span><strong id="motion-frequency-rate">—</strong></div></div><div class="motion-frequency-input"><label>目标拍动频率 / Hz<input id="motion-frequency-target" data-motion-frequency type="number" min="0" step="any" value="${motionDraft.frequency_hz}" required disabled></label>${button('motion-frequency-apply','应用目标频率')}</div><input id="motion-frequency-slider" data-motion-frequency type="hidden" aria-label="目标拍动频率" value="${motionDraft.frequency_hz}" disabled><p id="motion-frequency-note" class="motion-note"></p></section><details open><summary>通道、方向与控制增益</summary><div class="page-actions">${button('motion-map-names','按保存的名称匹配通道')}</div><div class="field-grid" style="margin-top:14px">${motionInputs(motionAdvanced)}</div><p class="motion-note">IMU 安装方向使用主板内部配置，可在「连接与诊断」中写入。</p><div class="motion-map" style="margin-top:14px">${['A1 转盘','B1 拍动','A2 转盘','B2 拍动'].map((name,i)=>`<div><label>${name}<select name="channel${i}">${[0,1,2,3,4].map(n=>`<option value="${n}" ${n===motionDraft.channel[i]?'selected':''}>S${n} · ${esc(workspace?.servos?.channels?.[n]?.label||'')}</option>`).join('')}</select></label><label>方向<select name="direction${i}"><option value="1" ${motionDraft.direction[i]===1?'selected':''}>+1</option><option value="-1" ${motionDraft.direction[i]===-1?'selected':''}>−1</option></select></label></div>`).join('')}</div><div class="field-grid">${[0,1,2,3,4].map(i=>`<label>S${i} 中位 / μs<input name="center${i}" type="number" min="0" max="4096" step="1" value="${motionDraft.center_us[i]}" required></label>`).join('')}</div></details><label class="motion-check" hidden><input id="motion-map-confirm" type="checkbox">已现场核对四个鳍轴的通道、方向和中位；剩余通道保持设置中位</label><label class="motion-check" hidden><input id="motion-attitude-confirm" type="checkbox">已核对 IMU 安装方向及姿态修正方向（闭环必选）</label><label id="motion-autonomous-consent" class="motion-check" hidden><input id="motion-autonomous-confirm" type="checkbox">确认运行时长与修正方向；失联或关闭页面后仍自稳，水下无线停止可能无效，已安排可回收测试</label><div class="motion-actions">${button('motion-save','保存试验配置')}${button('motion-start','开始实机试验','play','primary')}${button('motion-stop','停止发生器与全部 PWM','stop','danger')}</div><progress hidden id="motion-progress" class="motion-progress" max="1" value="0"></progress><p id="motion-policy" class="motion-policy"></p><p id="motion-message" role="status" class="motion-note"></p></form></section></div>
    <section class="panel"><div class="panel-header"><h2 class="panel-title">五路输出与电流</h2><span class="tiny muted">实测角度：未提供 · 指令角度：名义换算</span></div><div class="table-wrap"><table class="data-table motion-table"><thead><tr><th>通道</th><th>职责</th><th>PWM 指令</th><th>指令角度 / °</th><th>实测角度</th><th>电流 / A</th></tr></thead><tbody id="motion-channel-table"></tbody></table></div></section>
    <section class="panel" style="margin-top:20px"><div class="panel-header"><h2 class="panel-title">灯光与电池</h2><span id="motion-battery-voltage" class="tiny muted">—</span></div><div class="panel-body motion-leds"><div class="motion-led"><strong><i id="motion-small-led"></i>小灯 · 电量</strong><p>≥4.0 V 绿；3.8～4.0 V 黄；≤3.8 V 红。Wi-Fi 已连接常亮，未连接以 1 Hz 闪烁。按较低电芯判断；低电压不触发停机。</p></div><div class="motion-led"><strong><i id="motion-large-led"></i>大灯 · 运动状态</strong><p id="motion-large-led-state" role="status">未读取大灯状态</p><div class="motion-led-legend">${movementLedLegend()}</div><p>0.7.3 灯语。绿灯表示自稳控制运行；是否已平衡要看实际姿态。黄快闪表示最近 1 秒出现输出受限。断网不改变主板本地灯语。</p></div></div></section>`;
  motionViewer=window.mountCad('motion-cad');if(motionViewer)motionViewer.focusRobot=true;
  $('motion-form').onsubmit=e=>e.preventDefault();
  $('motion-form').oninput=()=>updateMotionControls();
  $('motion-map-names').onclick=()=>task($('motion-map-names'),async()=>{
    const names=(workspace?.servos?.channels||[]).map(c=>String(c.label||'').trim().toLowerCase());
    const required=['l_roll','l_flap','r_roll','r_flap'];
    if(required.some(name=>names.filter(n=>n===name).length!==1))throw Error('需要唯一的 L_Roll、L_Flap、R_Roll、R_Flap 名称');
    const mapping=required.map(name=>names.indexOf(name));
    mapping.forEach((n,i)=>{$('motion-form').elements['channel'+i].value=n;});
    updateMotionControls();
    toast('已按名称匹配；请核对方向并保存试验配置');
  });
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
  const m=state?.motion||{},online=state?.source==='live'&&m.fresh&&m.ready;
  const usesS4=[0,1,2,3].some(i=>Number($('motion-form').elements['channel'+i].value)===4);
  const needHeading=$('motion-form').elements.stabilize.checked&&m.heading_hold_available!==true;
  const needInertial=$('motion-form').elements.inertial_assist.checked&&m.inertial_assist_available!==true;
  const needsUpdate=(usesS4&&m.five_channel_mapping_available!==true)||needHeading||needInertial;
  $('motion-start').disabled=!online||!m.unrestricted_motion_available||needsUpdate||m.active!==false||m.pwm_enabled!==false||motionStarting||!!motionPreview||!!state?.servo_group?.protection?.latched;
  $('motion-stop').disabled=state?.source!=='live'&&!motionPreview;
  $('motion-preview').disabled=motionStarting||m.active===true;
  $('motion-preview-stop').disabled=!motionPreview;
  const allowed=!!motionPreview||!!(online&&m.active&&m.variable_frequency_available);
  for(const e of $('motion-form').querySelectorAll('input,select'))e.disabled=e.hasAttribute('data-motion-frequency')?(!allowed||motionFrequencyPending):(motionStarting||m.active===true||!!motionPreview);
  $('motion-autonomous-consent').hidden=true;
  setText('motion-start','开始实机运动');
  setText('motion-policy',needsUpdate?'所选功能需要主板固件支持：航向保持 / 惯性辅助为 0.7.16，S4 鳍轴为 0.7.9。':'手动结束 · 无需续约 · 无运行时限；切换页面、关闭窗口或断网后主板继续运行。电流保护是否开启及各路门限以舵机页实时回读为准。');
  $('motion-frequency-apply').disabled=!allowed||motionFrequencyPending;
  $('motion-save').disabled=motionStarting||m.active===true||!!motionPreview;
  setText('motion-frequency-note','频率输入无调试上限；输入大于 0 的频率后点击应用。改变目标不重置相位。');
  setText('motion-record',state?.recording?.active?'结束记录':'开始记录');
}
function drawMotionValues(rpy,pulses,config,isPreview=false){
  ['0','1','2'].forEach((i)=>setText('motion-rpy-'+i,Number.isFinite(rpy?.[i])?fmt(rpy[i],1)+'°':'—'));
  const role=['A1 转盘','B1 拍动','A2 转盘','B2 拍动'];
  if($('motion-channel-table'))$('motion-channel-table').innerHTML=Array.from({length:5},(_,i)=>{
    const logical=config.channel.indexOf(i),angle=Number.isFinite(pulses?.[i])?MotionMath.angles(pulses,config)[logical<0?'W':['A1','B1','A2','B2'][logical]]:null;
    return `<tr><td>S${i}</td><td>${esc(workspace?.servos?.channels?.[i]?.label||'')} · ${logical<0?'剩余通道':role[logical]}</td><td>${Number.isFinite(pulses?.[i])?fmt(pulses[i],0)+' μs':'—'}</td><td>${fmt(angle,2)}</td><td>未提供</td><td>${isPreview?'—':fmt(state?.channels?.[i]?.current_a,3)}</td></tr>`;
  }).join('');
}
function updateMotionLive(){
  const m=state?.motion||{},fallback=m.protocol!=='dumbo_motion_v1'&&state?.source==='live'&&state?.telemetry?.imu_valid;
  const rpy=m.display_pose_valid?m.display_body_rpy_deg:m.fresh&&m.pose_valid?m.body_rpy_deg:fallback?state.telemetry.rpy:null;
  const pulses=m.fresh?m.pulse_us:null,config=m.config||motionDraft;
  if(page==='overview'){
    if(rpy)motionScene(window.overviewCad,rpy,pulses,config);
    if(window.overviewCad)window.overviewCad.canvas.style.opacity=rpy?'1':'.55';
    setText('scene-label',rpy?'IMU 姿态 · PWM 指令关节':'无新姿态 · 模型暂停');
  }
  if(page!=='motion'||!$('motion-source'))return;
  if(!motionPreview){
    if(rpy||pulses?.some(Number.isFinite))motionScene(motionViewer,rpy,pulses,config);
    $('motion-view').classList.toggle('motion-stale',!rpy&&!pulses?.some(Number.isFinite));
    $('motion-source').className='motion-source';setText('motion-source',rpy?'IMU 姿态 / 指令关节':'无新姿态 · 模型暂停');
    $('motion-source').title=rpy?`最近姿态 ${fmt(m.display_pose_age_ms??m.receive_age_ms,0)} ms 前；超过 1 秒暂停显示。`:'';
    drawMotionValues(rpy,pulses,config);
    const independent=motionOwner?.autonomous||config.autonomous;
    const message=!m.fresh?'运动状态未知 · 等待新数据；主板不会因断网自动停机':m.active?`手动结束模式 · 已运行 ${fmt((m.elapsed_ms||0)/1000,1)} s · ${m.saturated?'触及 PWM 硬件边界':'运行中'}`:`PWM ${m.pwm_enabled?'手动输出':'已停止'} · ${motionReason(m.reason)}`;
    const t=m.output_timing;
    setText('motion-state',message+(m.active&&t?.interval_count?` · 目标 ${fmt(t.target_period_ms??20,0)} ms，更新 ${fmt(t.interval_mean_ms,1)} ms，最大 ${fmt(t.interval_max_ms,0)} ms，错过 ${t.missed_deadlines} 次`:''));setText('motion-mode-tag',m.active?'运行中':'待机');
    $('motion-progress').value=0;
    setText('motion-inertial-state',!m.fresh?'无新数据，惯性状态未知':!config.inertial_assist?'惯性辅助未启用':!m.active?'惯性辅助待启动':!m.inertial_valid?'惯性辅助数据无效，拍动继续；请停止后重新开始':!m.inertial_window_ready?'正在积累 1 秒加速度窗口':`竖直均值 ${fmt(m.mean_az_mps2,3)} m/s² · 惯导速度 ${fmt(m.inertial_vz_mps,3)} m/s · 相对位移 ${fmt(m.inertial_z_m,3)} m · 拍幅修正 ${fmt(m.vertical_correction_us,1)} μs`);
    if(m.fresh&&m.heading_valid)setText('motion-mode-tag',`航向目标 ${fmt(m.target_yaw_deg,1)}° · 误差 ${fmt(m.yaw_error_deg,1)}°`);
  }
  const leds=state?.status_leds||{};for(const [id,rgb,ready] of [['motion-small-led',leds.onboard_rgb,leds.onboard_driver_ready],['motion-large-led',leds.external_rgb,leds.external_driver_ready]])if($(id))$(id).style.background=rgb&&ready!==false?`rgb(${rgb.map(v=>Math.min(255,v*2.5)).join(',')})`:'#425364';
  const ledState=motionLedStates[leds.state];
  setText('motion-large-led-state',leds.external_driver_ready===false?'大灯驱动异常，灯语未确认':ledState?`${ledState[0]} · ${leds.movement_policy_version>=2?ledState[1]:'旧版灯语，请升级至 0.7.3'}`:'未读取大灯状态');
  for(const row of document.querySelectorAll('[data-led-state]'))row.classList.toggle('active',leds.movement_policy_version>=2&&leds.external_driver_ready!==false&&row.dataset.ledState===leds.state);
  const g=state?.servo_group||{};setText('motion-battery-voltage',!state?.link?.connected?'供电电压未知':g.power_mode==='external_supply'?(g.supply_valid?`外接电源 ${fmt(g.pack_v,3)} V`:'外接电源采样无效'):g.battery_valid?`电芯 ${fmt(g.cell1_v,3)} / ${fmt(g.cell2_v,3)} V`:'电芯采样无效');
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
  setText('motion-frequency-rate',s?'即时应用':'—');
}
async function setMotionFrequency(){
  const input=$('motion-frequency-target');if(!input.reportValidity())throw Error('目标频率须为大于 0 的有限数值');
  const target=Number(input.value);
  if(motionPreview){if(!MotionMath.setFrequency(motionPreview,target))throw Error('目标频率无效');updateMotionFrequency();return;}
  const m=state?.motion,owner=motionOwner||(m?.active?{boot_id:m.boot_id,session_id:m.session_id}:null),epoch=motionGeneration;
  if(!owner||!m?.fresh||!m.active||!m.variable_frequency_available)throw Error('当前会话不可调频');
  motionFrequencyPending=true;updateMotionControls();
  try{
    const r=await api('/gcs/api/motion',{action:'set_frequency',...owner,frequency_hz:target});
    if(epoch!==motionGeneration)return;
    if(!r.accepted||r.boot_id!==owner.boot_id||r.session_id!==owner.session_id)throw Error('调频应答与运行会话不一致');
    if((r.server_ms||0)>=(state.motion.server_ms||0))state.motion={...r,fresh:true,receive_age_ms:0};
    setText('motion-message',`目标频率已接受：${fmt(target,2)} Hz；下一控制周期应用。`);updateMotionLive();
  }catch(e){if(epoch===motionGeneration)throw e;}
  finally{motionFrequencyPending=false;updateMotionControls();}
}
function motionReason(reason){return ({idle:'待机',running:'运行',motion_complete:'限时结束',motion_manual_stop:'手动停止',manual_stop:'手动停止',connection_timeout:'连接超时停止',motion_lease_expired:'续租超时停止',motion_imu_stale:'姿态数据无效，已停止',motion_tilt_limit:'倾角超过 35°，已停止',motion_timing_fault:'控制时序异常，已停止',motion_numeric_fault:'计算数值溢出，已停止',motion_driver_error:'PWM 驱动异常',ota:'升级已停止输出'}[reason]||reason||'等待状态');}
async function startMotion(){
  const config=captureMotion(),epoch=++motionGeneration;motionStarting=true;updateMotionControls();
  resetMotionFrequencyInput(config.frequency_hz);
  try{
    const r=await api('/gcs/api/motion',{action:'start',config,boot_id:state.motion.boot_id});
    if(epoch!==motionGeneration)return;
    motionOwner={boot_id:r.boot_id,session_id:r.session_id};state.motion={...r,fresh:true,receive_age_ms:0};
    setText('motion-message','运动已启动：无需续约、无自动结束时限；点击停止结束。');
  }finally{motionStarting=false;updateMotionControls();}
}
function cancelMotionLease(){motionGeneration++;clearTimeout(motionHeartbeatTimer);motionOwner=null;stopMotionPreview();}
async function stopMotion(send=false){
  const owned=!!motionOwner,independent=motionOwner?.autonomous||state?.motion?.config?.autonomous;cancelMotionLease();
  if(state?.source==='live'&&(send||owned))try{const r=await api('/gcs/api/motion',{action:'stop'});state.motion={...r,fresh:true};setText('motion-message','发生器与全部 PWM 停止已确认。');}catch(e){setText('motion-message','停止应答未确认，主板可能继续运行；恢复连接后再次停止。');throw e;}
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
    if(Math.round(motionPreview.time*50)%2===0){motionScene(motionViewer,rpy,motionPreview.output_us,c);drawMotionValues(rpy,motionPreview.output_us,c,true);updateMotionFrequency();setText('motion-state',`预演 ${fmt(motionPreview.time,1)} s · ${motionPreview.saturated?'输出受限':'包络内'} · 未连接硬件输出`);}
    if(c.duration_s>0&&motionPreview.time>=c.duration_s){stopMotionPreview();updateMotionLive();}
  },20);updateMotionControls();
}
function leaveMotionPage(){stopMotionPreview();return Promise.resolve();}
window.addEventListener('pagehide',()=>stopMotionPreview());
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopMotionPreview();});

window.motionPage=motionPage;window.updateMotionLive=updateMotionLive;window.stopMotion=stopMotion;window.cancelMotionLease=cancelMotionLease;

window.updateMotionControls=updateMotionControls;
window.leaveMotionPage=leaveMotionPage;
