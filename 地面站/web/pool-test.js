/* The pool test uses the production monitor and recorder; rendering never sends motion. */
let poolTestTimer=null,poolTestStatus=null,poolSampleStatus=null,poolLastActive=null,poolPending=false,poolQuery=0;
function mountPoolTest(){
  clearTimeout(poolTestTimer);poolTestStatus=poolSampleStatus=poolLastActive=null;
  const host=document.createElement('section');host.id='pool-test';host.className='panel';host.style.marginBottom='22px';
  host.innerHTML=`<div class="panel-header"><div><h2 class="panel-title">水池垂向试验 · 两长边六灯</h2><p class="panel-subtitle">俯视逆时针：近壁 1、2、3，远壁 5、6、7；池底 Z=0，高灯 90 cm，低灯 60 cm。</p></div><a class="button" href="#layout">查看灯位</a></div>
  <div class="panel-body"><div class="page-actions"><label>灯头距内壁 / cm<input id="pool-wall-cm" type="number" min="0" max="114.9" step=".1" value="0" style="width:85px"></label><button class="button" id="pool-apply">载入六灯布置草案</button><a class="button" href="#beacons">连接与控灯</a><a class="button" href="#calibrate">初态与光学眼标定</a><a class="button" href="#monitor">双眼详细监测</a><a class="button" href="#diagnostics">原始四路ADC</a></div>
  <h3>板载标定采样</h3>
  <div class="page-actions"><button id="sample-start" class="button primary" disabled>联动六灯并开始板载采样</button><button id="sample-probe" class="button" disabled>六灯试码 10 秒</button><button id="sample-cancel" class="button" disabled>取消采样并关灯</button><button id="sample-off" class="button" disabled>只关信标</button><button id="sample-export" class="button" disabled>取回板上记录</button><button id="sample-release" class="button" disabled>释放板上记录</button></div>
  <p id="sample-state" class="notice" role="status">读取主板…</p><p id="sample-storage" class="tiny muted"></p><p id="sample-r8" class="tiny muted"></p><p id="sample-job" class="tiny muted"></p><p id="sample-journal" class="tiny muted"></p>
  <div class="table-wrap"><table class="data-table"><thead><tr><th>信标</th><th>计划</th><th>R8 输出回读</th><th>眼 0x44</th><th>眼 0x45</th><th>X / m</th><th>Y / m</th><th>离底 Z / m</th><th>辨认</th></tr></thead><tbody id="pool-lamps"></tbody></table></div>
  <p id="pool-state" class="notice">正在读取灯位…</p><h3>电脑在线联合录制</h3><div class="page-actions"><button id="pool-record-start" class="button" disabled>开始电脑录制</button><button id="pool-record-stop" class="button" disabled>停止并保存</button><a class="button" href="/api/fusion/export">下载电脑记录</a><a class="button" href="#fusion">打开融合状态</a><span id="pool-record-state"></span></div>
  <h3>展腕垂向 PID</h3>
  <div class="page-actions"><label>目标离底高度 Z / m<input id="hold-target" type="number" step=".01" placeholder="填写离底高度"></label>
  <label>配平 / Hz<input id="hold-trim" type="number" min=".65" max=".85" step=".01" value=".75"></label>
  <label>时长 / s<input id="hold-duration" type="number" min="5" max="60" value="15"></label></div>
  <details><summary>PID 增益</summary><div class="page-actions"><label>Kp / Hz·m⁻¹<input type="number" id="hold-kp" value=".60" min="0" max="2" step=".01"></label><label>Ki / Hz·(m·s)⁻¹<input type="number" id="hold-ki" value="0" min="0" max=".25" step=".01"></label><label>Kd / Hz·s·m⁻¹<input type="number" id="hold-kd" value=".20" min="0" max="1" step=".01"></label></div></details>
  <label style="display:flex;align-items:center;gap:8px;margin:12px 0"><input id="hold-confirm" style="width:auto;flex:none" type="checkbox">已逐灯核号、试验段完全浸没、展腕配平且升频上升，有系留可回收</label>
  <div class="page-actions"><button id="hold-shadow" class="button">只读观察</button><button id="hold-actuate" class="button" disabled>开始系留调频</button><button id="hold-stop" class="button" disabled>结束垂向试验</button><a class="button" href="#motion">手动发生器</a></div>
  <p id="hold-status" class="notice" role="status"></p><p id="hold-log" class="tiny muted"></p>
  <div id="pool-eyes" class="settings-grid" style="margin-top:18px"></div><p id="pool-ready" class="tiny muted"></p></div>`;
  document.querySelector('.page-heading').after(host);
  for(const action of ['start','probe','cancel','export','release','off']){
    $('sample-'+action).onclick=()=>poolSampleAction(action);
  }
  $('pool-lamps').onclick=e=>{const b=e.target.closest('button[data-lamp]');if(b&&!b.disabled)poolSampleAction('identify',Number(b.dataset.lamp));};
  $('pool-apply').onclick=()=>task($('pool-apply'),async()=>{const cm=$('pool-wall-cm').valueAsNumber;if(!Number.isFinite(cm))throw Error('请填写灯头距内壁');const s=await api('/gcs/api/pool-test/apply',{wall_offset_m:cm/100});drawPoolTest(s);toast('六灯草案已载入，几何和初态须重新确认；未下发灯光');});
  const startHold=async delivery=>{
    const read=id=>{const n=$('hold-'+id).valueAsNumber;if(!Number.isFinite(n))throw Error('请填写目标离底高度及试验参数');return n;};
    const m=poolTestStatus?.motion||{};
    await api('/gcs/api/pool-hold',{action:'start',delivery,z_reference:'pool_floor_z_up',target_z_m:read('target'),trim_hz:read('trim'),duration_s:read('duration'),kp:read('kp'),ki:read('ki'),kd:read('kd'),confirm_tether_trim:$('hold-confirm').checked,boot_id:m.boot_id,session_id:m.session_id,parameter_revision:m.parameter_revision});
    $('hold-confirm').checked=false;await refreshPoolTest();
  };
  $('hold-shadow').onclick=()=>task($('hold-shadow'),()=>startHold('shadow'));
  $('hold-actuate').onclick=()=>task($('hold-actuate'),()=>startHold('actuate'));
  $('hold-stop').onclick=()=>task($('hold-stop'),async()=>{await api('/gcs/api/pool-hold',{action:'stop'});await refreshPoolTest();});
  $('hold-confirm').onchange=()=>{if(poolTestStatus)drawPoolTest(poolTestStatus);};
  $('pool-record-start').onclick=()=>task($('pool-record-start'),async()=>{await api('/api/fusion/record/start',{});await refreshPoolTest();});
  $('pool-record-stop').onclick=()=>task($('pool-record-stop'),async()=>{await api('/api/fusion/record/stop',{});await refreshPoolTest();});
  refreshPoolTest();
}
function drawPoolTest(s,sample=poolSampleStatus){
  if(!$('pool-lamps'))return;poolTestStatus=s;
  [$('hold-target').min,$('hold-target').max]=s.test_z_range_m;
  drawPoolSample(s,sample||{});
  const opts=s.fusion_options;
  setText('pool-state',`${s.applied?'六灯工程':'下表为当前工程，尚非本轮六灯布置'} · ${opts.attitude_mode==='joint'?'光惯联合姿态':'IMU相对姿态'} · 幅度 ≥${fmt(opts.minimum_amplitude_mv,2)} mV / SNR ≥${fmt(opts.minimum_amplitude_snr,1)} / 方向偏差 ≤${fmt(opts.maximum_bearing_residual_deg,0)}°。载频以逐路回读为准。`);
  const h=s.hold,m=s.motion,row=h.last||{},can=s.applied&&s.formal_ready&&s.active&&!h.active;
  $('hold-shadow').disabled=!can;$('hold-stop').disabled=!h.active;
  $('hold-actuate').disabled=!(can&&s.recording&&m.fresh&&m.active&&m.pool_frequency_available&&!m.pool_sample_ms&&$('hold-confirm').checked);
  const phases={idle:'待机',acquiring:'等待独立光学窗',shadow:'只读观察',regulating:'系留调频',ended:'试验结束'};
  const metric=(v,u)=>Number.isFinite(v)?fmt(v,3)+' '+u:'—';
  setText('hold-status',`${phases[h.phase]||h.phase} · 末次有效离底高度 ${metric(row.z_m,'m')} · 离底目标 ${metric(row.target_z_m,'m')} · 高度误差 ${metric(row.error_m,'m')} · 高度标准差 ${metric(row.sigma_z_m,'m')} · 拍频建议 ${metric(row.hz,'Hz')} · 板端确认 ${h.applied||0} 次 · ${h.reason||''}`);
  setText('hold-log',(h.log?'试验记录：'+h.log+'。':'')+'结束调频不停止原手动拍动；停 PWM 使用总停止。');
  $('pool-record-start').disabled=s.recording||s.active||!s.imu_ready||!Number.isFinite(s.imu_age_s)||s.imu_age_s>.5;
  $('pool-record-stop').disabled=!s.recording;
  setText('pool-record-state',s.recording?`正在录制 ${fmt(s.record_elapsed_s,0)} s`:'等待连接主板；标定未完成也可采集原始数据');
  const reason={not_connected:'未连接',waiting:'等待窗口',warming_up:'窗口未满',stale:'数据过期',sample_rate_low:'眼板采样率不足',sample_gap:'采样断档',not_detected:'未检出',signal_weak:'低于幅度门限',snr_low:'信噪比不足',uncalibrated_direction:'名义方向参考，待标定',ok:'方向可用',outside_calibration_domain:'超出标定范围',center_ambiguous:'中心方向未标定',saturated:'饱和',noise_high:'解调噪声偏高'};
  $('pool-eyes').innerHTML=s.eyes.map(e=>`<section class="panel"><div class="panel-header"><h3>${esc(e.label)} · ${e.address}</h3><span class="tag ${e.fresh?'green':''}">${e.fresh?'有新鲜解调':'等待光学眼'}</span></div><div class="table-wrap"><table class="data-table"><thead><tr><th>ID</th><th>A/B/C/D幅值 / mV</th><th>SNR</th><th>方向参考 θx/θy</th><th>状态</th></tr></thead><tbody>${e.rows.map(r=>`<tr><td>${esc(r.label)}</td><td>${r.amplitude_abcd_mv?r.amplitude_abcd_mv.map(x=>fmt(x,2)).join(' / '):'—'}</td><td>${Number.isFinite(r.snr)?fmt(r.snr,1):'—'}</td><td>${r.direction_reference_deg?r.direction_reference_deg.map(x=>fmt(x,1)+'°').join(' / '):'—'}</td><td>${esc(reason[r.reason]||r.reason||'等待')}</td></tr>`).join('')}</tbody></table></div></section>`).join('');
  setText('pool-ready',s.formal_ready?'正式标定配置齐全；在融合页确认实物初态后启动。':`当前可监测光学眼、识别灯ID并录制；正式定位待完善：${s.missing.join('；')}。未标定的方向参考不作为可信XYZ输出。`);
}
const sampleNames={idle:'待机',countdown:'倒计时 · 黄常亮',starting:'记录窗口已开始，等待首帧 · 绿常亮',recording:'传感器正在采样 · 绿常亮',diagnostic:'异常，仍在记录 · 紫常亮',complete:'板载记录完成 · 白常亮',cancelled:'已取消 · 蓝常亮',failed:'失败，记录已冻结 · 红常亮'};
const sampleLive=['countdown','starting','recording','diagnostic'];
function drawPoolSample(s,p){
  const b=p.beacon||{},r=b.readback||{},live=sampleLive.includes(p.state),frozen=['complete','cancelled','failed'].includes(p.state);
  if(p.available)poolLastActive=live?{device_id:p.device_id,boot_id:p.boot_id,session_id:p.session_id}:null;
  const on=b.connected,off=on&&r.mode==='off',job=p.job||{},working=job.state==='running';
  $('sample-start').disabled=poolPending||!p.available||p.state!=='idle'||p.beacon_receipt_version!==1||!off||r.timing_fault!==false||!s.applied||working;
  $('sample-probe').disabled=poolPending||live||!off||r.timing_fault!==false||!s.applied;
  $('sample-cancel').disabled=poolPending||!(live||(!p.available&&poolLastActive));
  $('sample-off').disabled=poolPending||!b.device_id||off;
  $('sample-export').disabled=poolPending||!frozen||working;
  const archived=job.state==='done'&&job.raw_verified&&['device_id','boot_id','session_id'].every(k=>job[k]===p[k]);
  $('sample-release').disabled=poolPending||!frozen||working||!archived;
  const left=(p.remaining_ms>0?` · 剩余 ${Math.ceil(p.remaining_ms/1000)} s`:'');
  const first=p.first_fault?` · 首故障 ${['IMU','0x44','0x45'][p.fault_source]} ${p.first_fault}（相对窗口 ${fmt((p.fault_us-p.begin_us)/1e6,2)} s）`:'';
  setText('sample-state',p.available?`主板 #${p.session_id} · ${p.sample_led_policy_version>=3?(sampleNames[p.state]||p.state):(sampleNames[p.state]||p.state).split(' · ')[0]+' · 旧版灯语'}${left} · IMU ${p.imu_count} / 眼 0x44 ${p.eye0_count} / 眼 0x45 ${p.eye1_count}${p.state==='failed'?' · '+p.reason:''}${first}${p.beacon_receipt_version!==1?' · 当前固件不支持六灯联动':''}`:(p.reason||'未连接主板')+'；离线时以机器人大灯为准');
  const dropped=(p.streams||[]).filter(x=>x.dropped_full).map(x=>x.source+' '+x.dropped_full).join('，');
  setText('sample-storage',Number.isFinite(p.arena_bytes)?`板载 PSRAM ${fmt(p.arena_bytes/1048576,2)} MiB · IMU 上限 ${p.imu_capacity} 条 · 两眼合计上限 ${p.eye_capacity_shared} 帧${dropped?' · 容量不足丢帧 '+dropped:''}`:'');
  const j=p.journal||{};
  const commits=p.armed_commit?`启动 ${p.armed_commit} · 终态 ${p.terminal_commit}`:'';
  setText('sample-journal',[commits?'板载 Flash：'+commits:'',j.interrupted?'上次启动有记录但未找到对应终态，不能恢复整轮原始数据':'',j.error||j.file||''].filter(Boolean).join(' · '));
  const mode={off:'关灯',identify:'单灯辨认',modulation:'按频率编码'};
  const broken=live&&on&&(r.mode!=='modulation'||p.beacon_device_id!==b.device_id||p.beacon_command_id!==r.applied_command_id);
  setText('sample-r8',`R8 ${b.device_id||'未连接'} · ${on?(mode[r.mode]||'未知')+' · 应用号 '+r.applied_command_id+(r.mode!=='off'?' · 剩余 '+Math.ceil((r.mode==='identify'?r.identify_remaining_ms:r.lease_remaining_ms)/1000)+' s':''):'无新鲜回读'}${r.timing_fault&&on?' · 定时故障':''}${p.beacon_command_id?' · 本轮绑定 '+p.beacon_device_id+' #'+p.beacon_command_id:''}${broken?' · 本轮编码已中断或被更改；主板仍可记录原始数据':''}`);
  const counts=(job.detected_windows_by_lamp||[]).map((eye,i)=>`0x4${i+4}：${Object.entries(eye).map(([id,n])=>`H${id}=${n}`).join(' ')}`).join('；');
  const invalid=(job.invalid_windows||[]).flatMap((eye,i)=>Object.entries(eye).map(([why,n])=>`0x4${i+4} ${why}×${n}`)).join('；');
  const jobText=working?`${job.stage_label||'下载原始数据'}${job.stage==='download'?` ${job.progress}% · ${job.download_kib_s??0} KiB/s`:''}`:job.state==='done'?`会话 #${job.session_id} 原始数据已校验：${job.file}${job.diagnostic_reason?'；诊断记录 '+job.diagnostic_reason:counts?'；实际检出窗口 '+counts:''}${invalid?'；无效窗 '+invalid:''}`:job.reason||'';
  setText('sample-job',[jobText,job.log_status||''].filter(Boolean).join(' · '));
  $('pool-lamps').innerHTML=s.beacons.map(lamp=>{
    const c=on&&(b.channels||[]).find(v=>v.channel===lamp.channel),output=!c?'未知':!c.enabled?'关':r.mode==='identify'?'辨认':fmt(c.frequency_hz,2)+' Hz';
    const eyes=['0x44','0x45'].map(addr=>{const eye=s.eyes.find(e=>e.address===addr),row=eye?.rows.find(v=>v.id===lamp.id);return '<td>'+(on&&r.mode==='identify'?'辨认模式':!eye?.fresh||!row?.carrier_checked?'无有效窗':row.detected?'已检出':'未检出')+'</td>';}).join('');
    return `<tr><td>${esc(lamp.label)}</td><td>${fmt(lamp.frequency_hz,2)} Hz</td><td>${output}</td>${eyes}${lamp.position_m.map(x=>`<td>${Number.isFinite(x)?fmt(x,2):'待填'}</td>`).join('')}<td><button class="button" data-lamp="${Number(lamp.channel)}" title="辨认 H${Number(lamp.channel)}，单灯 5 秒" aria-label="辨认 H${Number(lamp.channel)}，单灯 5 秒" ${!s.applied||!off||live||poolPending?'disabled':''}>${icon('eye')}</button></td></tr>`;
  }).join('');
}
async function poolSampleAction(action,channel){
  if(poolPending||!poolTestStatus)return;
  const p=poolSampleStatus||{},key=(action==='cancel'&&!p.available?poolLastActive:p)||{};
  if(action==='release'&&!window.confirm('已取回原始数据。确认释放主板内存中的这一轮？'))return;
  if(action==='off'&&(!p.available||sampleLive.includes(p.state))&&!window.confirm('只关闭信标，不取消主板采样；后续数据可能没有光学信号。确认关灯？'))return;
  poolPending=true;++poolQuery;drawPoolSample(poolTestStatus,p);
  try{
    await api('/gcs/api/pool-sample',{action,channel,device_id:key.device_id,boot_id:key.boot_id,session_id:key.session_id,beacon_device_id:p.beacon?.device_id,confirm_release:action==='release'});
  }catch(e){toast(e.message,true);}
  finally{poolPending=false;await refreshPoolTest();}
}
async function refreshPoolTest(){
  clearTimeout(poolTestTimer);if(page!=='engineering'||!$('pool-test'))return;
  const generation=++poolQuery;
  try{const [s,p]=await Promise.all([api('/gcs/api/pool-test'),api('/gcs/api/pool-sample')]);if(page==='engineering'&&generation===poolQuery){poolSampleStatus=p;drawPoolTest(s,p);}}
  catch(e){if(generation===poolQuery&&$('pool-test')){setText('pool-state',e.message);poolSampleStatus={reason:e.message};if(poolTestStatus)drawPoolSample(poolTestStatus,poolSampleStatus);}}
  finally{if(generation===poolQuery&&page==='engineering'&&$('pool-test'))poolTestTimer=setTimeout(refreshPoolTest,1000);}
}
