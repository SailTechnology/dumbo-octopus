/* Current three-beacon test uses the same monitor and raw recorder as /fusion. */
let poolTestTimer=null,poolTestStatus=null;
function mountPoolTest(){
  clearTimeout(poolTestTimer);
  const host=document.createElement('section');host.id='pool-test';host.className='panel';host.style.marginBottom='22px';
  host.innerHTML=`<div class="panel-header"><div><h2 class="panel-title">本次实测 · 4.7 × 2.3 × 1.1 m 三灯水池</h2><p class="panel-subtitle">长边左端 X=0，朝右 +X；安装侧内壁 Y=0，朝池内 +Y；池底 Z=0。ID从右向左为1、2、3。</p></div><a class="button" href="#layout">查看灯位</a></div>
  <div class="panel-body"><div class="page-actions"><label>灯头距内壁 / cm<input id="pool-wall-cm" type="number" min="0" max="229" step=".1" value="0" style="width:85px"></label><button class="button" id="pool-apply">重新载入本次三灯布置</button><a class="button" href="#beacons">连接与控灯</a><a class="button" href="#calibrate">初态与光学眼标定</a><a class="button" href="#monitor">双眼详细监测</a><a class="button" href="#diagnostics">原始四路ADC</a></div>
  <div class="table-wrap"><table class="data-table"><thead><tr><th>信标</th><th>载频计划</th><th>X / m</th><th>Y / m</th><th>池底以上 / m</th><th>水面以下 / m</th></tr></thead><tbody id="pool-lamps"></tbody></table></div>
  <p id="pool-state" class="notice">正在读取三灯测试配置…</p><div class="page-actions"><button id="pool-record-start" class="button primary" disabled>开始ADC＋IMU联合录制</button><button id="pool-record-stop" class="button" disabled>停止并保存</button><a class="button" href="/api/fusion/export">下载本轮记录</a><a class="button" href="#fusion">打开融合状态</a><span id="pool-record-state"></span></div>
  <div id="pool-eyes" class="settings-grid" style="margin-top:18px"></div><p id="pool-ready" class="tiny muted"></p></div>`;
  document.querySelector('.page-heading').after(host);
  $('pool-apply').onclick=()=>task($('pool-apply'),async()=>{const cm=Number($('pool-wall-cm').value);const s=await api('/gcs/api/pool-test/apply',{wall_offset_m:cm/100});drawPoolTest(s);toast('已同步三灯坐标、载频和IMU相对姿态模式；灯光仍由控灯页启动');});
  $('pool-record-start').onclick=()=>task($('pool-record-start'),async()=>{await api('/api/fusion/record/start',{});await refreshPoolTest();});
  $('pool-record-stop').onclick=()=>task($('pool-record-stop'),async()=>{await api('/api/fusion/record/stop',{});await refreshPoolTest();});
  refreshPoolTest();
}
function drawPoolTest(s){
  if(!$('pool-lamps'))return;poolTestStatus=s;
  $('pool-lamps').innerHTML=s.beacons.map(b=>`<tr><td>${esc(b.label)}</td><td>${fmt(b.frequency_hz,0)} Hz</td>${b.position_m.map(x=>`<td>${Number.isFinite(x)?fmt(x,2):'待填'}</td>`).join('')}<td>${Number.isFinite(b.position_m[2])?fmt(s.profile.depth_m-b.position_m[2],2):'—'}</td></tr>`).join('');
  const opts=s.fusion_options;
  setText('pool-state',`${s.applied?'本次场地已载入':'尚未载入本次场地'} · IMU相对姿态 · 幅度 ≥${fmt(opts.minimum_amplitude_mv,2)} mV / SNR ≥${fmt(opts.minimum_amplitude_snr,1)} / 方向偏差 ≤${fmt(opts.maximum_bearing_residual_deg,0)}°。接收计划8/13/18Hz，实物载频须在控灯页下发并核对。`);
  $('pool-record-start').disabled=s.recording||s.active||!s.imu_ready||!Number.isFinite(s.imu_age_s)||s.imu_age_s>.5;
  $('pool-record-stop').disabled=!s.recording;
  setText('pool-record-state',s.recording?`正在录制 ${fmt(s.record_elapsed_s,0)} s`:'等待连接主板；标定未完成也可采集原始数据');
  const reason={not_connected:'未连接',waiting:'等待窗口',stale:'数据过期',not_detected:'未检出',signal_weak:'低于幅度门限',snr_low:'信噪比不足',uncalibrated_direction:'名义方向参考，待标定',ok:'方向可用',outside_calibration_domain:'超出标定范围',center_ambiguous:'中心方向未标定',saturated:'饱和',noise_high:'解调噪声偏高'};
  $('pool-eyes').innerHTML=s.eyes.map(e=>`<section class="panel"><div class="panel-header"><h3>${esc(e.label)} · ${e.address}</h3><span class="tag ${e.fresh?'green':''}">${e.fresh?'有新鲜解调':'等待光学眼'}</span></div><div class="table-wrap"><table class="data-table"><thead><tr><th>ID</th><th>A/B/C/D幅值 / mV</th><th>SNR</th><th>方向参考 θx/θy</th><th>状态</th></tr></thead><tbody>${e.rows.map(r=>`<tr><td>${esc(r.label)}</td><td>${r.amplitude_abcd_mv?r.amplitude_abcd_mv.map(x=>fmt(x,2)).join(' / '):'—'}</td><td>${Number.isFinite(r.snr)?fmt(r.snr,1):'—'}</td><td>${r.direction_reference_deg?r.direction_reference_deg.map(x=>fmt(x,1)+'°').join(' / '):'—'}</td><td>${esc(reason[r.reason]||r.reason||'等待')}</td></tr>`).join('')}</tbody></table></div></section>`).join('');
  setText('pool-ready',s.formal_ready?'正式标定配置齐全；在融合页确认实物初态后启动。':`当前可监测光学眼、识别灯ID并录制；正式定位待完善：${s.missing.join('；')}。未标定的方向参考不作为可信XYZ输出。`);
}
async function refreshPoolTest(){
  clearTimeout(poolTestTimer);if(page!=='engineering'||!$('pool-test'))return;
  try{const s=await api('/gcs/api/pool-test');if(page==='engineering')drawPoolTest(s);}
  catch(e){setText('pool-state',e.message);}
  finally{if(page==='engineering'&&$('pool-test'))poolTestTimer=setTimeout(refreshPoolTest,800);}
}
