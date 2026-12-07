(function(root){
  'use strict';
  const COLORS=['#287bd7','#e79a3c','#138c80','#9866c3','#c75c70','#7a963d','#4d91a4','#b67b44','#6979bb','#9b715d'],MODEL='nominal_air_equal_range';
  const REASONS={waiting:'等待灯光信号',warming_up:'正在积累识别窗口',stale:'采样已过期，等待新数据',offline:'主板暂时离线',saturated:'光照饱和，请减弱入射光',sample_gap:'采样有中断，等待连续数据',sequence_gap:'采样帧不连续',restarted:'主板已重启，重新积累数据',fit_failed:'暂时无法分离两种频率',decode_error:'识别数据异常',need_two_ids:'需要同时看到两盏灯',invalid_direction:'方向响应无效',center_ambiguous:'角度落在中心死区',outside_model:'角度超出名义模型范围',non_unique:'方向存在多个可能解',ill_conditioned:'角度响应不稳定',separation_too_small:'两灯方向太接近',near_field_outside_model:'距离过近，模型不适用',invalid_baseline:'灯间距参数无效',invalid_geometry:'几何参数无效',invalid_result:'暂无可靠几何解',unsupported_model:'位置模型不适用'};
  Object.assign(REASONS,{sample_rate_low:'采样率不足，无法可靠分离频率',metadata_stale:'灯光模式信息已过期，等待重新确认',unsupported_profile:'主板灯光频率配置不受支持',tracking_unavailable:'等待后端 Kalman；可手动选择原始输出',no_measurement:'等待新的光学测量',no_position:'当前没有有效几何位置',invalid_position:'几何位置无效',invalid_codes:'当前灯光识别无效',invalid_time:'测量时间无效',time_reversed:'测量时间已重置',time_gap:'测量有中断，重新初始化',innovation_outlier:'本次跳变被滤波器拒绝',innovation_rejected:'本次跳变被滤波器拒绝',outlier:'本次跳变被滤波器拒绝',outlier_rejected:'本次跳变被滤波器拒绝',outside_direction_range:'滤波方向超出可用范围',id_missing:'等待有效灯光 ID',eye_offline:'所选眼板未连接',calibration_required:'三灯实时跟踪已显示；可信 XYZ 等待双眼外参标定'});
  const finite=Number.isFinite,fmt=(v,d=1)=>finite(v)?v.toFixed(d):'—';
  const validVector=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(finite);
  const compact=n=>finite(n)?String(Number(n.toFixed(3))):'—';
  function decoderConfig(data){
    const config=data?.codes||{},ids=config.eyes?.find(eye=>eye?.ids?.length)?.ids||[];
    const configured=config.frequencies_hz;
    const frequencies=Array.isArray(configured)&&configured.length&&configured.every(value=>finite(value)&&value>0)?configured.slice():[0,1].map(index=>{const value=ids.find(id=>id.id===index+1)?.frequency_hz;return finite(value)&&value>0?value:[3,7][index];});
    return {frequencies,window:finite(config.window_s)&&config.window_s>0?config.window_s:4,interval:finite(config.update_interval_ms)&&config.update_interval_ms>0?config.update_interval_ms:500};
  }
  function selectEye(live,choice='auto'){
    if(choice===0||choice==='0')return 0;
    if(choice===1||choice==='1')return 1;
    const eyes=live?.eyes?.eyes||[],codes=live?.codes?.eyes||[];
    const fresh=index=>eyes[index]?.online&&eyes[index]?.fresh&&finite(codes[index]?.frame_age_ms)&&codes[index].frame_age_ms<1500;
    const index=eyes.findIndex((_,i)=>fresh(i));
    return index>=0?index:Math.max(0,eyes.findIndex(eye=>eye?.online));
  }
  function directionMarker(point,range){
    const magnitude=Math.max(Math.abs(point[0]),Math.abs(point[1])),scale=magnitude>range*.91?range*.91/magnitude:1;
    return {point:point.map(value=>value*scale),near:magnitude>range*.91,outside:magnitude>range};
  }
  function selectState(live,hostFresh=true,mode='raw',eyeChoice='auto'){
    const connected=Boolean(hostFresh&&live?.connected&&finite(live.age_ms)&&live.age_ms<2500);
    const eyeIndex=selectEye(live,eyeChoice),eye=live?.eyes?.eyes?.[eyeIndex],tracking=live?.tracking,rawCodes=live?.codes?.eyes?.[eyeIndex];
    const poolMode=live?.codes?.profile==='configured_beacons'||decoderConfig(live).frequencies.length!==2;
    const trackingAvailable=Boolean(eyeIndex===0&&!poolMode&&tracking?.codes&&tracking?.position);
    const codes=mode==='kalman'?(trackingAvailable?tracking.codes:null):rawCodes;
    const fresh=Boolean(connected&&eye?.online&&eye?.fresh&&finite(rawCodes?.frame_age_ms)&&rawCodes.frame_age_ms<1500&&finite(live.state_age_ms)&&live.state_age_ms<2500);
    const codeFresh=Boolean(fresh&&codes?.valid&&finite(codes.updated_age_ms)&&codes.updated_age_ms<1500&&finite(codes.frame_age_ms)&&codes.frame_age_ms<1500);
    const ids=decoderConfig(live).frequencies.map((_,i)=>codeFresh?(codes.ids||[]).find(item=>item.id===i+1)||null:null);
    // Aperture inversion: the illuminated sensor side is opposite the source.
    // Only flip the displayed trend signs here; this is not angular calibration.
    const directions=ids.map(id=>id?.present&&finite(id.u)&&finite(id.v)&&Math.abs(id.u)<=1.001&&Math.abs(id.v)<=1.001?[-id.u,-id.v]:null);
    const estimate=mode==='kalman'?tracking?.position:live?.position_estimate;
    let position=null,positionReason=estimate?.reason||'waiting';
    if(!fresh)positionReason=connected?'stale':'offline';
    else if(poolMode||eyeIndex!==0)positionReason='calibration_required';
    else if(mode==='kalman'&&!trackingAvailable)positionReason='tracking_unavailable';
    else if(!codeFresh||directions.some(p=>!p))positionReason=codes?.valid?'need_two_ids':codes?.reason||'waiting';
    else if(estimate?.valid){
      if(estimate.model!==MODEL)positionReason='unsupported_model';
      else if((estimate.eye??0)!==0||!validVector(estimate.xyz_mm,3)||estimate.xyz_mm[2]<=0||!finite(estimate.distance_mm)||estimate.distance_mm<=0||!finite(estimate.separation_deg)||estimate.separation_deg<=0||estimate.separation_deg>=180||!finite(estimate.baseline_mm)||estimate.baseline_mm<=0)positionReason='invalid_result';
      else{
        let lamps=null;
        // Filtered XYZ does not supply a filtered board orientation. Do not mix
        // it with the raw rays to fabricate two filtered LED positions.
        if(mode!=='kalman'&&Array.isArray(estimate.rays)&&estimate.rays.length===2&&estimate.rays.every(ray=>validVector(ray,3))){
          const length=estimate.distance_mm/Math.cos(estimate.separation_deg*Math.PI/360);
          if(finite(length)&&length>0)lamps=estimate.rays.map(ray=>ray.map(v=>v*length));
        }
        position={xyz:estimate.xyz_mm.slice(),lamps,distance:estimate.distance_mm};positionReason='ok';
      }
    }
    const oblique=Boolean(Array.isArray(estimate?.direction_diagnostics)&&estimate.direction_diagnostics.some(item=>finite(item.incidence_deg)&&item.incidence_deg>25));
    return {connected,fresh,codeFresh,eyeIndex,eye,codes,ids,directions,position,positionReason,oblique,trackingAvailable,tracking,mode,poolMode,
      signalReason:!connected?'offline':!eye?.online?'eye_offline':!fresh?'stale':mode==='kalman'&&!trackingAvailable?'tracking_unavailable':codes?.reason||'waiting'};
  }
  // Causal display-only filter. No values are fed back to the recorder or board.
  function filterVector(previous,value,time,mode){
    if(!value)return null;
    if(!previous||mode==='raw'||time<=previous.time||time-previous.time>1800)return {time,history:[value.slice(),value.slice(),value.slice()],value:value.slice()};
    const history=previous.history.slice(1).concat([value.slice()]);
    const alpha=1-Math.exp(-(time-previous.time)/180);
    const filtered=value.map((_,i)=>{const sorted=history.map(row=>row[i]).sort((a,b)=>a-b);return previous.value[i]+alpha*(sorted[1]-previous.value[i]);});
    return {time,history,value:filtered};
  }
  function sameOriginKey(live,eyeChoice='auto'){const g=live?.position_geometry||{},config=decoderConfig(live);return JSON.stringify([live?.generation,live?.board?.device_id,selectEye(live,eyeChoice),g.baseline_mm,g.aperture_mm,g.gap_mm,g.model,config.frequencies,config.window]);}
  if(typeof module!=='undefined'&&module.exports){module.exports={selectState,selectEye,filterVector,sameOriginKey,decoderConfig,directionMarker};return;}
  const $=id=>root.document.getElementById(id);
  let live=null,cursor=0,generation=0,lastLiveAt=0,lastLiveError='',originKey='',reference=null,referenceMessage='';
  let trial={state:'idle',duration_s:null,remaining_s:null,elapsed_s:0,recording:false,peak:32},trialAvailable=false,trialError='';
  let brightnessDraft=32,brightnessDirty=false,brightnessBusy=false;
  let actionBusy=false,liveBusy=false,trialBusy=false,trialEpoch=0,lastSampleKey='',directionFilters=[],positionFilter=null;
  let shownDirections=[],shownPosition=null,trails=[],amplitudeTrails=[[],[],[]],previousFresh=false,lampCount=2;
  let liveTimer=null,trialTimer=null,lastRenderKey='';
  const activeTrial=()=>['starting','running','stopping'].includes(trial.state);
  function clearDisplay(clearReference=false,message=''){
    directionFilters=[];positionFilter=null;shownDirections=[];shownPosition=null;trails=[];amplitudeTrails=[[],[],[]];lastSampleKey='';
    if(clearReference){reference=null;referenceMessage=message;}
  }
  function getState(){return selectState(live,Boolean(lastLiveAt&&performance.now()-lastLiveAt<1800&&!lastLiveError),$('display-filter').value,$('tracking-eye').value);}
  function processLive(){
    const state=getState(),key=sameOriginKey(live,$('tracking-eye').value);
    if(originKey&&key!==originKey)clearDisplay(true,'设备或采集状态已变化，请重新设置参考');
    originKey=key;
    if(!state.fresh){if(previousFresh||reference)clearDisplay(true,'采样中断，参考点已清除');else clearDisplay(false);previousFresh=false;return;}
    previousFresh=true;
    const now=performance.now(),mode=state.mode;
    const sampleTime=mode==='kalman'&&finite(state.tracking?.timing?.sample_time_s)?state.tracking.timing.sample_time_s*1000:now-Math.max(0,state.codes?.updated_age_ms||0);
    state.ids.forEach((id,index)=>{const value=id?.sum_amplitude_v;if(!finite(value))return;amplitudeTrails[index]=(amplitudeTrails[index]||[]).concat({t:sampleTime,v:value*1000});amplitudeTrails[index]=amplitudeTrails[index].filter(item=>sampleTime-item.t<20000);});
    const sampleKey=JSON.stringify([state.mode,state.directions,state.position,state.positionReason,state.mode==='kalman'?state.tracking?.timing?.sample_time_s:null]);
    if(sampleKey===lastSampleKey)return;
    lastSampleKey=sampleKey;
    state.directions.forEach((point,index)=>{
      directionFilters[index]=mode==='kalman'?null:filterVector(directionFilters[index],point,sampleTime,mode);
      shownDirections[index]=mode==='kalman'?(point?point.slice():null):directionFilters[index]?.value||null;
      if(!point)trails[index]=[];
      else{(trails[index]||=[]).push({t:sampleTime,p:shownDirections[index].slice()});trails[index]=trails[index].filter(item=>sampleTime-item.t<6000);}
    });
    if(!state.position){positionFilter=null;shownPosition=null;}
    else if(mode==='kalman'){positionFilter=null;shownPosition={xyz:state.position.xyz.slice(),lamps:null};}
    else{
      const vector=state.position.xyz.concat(state.position.lamps?state.position.lamps.flat():[]);
      if(positionFilter&&positionFilter.value.length!==vector.length)positionFilter=null;
      positionFilter=filterVector(positionFilter,vector,sampleTime,mode);
      const v=positionFilter.value;
      shownPosition={xyz:v.slice(0,3),lamps:v.length===9?[v.slice(3,6),v.slice(6,9)]:null};
    }
  }
  function numberText(id,value,digits=1){$(id).textContent=fmt(value,digits);}
  function localLink(value,fallback){
    if(!value)return fallback;
    try{const url=new URL(value,root.location.href);return url.origin===root.location.origin?url.pathname+url.search:fallback;}catch{return fallback;}
  }
  function renderTrial(){
    const running=activeTrial(),elapsed=finite(trial.elapsed_s)?Math.max(0,trial.elapsed_s):0;
    $('trial-kind').textContent='joint_recording_requested' in trial?'实物光学测试 · 三灯频点 + 六轴 IMU 联合记录':'实物光学测试 · 三灯频点 + 六轴 IMU 联合记录';
    const seconds=Math.floor(elapsed),hours=Math.floor(seconds/3600);
    $('trial-remaining').textContent=(hours?`${String(hours).padStart(2,'0')}:`:'')+`${String(Math.floor(seconds/60)%60).padStart(2,'0')}:${String(seconds%60).padStart(2,'0')}`;
    $('trial-duration').textContent='已录制 · 手动停止';
    const headings={idle:'准备好，就开始',starting:'正在启动测试',running:'移动主板，看光源变化',stopping:'正在停止并恢复',completed:'本轮测试已完成',stopped:'本轮测试已停止',error:'本轮需要检查'};
    const restoreUnconfirmed=['completed','stopped','error'].includes(trial.state)&&trial.led_touched!==false&&!trial.restore_verified;
    $('trial-heading').textContent=restoreUnconfirmed?'测试已结束 · 灯光恢复未确认':headings[trial.state]||'等待测试状态';
    $('trial-instruction').textContent='眼睛固定，主板、信标与 IMU 一起移动。点击开始录制，结束时手动停止。';
    if(trial.state==='starting')$('trial-instruction').textContent='正在检查连接并启动记录，请先保持主板不动。';
    if(trial.state==='running'){
      $('trial-heading').textContent='正在录制';$('trial-instruction').textContent='可调节灯光亮度，并按需要移动主板；点击“停止并保存”结束本轮。';
    }
    if(trial.state==='stopping')$('trial-instruction').textContent='可以停止移动，正在恢复灯效并保存光学与 IMU 记录。';
    $('recording-state').textContent=trial.recording?(trial.joint_recording_requested?'光学 + IMU 录制中':'四象限录制中'):running?'准备 / 恢复中':trial.restore_verified?'灯光已恢复':restoreUnconfirmed?'恢复未确认':trial.led_touched===false&&trial.state!=='idle'?'测试灯未启动':'等待你点击开始';
    $('recording-state').classList.toggle('recording',Boolean(trial.recording));
    $('trial-message').textContent=trialError||(restoreUnconfirmed?'灯光恢复尚未通过验证。请查看本轮记录与主板状态。':trial.message)||'点击开始才会点亮两灯；结束自动恢复并保存原始数据。';
    $('start-trial').disabled=actionBusy||running||!trialAvailable||!getState().connected;
    $('stop-trial').disabled=actionBusy||!running||trial.state==='stopping';
    if(!brightnessDirty&&!brightnessBusy){brightnessDraft=Number.isInteger(trial.peak)?trial.peak:brightnessDraft;$('led-brightness').value=brightnessDraft;$('led-brightness-number').value=brightnessDraft;}
    $('led-brightness').disabled=$('led-brightness-number').disabled=trial.state==='stopping';
    $('brightness-state').textContent=brightnessBusy?'正在应用亮度…':running?`目标 ${brightnessDraft} · 已生效 ${trial.applied_peak??'—'}`:'0～255 · 录制中可调';
    const downloadable=Boolean(trial.download_ready);
    const csv=$('download-csv');csv.classList.toggle('disabled',!downloadable);csv.setAttribute('aria-disabled',String(!downloadable));
    if(downloadable){csv.href=localLink(trial.download_url,'/api/trial/export.csv');csv.setAttribute('download','');}else csv.removeAttribute('href');
    const summary=$('download-summary');summary.hidden=!trial.summary_url;
    if(trial.summary_url){summary.href=localLink(trial.summary_url,'/api/trial/status');summary.target='_blank';summary.rel='noopener';}
  }
  function renderState(){
    const state=getState(),count=state.directions.filter(Boolean).length,config=decoderConfig(live);
    $('connection-status').className='connection '+(state.connected?'good':'bad');
    const eyeAddress=state.eyeIndex===1?'0x45 · 右眼':'0x44 · 左眼';
    $('connection-status').innerHTML=`<i></i>${state.connected?(state.eye?.online?`${eyeAddress}在线`:'主板在线 · 所选眼离线'):'等待连接'}`;
    $('front-empty').hidden=count>0||amplitudeTrails.some(items=>items.length);$('front-empty').textContent=REASONS[state.signalReason]||'等待有效灯光方向';
    $('direction-state').textContent=count?`${count} 盏灯方向有效`:'等待有效光斑';
    const valid=Boolean(shownPosition&&state.position);
    const positionMessage=valid?(state.mode==='kalman'?'Kalman 模型中点':'模型已给出双灯中点'):REASONS[state.positionReason]||'暂时无法估算位置';
    $('position-state').textContent=positionMessage;
    for(const id of ['top-empty','side-empty']){$(id).hidden=valid;$(id).textContent=positionMessage;}
    const geometry=live?.position_geometry||{};
    $('geometry-detail').textContent=`灯间距 ${fmt(geometry.baseline_mm,2)} mm · 中号 D${fmt(geometry.aperture_mm||7,0)} × H${fmt(geometry.hood_height_mm||5.5,1)} 罩`;
    ['x','y','z'].forEach((axis,i)=>{
      numberText(`position-${axis}`,valid?shownPosition.xyz[i]:null);
      const delta=valid&&reference?shownPosition.xyz[i]-reference.xyz[i]:null;
      $(`delta-${axis}`).textContent=`Δ${axis.toUpperCase()} ${finite(delta)?(delta>0?'+':'')+fmt(delta):'—'}`;
      $(`delta-${axis}`).classList.toggle('changed',finite(delta));
    });
    $('set-reference').disabled=!valid;$('clear-reference').disabled=!reference;
    $('reference-state').textContent=reference?(valid?'相对已设参考点的变化；不是标定':'参考仍保留，等待有效位置'):referenceMessage||'参考点用于看变化，不是标定';
    $('kalman-option').disabled=!state.trackingAvailable;$('kalman-option').textContent=state.trackingAvailable?'Kalman':'Kalman（等待后端）';
    $('filter-note').textContent=state.mode==='kalman'?(state.trackingAvailable?(state.tracking?.imu?.used===true?'IMU 辅助 Kalman · 未校正倾斜':'光学 Kalman · 窗中心时刻，无外推'):'等待后端 Kalman；不会用原始值替代'):state.mode==='light'?'仅显示去毛刺，约增加一帧延迟':'原始记录保持不变';
    state.ids.forEach((id,i)=>{
      const suffix=i+1,present=Boolean(id?.present),amplitude=id?.sum_amplitude_v;
      if(!$(`lamp-title-${suffix}`))return;
      const title=`ID${suffix} · ${compact(config.frequencies[i])} Hz`;$(`lamp-title-${suffix}`).textContent=title;$(`legend-lamp-${suffix}`).textContent=title;
      $(`lamp-state-${suffix}`).textContent=state.codeFresh?(present?'已识别':'低于门限'):(state.signalReason==='saturated'?'饱和':'等待');
      $(`lamp-amplitude-${suffix}`).innerHTML=`${fmt(finite(amplitude)?amplitude*1000:null)}<small>mV</small>`;
      const ratio=finite(amplitude)&&id.threshold_v>0?amplitude/id.threshold_v:0;
      $(`lamp-bar-${suffix}`).style.width=`${Math.min(100,Math.max(0,ratio*12.5))}%`;
      $(`lamp-detail-${suffix}`).textContent=state.codeFresh?`检测强度 ${fmt(ratio,1)} × 门限 · 幅度仅作信号参考`:'频率分量幅度 · 四象限合计';
    });
    const lampTotal=config.frequencies.length;
    $('quality-title').textContent=count?`实时跟踪 ${count} / ${lampTotal} 盏 · 信号通过`:'接收正常 · 等待有效光斑';
    $('quality-dot').className=count?'good':'bad';
    $('quality-detail').textContent=!state.connected?'确认电脑与主板处在同一网络；页面会自动重连。':!state.eye?.online?'当前选择的光学眼未响应；自动模式会切换到在线眼。':state.signalReason==='saturated'?'减弱入射光或拉远；贴轨时方向与距离都不显示。':state.fresh?(count?`${eyeAddress} 已识别 ${count} 盏灯。`:`${eyeAddress} 接收正常，但三路幅值都低于识别门限；噪声方向不绘制。`):REASONS[state.signalReason]||'等待新鲜采样';
    const centerDelay=state.mode==='kalman'&&finite(state.tracking?.timing?.window_center_delay_s)?` · 窗中心延迟 ${compact(state.tracking.timing.window_center_delay_s)} 秒`:'';
    $('window-detail').textContent=`最近 ${compact(config.window)} 秒识别窗口 · 约每 ${compact(config.interval/1000)} 秒更新${centerDelay}`;
    if(valid&&state.mode==='kalman')$('quality-detail').textContent=state.tracking?.imu?.used===true?'IMU 仅提供运动强度辅助，未校正斜射或积分加速度；主板倾斜时深度仍需谨慎判断。':'正在显示光学 Kalman 结果；没有 IMU 辅助或超前预测，几何有效性门限仍保留。';
    if(valid&&state.oblique)$('quality-title').textContent='斜射较大，距离仅作趋势';
    const board=live?.board,e=state.eye;
    $('diag-device').textContent=board?`${board.device_id} / ${board.version}`:'—';
    $('diag-rate').textContent=state.fresh?`${fmt(e?.frame_hz,1)} 帧/秒`:'—';
    $('diag-wifi').textContent=board?`${fmt(board.rssi_dbm,0)} dBm / ${board.wifi_disconnects??'—'} 次`:'—';
    $('diag-timeouts').textContent=e?`${e.i2c_timeouts??'—'} / ${e.conversion_timeouts??'—'}`:'—';
    $('diag-errors').textContent=e?`${e.crc_errors??'—'} / ${e.sequence_errors??'—'}`:'—';
    $('diag-uptime').textContent=board?`${fmt((board.uptime_ms||0)/1000,0)} s · ${board.reset_reason_name||'—'}`:'—';
    $('diagnostic-summary').textContent=state.connected?`${eyeAddress} · ${state.fresh?'采样正常':'等待采样'} · ${fmt(board?.rssi_dbm,0)} dBm`:'检查 Wi-Fi、供电和主板地址';
    $('last-update').textContent=lastLiveAt?`最新状态：${new Date().toLocaleTimeString('zh-CN',{hour12:false})} · ${state.fresh?'采样新鲜':'无有效新采样'}`:'等待更新';
    renderTrial();drawViews();
  }
  function canvasContext(id){const canvas=$(id),rect=canvas.getBoundingClientRect(),dpr=root.devicePixelRatio||1,w=rect.width,h=rect.height;if(w<1||h<1)return null;if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);}const c=canvas.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);return {c,w,h};}
  function text(c,value,x,y,{size=11,color='#7c929e',align='center',weight='400'}={}){c.font=`${weight} ${size}px "Segoe UI","Microsoft YaHei",sans-serif`;c.textAlign=align;c.textBaseline='middle';c.fillStyle=color;c.fillText(value,x,y);}
  function eyeGlyph(c,x,y,scale=1){c.save();c.translate(x,y);c.scale(scale,scale);c.fillStyle='#fff';c.strokeStyle='#718f9c';c.lineWidth=1.4;c.beginPath();c.moveTo(-17,0);c.bezierCurveTo(-7,-12,7,-12,17,0);c.bezierCurveTo(7,12,-7,12,-17,0);c.closePath();c.fill();c.stroke();c.beginPath();c.arc(0,0,5,0,Math.PI*2);c.fillStyle='#284f62';c.fill();c.beginPath();c.arc(-1.5,-1.5,1.4,0,Math.PI*2);c.fillStyle='#fff';c.fill();c.restore();}
  function dot(c,x,y,color,label){c.fillStyle=color+'22';c.beginPath();c.arc(x,y,13,0,Math.PI*2);c.fill();c.fillStyle=color;c.beginPath();c.arc(x,y,5.5,0,Math.PI*2);c.fill();c.strokeStyle='#fff';c.lineWidth=1.8;c.stroke();if(label)text(c,label,x+14,y-12,{align:'left',size:11,color,weight:'600'});}
  function drawFront(){
    const box=canvasContext('front-view');if(!box)return;const {c,w,h}=box,range=Number($('direction-range').value),cx=w/2,cy=h/2,s=Math.min(w-94,h-65)/2;
    c.fillStyle='#f7fafc';c.beginPath();c.roundRect(cx-s,cy-s,s*2,s*2,16);c.fill();
    c.strokeStyle='#e0e9ee';c.lineWidth=1;
    for(let i=-2;i<=2;i++){const p=i*s/2;c.beginPath();c.moveTo(cx+p,cy-s);c.lineTo(cx+p,cy+s);c.moveTo(cx-s,cy+p);c.lineTo(cx+s,cy+p);c.stroke();if(i!==0){text(c,fmt(i*range/2,2),cx+p,cy+s+15,{size:10});text(c,fmt(-i*range/2,2),cx-s-9,cy+p,{size:10,align:'right'});}}
    c.strokeStyle='#bdcfd9';c.beginPath();c.moveTo(cx-s,cy);c.lineTo(cx+s,cy);c.moveTo(cx,cy-s);c.lineTo(cx,cy+s);c.stroke();
    text(c,'上',cx,cy-s-16,{size:11,color:'#6f8b9a'});text(c,'右',cx+s+8,cy,{align:'left',size:10});
    const state=getState();let outside=0,near=0;
    c.save();c.beginPath();c.rect(cx-s,cy-s,s*2,s*2);c.clip();
    if(!shownDirections.some(Boolean)&&amplitudeTrails.some(items=>items.length)){
      const left=cx-s+22,right=cx+s-22,top=cy-s+35,bottom=cy+s-30;
      const newest=Math.max(...amplitudeTrails.flatMap(items=>items.map(item=>item.t)));
      const oldest=newest-20000;
      const peak=Math.max(2,...amplitudeTrails.flatMap(items=>items.map(item=>item.v)))*1.15;
      c.fillStyle='#ffffff';c.fillRect(left-5,top-5,right-left+10,bottom-top+10);c.strokeStyle='#dce7ec';c.lineWidth=1;c.strokeRect(left,top,right-left,bottom-top);
      for(let row=0;row<=4;row++){const y=bottom-(bottom-top)*row/4;c.beginPath();c.strokeStyle=row===0?'#cbd9e0':'#edf2f5';c.moveTo(left,y);c.lineTo(right,y);c.stroke();text(c,fmt(peak*row/4,1)+' mV',left-7,y,{align:'right',size:9});}
      amplitudeTrails.forEach((items,index)=>{
        if(!items.length)return;c.strokeStyle=COLORS[index];c.lineWidth=2;c.beginPath();let pen=false;
        items.forEach(item=>{const x=left+(item.t-oldest)/20000*(right-left),y=bottom-Math.min(peak,item.v)/peak*(bottom-top);if(pen)c.lineTo(x,y);else{c.moveTo(x,y);pen=true;}});c.stroke();
      });
      text(c,'实时频点幅度 · 最近 20 秒',cx,cy-s+16,{size:11,color:'#526f7d',weight:'600'});
      text(c,'信号低于识别门限时不绘制灯方向',cx,bottom+14,{size:10,color:'#8a9ca7'});
    }
    shownDirections.forEach((point,index)=>{
      if(!state.directions[index]||!point)return;
      const marker=directionMarker(point,range);if(marker.outside)outside++;else if(marker.near)near++;
      c.strokeStyle=COLORS[index]+'35';c.lineWidth=1.4;c.beginPath();let pen=false;
      for(const item of trails[index]){const x=cx+item.p[0]/range*s,y=cy-item.p[1]/range*s;if(pen)c.lineTo(x,y);else c.moveTo(x,y);pen=true;}c.stroke();
      const x=cx+marker.point[0]/range*s,y=cy-marker.point[1]/range*s;c.setLineDash([4,5]);c.strokeStyle=COLORS[index]+'70';c.lineWidth=1;c.beginPath();c.moveTo(cx,cy);c.lineTo(x,y);c.stroke();c.setLineDash([]);
      if(marker.near){const angle=Math.atan2(-point[1],point[0]);c.save();c.translate(x,y);c.rotate(angle);c.fillStyle=COLORS[index];c.beginPath();c.moveTo(8,0);c.lineTo(-5,-5);c.lineTo(-5,5);c.closePath();c.fill();c.restore();text(c,String(index+1),x-Math.cos(angle)*16,y-Math.sin(angle)*16,{size:11,color:COLORS[index],weight:'600'});}else dot(c,x,y,COLORS[index],String(index+1));
    });c.restore();eyeGlyph(c,cx,cy,.72);text(c,'眼孔',cx,cy+24,{size:10,color:'#698895'});
    if(outside)$('direction-state').textContent=`${outside} 灯超出放大视窗，以箭头指示；可切换±1全范围`;
    else if(near)$('direction-state').textContent=`${near} 灯接近显示边界，箭头为边界提示`;
  }
  function drawProjection(id,kind){
    const box=canvasContext(id);if(!box)return;const {c,w,h}=box,depth=Number($('distance-range').value),side=depth*.55,left=42,right=w-22,top=17,bottom=h-29;
    const project=point=>kind==='top'?[left+(point[0]+side)/(2*side)*(right-left),bottom-point[2]/depth*(bottom-top)]:[left+point[2]/depth*(right-left),bottom-(point[1]+side)/(2*side)*(bottom-top)];
    const origin=project([0,0,0]);c.fillStyle='#f7fafc';c.fillRect(left,top,right-left,bottom-top);c.strokeStyle='#e2ebef';c.lineWidth=1;
    for(let i=0;i<=4;i++){
      const d=depth*i/4;
      if(kind==='top'){const p=project([0,0,d]);c.beginPath();c.moveTo(left,p[1]);c.lineTo(right,p[1]);c.stroke();text(c,String(Math.round(d)),left-8,p[1],{align:'right',size:9});}
      else{const p=project([0,0,d]);c.beginPath();c.moveTo(p[0],top);c.lineTo(p[0],bottom);c.stroke();text(c,String(Math.round(d)),p[0],bottom+13,{size:9});}
    }
    for(const sign of [-1,0,1]){
      const p=kind==='top'?project([side*sign,0,0]):project([0,side*sign,0]);
      c.beginPath();if(kind==='top'){c.moveTo(p[0],top);c.lineTo(p[0],bottom);}else{c.moveTo(left,p[1]);c.lineTo(right,p[1]);}c.stroke();
      if(kind==='top')text(c,String(Math.round(side*sign)),p[0],bottom+13,{size:9});else text(c,String(Math.round(side*sign)),left-8,p[1],{align:'right',size:9});
    }
    text(c,kind==='top'?'远 +Z':'上 +Y',left-1,6,{align:'left',size:9});text(c,kind==='top'?'右 +X':'远 +Z',right,bottom+23,{align:'right',size:9});
    const state=getState(),valid=Boolean(shownPosition&&state.position);let outside=false;
    if(valid){
      const p=shownPosition,points=p.lamps||[p.xyz];
      c.save();c.beginPath();c.rect(left,top,right-left,bottom-top);c.clip();
      if(reference){const [x,y]=project(reference.xyz);c.strokeStyle='#93a7b2';c.lineWidth=1.4;c.beginPath();c.moveTo(x-5,y);c.lineTo(x+5,y);c.moveTo(x,y-5);c.lineTo(x,y+5);c.stroke();c.setLineDash([3,4]);const current=project(p.xyz);c.beginPath();c.moveTo(x,y);c.lineTo(...current);c.stroke();c.setLineDash([]);}
      const projected=points.map(project);
      projected.forEach(([x,y],index)=>{c.setLineDash([3,4]);c.strokeStyle=COLORS[index%2]+'55';c.lineWidth=1;c.beginPath();c.moveTo(...origin);c.lineTo(x,y);c.stroke();c.setLineDash([]);});
      if(projected.length===2){const [a,b]=projected,len=Math.hypot(b[0]-a[0],b[1]-a[1]);c.save();c.translate((a[0]+b[0])/2,(a[1]+b[1])/2);c.rotate(Math.atan2(b[1]-a[1],b[0]-a[0]));c.fillStyle='#e2edf0';c.strokeStyle='#a8c0ca';c.lineWidth=1;c.beginPath();c.roundRect(-len/2-8,-7,len+16,14,3);c.fill();c.stroke();c.strokeStyle='#bad0d7';c.beginPath();c.moveTo(-len/2,-2);c.lineTo(len/2,-2);c.stroke();c.restore();}
      projected.forEach(([x,y],index)=>dot(c,x,y,projected.length===2?COLORS[index]:'#138c80',projected.length===2?String(index+1):''));
      const [x,y]=project(p.xyz);c.fillStyle='#153f50';c.beginPath();c.arc(x,y,3,0,Math.PI*2);c.fill();
      outside=x<left||x>right||y<top||y>bottom;
      c.restore();
      if(outside)text(c,'模型点超出视窗，请调大距离范围',w/2,top+10,{color:'#9b7a34',size:10});
    }
    eyeGlyph(c,origin[0],origin[1],.55);
    if(kind==='side')text(c,'眼孔',origin[0]+8,origin[1]+20,{size:9,align:'left'});
  }
  function drawViews(){drawFront();drawProjection('top-view','top');drawProjection('side-view','side');}
  async function readJSON(path,options={}){const response=await fetch(path,{cache:'no-store',...options,signal:AbortSignal.timeout(options.method?12000:6000)});let data;try{data=await response.json();}catch{throw new Error(`本机服务返回异常（HTTP ${response.status}）`);}if(!response.ok)throw new Error(data.error||data.message||`HTTP ${response.status}`);return data;}
  async function pollLive(){
    if(liveBusy)return;liveBusy=true;clearTimeout(liveTimer);
    try{const data=await readJSON(`/api/live?after=${cursor}&generation=${generation}`);live=data;cursor=Number.isInteger(data.cursor)?data.cursor:0;generation=Number.isInteger(data.generation)?data.generation:0;lastLiveAt=performance.now();lastLiveError='';processLive();}
    catch(error){lastLiveError=error.message;clearDisplay(true,'连接中断，参考点已清除');}
    finally{liveBusy=false;renderState();liveTimer=setTimeout(pollLive,160);}
  }
  async function pollTrial(){
    if(trialBusy)return;trialBusy=true;clearTimeout(trialTimer);
    const epoch=trialEpoch,startedDuringAction=actionBusy;
    try{const status=await readJSON('/api/trial/status');if(epoch===trialEpoch&&!startedDuringAction){trial=status;trialAvailable=true;trialError='';}}
    catch(error){if(epoch===trialEpoch&&!startedDuringAction){trialAvailable=false;trialError=`测试控制暂未响应：${error.message}`;}}
    finally{trialBusy=false;renderTrial();trialTimer=setTimeout(pollTrial,700);}
  }
  async function trialAction(action){
    if(actionBusy||(action==='start'&&($('start-trial').disabled||activeTrial()))||(action==='stop'&&$('stop-trial').disabled))return;
    actionBusy=true;trialEpoch++;trial={...trial,state:action==='start'?'starting':'stopping'};$('action-error').hidden=true;renderTrial();
    try{
      const data=await readJSON(`/api/trial/${action}`,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(action==='start'?{peak:brightnessDraft}:{})});
      if(data&&typeof data.state==='string')trial=data;
      if(action==='start')clearDisplay(true,'新一轮已开始，请在停稳后设置参考');
    }catch(error){$('action-error').textContent=error.message;$('action-error').hidden=false;}
    finally{actionBusy=false;renderTrial();renderState();pollTrial();}
  }
  $('start-trial').addEventListener('click',()=>trialAction('start'));
  $('stop-trial').addEventListener('click',()=>trialAction('stop'));
  function draftBrightness(value){const n=Number(value);if(!Number.isInteger(n)||n<0||n>255)return;brightnessDraft=n;brightnessDirty=true;$('led-brightness').value=n;$('led-brightness-number').value=n;}
  async function applyBrightness(){
    if(brightnessBusy)return;
    const sent=brightnessDraft;brightnessBusy=true;renderTrial();
    try{const data=await readJSON('/api/trial/brightness',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({peak:sent})});trial=data;brightnessDirty=brightnessDraft!==sent;}
    catch(error){$('action-error').textContent=error.message;$('action-error').hidden=false;}
    finally{brightnessBusy=false;renderTrial();if(brightnessDirty&&brightnessDraft!==sent)applyBrightness();}
  }
  for(const id of ['led-brightness','led-brightness-number']){$(id).addEventListener('input',e=>draftBrightness(e.target.value));$(id).addEventListener('change',applyBrightness);}
  $('refresh').addEventListener('click',()=>{pollLive();pollTrial();});
  $('display-filter').addEventListener('change',()=>{clearDisplay(true,'显示模式已变化，请重新设置参考');processLive();renderState();});
  $('tracking-eye').addEventListener('change',()=>{clearDisplay(true,'眼板已切换，等待新采样');processLive();renderState();});
  $('direction-range').addEventListener('change',drawViews);$('distance-range').addEventListener('change',drawViews);
  $('set-reference').addEventListener('click',()=>{const state=getState();if(!state.position||!shownPosition)return;reference={xyz:shownPosition.xyz.slice(),originKey};referenceMessage='';renderState();});
  $('clear-reference').addEventListener('click',()=>{reference=null;referenceMessage='参考点已清除';renderState();});
  new ResizeObserver(drawViews).observe($('front-view').parentElement);
  new ResizeObserver(drawViews).observe($('top-view').parentElement);
  new ResizeObserver(drawViews).observe($('side-view').parentElement);
  setInterval(()=>{if(lastLiveAt&&performance.now()-lastLiveAt>=1800){clearDisplay(true,'采样已过期，参考点已清除');renderState();}},500);
  root.document.addEventListener('visibilitychange',()=>{if(!root.document.hidden){pollLive();pollTrial();}});
  renderState();pollLive();pollTrial();
})(typeof window!=='undefined'?window:this);
