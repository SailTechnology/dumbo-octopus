(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const names = {single_eye_single_beacon:'单眼 · 单灯',single_eye_multiple_beacons:'单眼 · 多灯',
    multiple_eyes_same_beacon:'双眼 · 同一灯',multiple_eyes_different_beacons:'双眼 · 不同灯',
    multiple_eyes_multiple_beacons:'双眼 · 多灯',imu_prediction:'IMU预测',unconfigured:'未配置'};
  let current=null, trajectory=[], lastTime=null, lastEpoch=null, samples=[], connectionError=false;
  const number=(x,d=3)=>Number.isFinite(x)?x.toFixed(d):'—';
  async function request(path,payload){
    const options=payload===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)};
    const r=await fetch(path,{cache:'no-store',...options,signal:AbortSignal.timeout(5000)});
    const result=await r.json();if(!r.ok)throw new Error(result.error||`HTTP ${r.status}`);return result;
  }
  function failure(error){$('error').textContent=error.message;$('error').hidden=false;}
  async function action(path,payload={}){try{$('error').hidden=true;render(await request(path,payload));}catch(error){failure(error);}}
  function plot(id,axis){
    const c=$(id), rect=c.getBoundingClientRect(), dpr=window.devicePixelRatio||1;
    c.width=Math.round(rect.width*dpr);c.height=Math.round(rect.height*dpr);
    const ctx=c.getContext('2d');ctx.scale(dpr,dpr);const w=rect.width,h=rect.height;
    ctx.clearRect(0,0,w,h);ctx.font='11px system-ui';ctx.fillStyle='#6b8584';
    if(!trajectory.length){ctx.textAlign='center';ctx.fillText('等待有效融合状态',w/2,h/2);return;}
    const xs=trajectory.map(p=>p.p[0]),ys=trajectory.map(p=>p.p[axis]);
    const cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2;
    const span=Math.max(.05,Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys))*1.3;
    const scale=Math.min(w-70,h-45)/span;
    const screen=p=>[w/2+(p[0]-cx)*scale,h/2-(p[axis]-cy)*scale];
    ctx.strokeStyle='#e5eeeb';ctx.lineWidth=1;
    for(let n=0;n<5;n++){const x=35+(w-70)*n/4,y=20+(h-45)*n/4;ctx.beginPath();ctx.moveTo(x,20);ctx.lineTo(x,h-25);ctx.moveTo(35,y);ctx.lineTo(w-35,y);ctx.stroke();}
    for(let i=1;i<trajectory.length;i++){const a=screen(trajectory[i-1].p),b=screen(trajectory[i].p);ctx.strokeStyle=trajectory[i].prediction?'#b57d23':'#078a7c';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();}
    const last=trajectory[trajectory.length-1],p=screen(last.p);ctx.fillStyle=last.prediction?'#b57d23':'#078a7c';ctx.beginPath();ctx.arc(...p,5,0,Math.PI*2);ctx.fill();ctx.fillStyle='#6b8584';ctx.textAlign='left';ctx.fillText(`显示跨度约 ${number(span)} m`,36,h-7);
  }
  function render(s){
    if(current?.active&&!s.active)$('initial-pose').checked=false;
    if(current&&s.imu_samples_received<current.imu_samples_received)samples=[];
    if(connectionError){$('error').hidden=true;connectionError=false;}
    current=s;const stream=s.stream||{},diag=stream.diagnostics||{},e=s.estimate;
    const usable=e?.initialized&&e.valid!==false&&!e.needs_reinitialize&&s.active;
    $('installation').textContent=s.mode==='moving_eyes'?'眼与IMU随机器人移动 · 环境信标固定':s.mode==='moving_beacons'?'眼固定 · 灯板与IMU一起移动':'请选择与实物安装一致的标定配置';
    $('config-state').textContent=s.config_ready?'配置已校验，请在已知初始状态启动。':s.config_error||'配置尚未就绪';
    const gateText=Object.entries(s.optical_gates||{}).map(([eye,g])=>`${eye} ≥${number(g.minimum_amplitude_v*1000,2)} mV / SNR ≥${number(g.minimum_amplitude_snr,1)}`).join('；');
    $('attitude-constraint').textContent=s.configured?`${s.attitude_mode==='imu_relative'?'固定起始姿态＋IMU相对姿态；光学不修改姿态或陀螺零偏':'光学与IMU联合校正姿态'}。方向偏差上限 ${number(s.max_bearing_residual_deg,1)}°；${gateText}。在“安装与场地”修改并重新应用配置。`:'姿态来源与光学门限随标定配置载入。';
    $('start').disabled=!s.config_ready||!diag.fusion_ready||!Number.isFinite(s.imu_age_s)||s.imu_age_s>.5||s.active||!$('initial-pose').checked;
    $('stop').disabled=!s.active;
    $('mode').textContent=usable?(names[e.mode]||e.mode):s.initializing?'等待首个IMU样本':'尚未运行';
    $('prediction').textContent=usable?(e.prediction_only?'暂无线索校正，误差将随时间增长':'可靠光学方向正在约束惯性漂移'):s.error||'完整采样、标定与初值就绪后可启动';
    $('stream').textContent=stream.supported?`序号缺失 ${diag.gaps||0} · 溢出丢样 ${diag.lost||0}`:'主板尚未提供高频流，请检查固件与连接';
    const now=performance.now()/1000;samples.push([now,s.imu_samples_received,diag.board_now_us,diag.latest_seq]);samples=samples.filter(x=>now-x[0]<2);
    const first=samples[0], boardSpan=(diag.board_now_us-first?.[2])/1e6;
    const fresh=Number.isFinite(s.imu_age_s)&&s.imu_age_s<=.5;
    $('rate').textContent=fresh&&boardSpan>.2?`${number((diag.latest_seq-first[3])/boardSpan,0)} Hz`:'—';
    if(stream.supported&&samples.length>1&&now-first[0]>.2)$('stream').textContent=`电脑接收 ${number((s.imu_samples_received-first[1])/(now-first[0]),0)} Hz（批量到达）· 缺失 ${diag.gaps||0} · 溢出 ${diag.lost||0}`;
    $('optical-age').textContent=usable&&Number.isFinite(e.optical_age_s)?`${number(e.optical_age_s,2)} s`:'—';
    $('clock').textContent=diag.timebase_ready?(diag.fixed_latency_calibrated?'传感器时间已对齐':'板内时基已映射 · 固定延迟待实测标定'):'等待传感器时基稳定';
    ['x','y','z'].forEach((axis,i)=>{$(axis).textContent=usable?number(e.p_m?.[i]):'—';$('s'+axis).textContent=usable?`σ ${number(e.position_std_m?.[i])} m`:'σ —';});
    if(usable){if(e.epoch!==lastEpoch||e.time_s<lastTime){trajectory=[];}if(e.time_s!==lastTime){trajectory.push({p:e.p_m,prediction:e.prediction_only});trajectory=trajectory.slice(-1200);}lastTime=e.time_s;lastEpoch=e.epoch;}else{trajectory=[];lastTime=null;}
    $('record-start').disabled=s.recording||s.active||!stream.supported||!Number.isFinite(s.imu_age_s)||s.imu_age_s>.5;
    $('record-stop').disabled=!s.recording;$('record-state').textContent=s.recording?`已录制 ${number(s.record_elapsed_s,0)} 秒 · 手动停止`:(s.active?'请先停止融合，再从已知初态开始记录':s.last_record?'已保存到本机':'尚未记录');$('download').hidden=s.recording||!s.last_record;
    $('diagnostics').textContent=JSON.stringify({stream:diag,last_update:s.observation_update,
      accepted_imu:e?.accepted_imu_count,accepted_bearings:e?.accepted_bearing_count,
      rejected:e?.rejection_counts,geometry_rank:e?.instantaneous_pose_jacobian_rank,
      geometry_definition:e?.geometry_rank_definition,geometry_time_aligned:e?.geometry_time_aligned,
      geometry_time_span_s:e?.geometry_measurement_time_span_s,eye_quality:e?.eye_quality,
      optical_noise:e?.last_optical_noise,record_counts:s.record_counts},null,2);
    plot('xy',1);plot('xz',2);
  }
  $('config-file').addEventListener('change',async event=>{const file=event.target.files[0];if(!file)return;try{if(file.size>262144)throw new Error('配置文件过大');$('initial-pose').checked=false;await action('/api/fusion/config',JSON.parse(await file.text()));}catch(error){failure(error);}event.target.value='';});
  $('initial-pose').addEventListener('change',()=>{if(current)render(current);});
  $('start').addEventListener('click',()=>action('/api/fusion/start',{confirm_initial_pose:$('initial-pose').checked}));
  $('stop').addEventListener('click',()=>action('/api/fusion/stop'));
  $('record-start').addEventListener('click',()=>action('/api/fusion/record/start',{}));
  $('record-stop').addEventListener('click',()=>action('/api/fusion/record/stop'));
  window.addEventListener('resize',()=>{plot('xy',1);plot('xz',2);});
  async function poll(){try{render(await request('/api/fusion/status'));}catch(error){connectionError=true;failure(error);trajectory=[];samples=[];['x','y','z'].forEach(x=>{$(x).textContent='—';$('s'+x).textContent='σ —';});$('rate').textContent='—';$('optical-age').textContent='—';$('mode').textContent='连接中断';$('start').disabled=true;$('record-start').disabled=true;$('initial-pose').checked=false;plot('xy',1);plot('xz',2);}finally{setTimeout(poll,300);}}
  poll();
})();
