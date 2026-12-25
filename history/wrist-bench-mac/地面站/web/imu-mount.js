'use strict';
let imuInstallation=null;
function mountImuInstallation(){
  const section=document.createElement('section');section.className='panel imu-installation';
  section.innerHTML=`<div class="panel-header"><div><h2 class="panel-title">IMU 安装方向</h2><div class="panel-subtitle">写入主板，所有运动试验共用，断电保留</div></div><span id="imu-mount-tag" class="tag">正在读取</span></div><div class="panel-body"><div class="imu-install-layout"><div><div class="imu-axis-card"><b>机体坐标</b><span>+X 向前 · +Y 向左 · +Z 向上</span><p>安装角表示机体坐标旋转到 IMU 坐标，按 Z–Y–X 顺序计算。先设置固定安装方向，再查看右侧机体姿态。</p></div><dl class="imu-saved"><dt>主板保存值 / Roll · Pitch · Yaw</dt><dd id="imu-mount-saved">—</dd><dt>安装补偿后的机体姿态</dt><dd id="imu-body-pose">等待有效姿态</dd></dl><p class="tiny muted">原始 IMU 观测保留传感器坐标；这里的安装补偿用于运动控制。</p></div><form id="imu-mount-form"><div class="imu-angle-grid">${[['Roll','横滚','绕 X 轴'],['Pitch','俯仰','绕 Y 轴'],['Yaw','偏航','绕 Z 轴']].map(([name,cn,axis],i)=>`<label for="imu-angle-${i}"><span>${cn} ${name}</span><small>${axis} / °</small><input id="imu-angle-${i}" name="angle${i}" aria-label="IMU 安装${cn}角" type="number" min="-360" max="360" step="any" placeholder="等待主板" required disabled></label>`).join('')}</div><div class="page-actions imu-actions">${button('imu-mount-read','重新读取')}${button('imu-mount-revert','撤销未保存修改')}${button('imu-mount-write','写入主板并保存','check','primary')}</div><p id="imu-mount-status" class="imu-status" role="status" aria-live="polite">正在读取主板安装配置…</p><p class="tiny muted">写入前停止全部 PWM；写入后自动独立读回校验。</p></form></div></div>`;
  $('main').querySelector('.page-heading').after(section);
  const controller={section,baseline:null,busy:false,dirty:false,message:''};imuInstallation=controller;
  const current=()=>imuInstallation===controller&&section.isConnected;
  const say=(message,error=false)=>{controller.message=message;if(current()){setText('imu-mount-status',message);$('imu-mount-status').classList.toggle('error',error);}};
  const form=$('imu-mount-form');form.onsubmit=e=>e.preventDefault();
  const show=r=>{controller.baseline=r;controller.dirty=false;r.angles_deg.forEach((v,i)=>form.elements['angle'+i].value=v);setText('imu-mount-saved',r.angles_deg.map(v=>`${v}°`).join(' / '));};
  const read=async()=>{
    controller.busy=true;updateImuInstallation();say('正在读取主板配置…');
    try{const r=await api('/gcs/api/imu/mount');if(!current())return;show(r);say(r.saved?'已读取主板保存值，可以编辑安装角':'主板当前使用默认 0° / 0° / 0°，尚未保存安装配置');}
    catch(e){if(current()){controller.baseline=null;say(e.message,true);}}
    finally{controller.busy=false;if(current())updateImuInstallation();}
  };
  $('imu-mount-read').onclick=()=>{if(!controller.busy)read();};
  $('imu-mount-revert').onclick=()=>{if(controller.baseline){show(controller.baseline);say('已恢复为上次主板读回值');updateImuInstallation();}};
  for(const input of form.querySelectorAll('input'))input.oninput=()=>{
    controller.dirty=!!controller.baseline&&[0,1,2].some(i=>form.elements['angle'+i].value===''||Number(form.elements['angle'+i].value)!==controller.baseline.angles_deg[i]);
    say(controller.dirty?'有未保存修改，点击“写入主板并保存”生效':'与主板读回值一致');updateImuInstallation();
  };
  $('imu-mount-write').onclick=async()=>{
    if(controller.busy||!controller.baseline||!form.reportValidity())return;
    const b=controller.baseline,angles_deg=[0,1,2].map(i=>Number(form.elements['angle'+i].value));
    controller.busy=true;updateImuInstallation();say('正在写入主板并独立读回…');
    try{const r=await api('/gcs/api/imu/mount',{device_id:b.device_id,boot_id:b.boot_id,angles_deg});if(!current())return;show(r);say('已保存到主板，独立读回校验通过；断电保留');}
    catch(e){if(current())say(e.message,true);}
    finally{controller.busy=false;if(current())updateImuInstallation();}
  };
  updateImuInstallation();read();
}
function updateImuInstallation(){
  const c=imuInstallation;if(!c?.section.isConnected)return;
  const online=state?.source==='live'&&state?.link?.connected;
  const b=c.baseline,m=state?.motion||{};
  const matching=online&&b&&state.link.device_id===b.device_id&&m.boot_id===b.boot_id;
  const stopped=m.fresh&&m.active===false&&m.pwm_enabled===false&&!state?.servo_live?.active;
  const supported=m.internal_imu_mount_available===true;
  const form=$('imu-mount-form');
  for(const input of form.querySelectorAll('input'))input.disabled=c.busy||!matching;
  $('imu-mount-read').disabled=c.busy||!online;
  $('imu-mount-revert').disabled=c.busy||!b||!c.dirty;
  $('imu-mount-write').disabled=c.busy||!matching||!stopped||!supported||!c.dirty;
  setText('imu-mount-tag',c.busy?'处理中':!online?'未连接':!supported?'需要固件支持':!matching?'需重新读取':!stopped?'先停止 PWM':c.dirty?'尚未保存':b.saved?'主板已保存':'默认配置');
  const pose=m.display_pose_valid?m.display_body_rpy_deg:null;
  setText('imu-body-pose',pose?pose.map(v=>`${v.toFixed(1)}°`).join(' / '):'等待有效机体姿态');
}
