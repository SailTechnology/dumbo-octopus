let servoGroupRunning=false;
window.mountServoGroup=function(){
  const panel=document.createElement('section');panel.className='panel';panel.style.marginTop='20px';
  panel.innerHTML=`<div class="panel-body"><h2 class="panel-title">五路空载联动与电流保护</h2><p id="group-state" class="notice">正在读取主控保护状态…</p><div class="field-grid">${Array.from({length:5},(_,i)=>`<label>S${i} 电流阈值 / A<input id="group-limit-${i}" type="number" min="0.05" max="1" step="0.05" value="0.6"></label>`).join('')}<label>持续超限时间 / ms<input id="group-hold" type="number" min="50" max="500" step="50" value="200"></label></div><p class="tiny muted">单节 ≤3.8 V 闪红灯，≤3.6 V 停 PWM 并进入深睡。电流保护在主控执行；任一路故障会停止全部输出并锁定。阈值用于本次空载调试，重启恢复默认值。</p><div class="page-actions">${button('group-configure','应用电流保护')}${button('group-run','五路 ±20 μs 小幅测试','play','primary')}${button('group-stop','停止全部 PWM')}${button('group-reset','解除故障锁定')}</div><p id="group-message" class="notice"></p></div>`;
  $('main').appendChild(panel);
  $('group-configure').onclick=()=>task($('group-configure'),async()=>{const current_limit_a=Array.from({length:5},(_,i)=>Number($('group-limit-'+i).value));const r=await api('/gcs/api/servos/group',{action:'configure',current_limit_a,hold_ms:Number($('group-hold').value)});setText('group-message','电流保护已应用');state.servo_group=r;updateServoGroup();});
  $('group-stop').onclick=()=>task($('group-stop'),async()=>{servoGroupRunning=false;await api('/gcs/api/servos/group',{action:'stop'});setText('group-message','全部 PWM 已停止，舵机电源仍接通');});
  $('group-reset').onclick=()=>task($('group-reset'),async()=>{const r=await api('/gcs/api/servos/group',{action:'reset_fault'});state.servo_group=r;setText('group-message','故障锁定已解除，输出保持关闭');updateServoGroup();});
  $('group-run').onclick=()=>task($('group-run'),runServoGroup);
  updateServoGroup();
};
window.updateServoGroup=function(){
  if(!$('group-state'))return;const g=state?.servo_group||{},p=g.protection||{},online=state?.source==='live'&&state?.link?.connected&&g.ready;
  setText('group-state',!online?'主控未连接或固件未提供五路联动':`电芯 ${fmt(g.cell1_v,3)} / ${fmt(g.cell2_v,3)} V · ${g.low_battery?'低电量 / 闪红灯':'电量正常'} · ${p.latched?'已锁定：'+p.reason+' / S'+p.fault_channel:g.enabled?'PWM 已使能':'PWM 已停止'} · 电流阈值 ${(p.current_limit_a||[]).map(v=>fmt(v,2)).join(' / ')} A，持续 ${p.hold_ms} ms`);
  ['group-run','group-configure'].forEach(id=>{$(id).disabled=!online||p.latched||servoGroupRunning||g.enabled;});
  $('group-reset').disabled=!online||!p.latched||g.enabled;
  $('group-stop').disabled=!online;
};
async function runServoGroup(){
  servoGroupRunning=true;updateServoGroup();setText('group-message','正在进行空载小幅联动…');
  try{
    await api('/gcs/api/servos/group',{action:'enable',pulse_us:[1500,1500,1500,1500,1500],lease_ms:1200});
    const points=[1500,1520,1500,1480,1500];
    for(let segment=0;segment<4;segment++)for(let step=0;step<=10;step++){
      if(!servoGroupRunning||page!=='servos')throw Error('联动已停止');
      const pulse=Math.round(points[segment]+(points[segment+1]-points[segment])*step/10);
      await api('/gcs/api/servos/group',{action:'move',pulse_us:Array(5).fill(pulse),lease_ms:1200});
      await new Promise(resolve=>setTimeout(resolve,100));
    }
    setText('group-message','小幅指令已完成；实际机械运动须现场核对');
  }finally{servoGroupRunning=false;try{await api('/gcs/api/servos/group',{action:'stop'});}finally{updateServoGroup();}}
}
window.addEventListener('pagehide',()=>{if(servoGroupRunning)navigator.sendBeacon('/gcs/api/servos/group',new Blob([JSON.stringify({action:'stop'})],{type:'application/json'}));});
