let servoGroupRunning=false;
window.mountServoGroup=function(){
  const panel=document.createElement('section');panel.className='panel';panel.style.marginTop='20px';
  panel.innerHTML=`<div class="panel-body"><h2 class="panel-title">五路空载联动与电流保护</h2><p id="group-state" class="notice">正在读取主控保护状态…</p><div class="page-actions"><label>供电模式 <select id="power-mode"><option value="battery">电池电压显示</option><option value="external_supply">外接电源电压显示</option></select></label>${button('power-mode-apply','应用供电模式')}</div><div class="page-actions"><label>PWM 刷新率 <select id="pwm-rate"><option value="50">50 Hz</option><option value="200">200 Hz · 空载试验</option></select></label>${button('pwm-rate-apply','应用刷新率')}</div><div class="field-grid">${Array.from({length:5},(_,i)=>`<label>S${i} 电流阈值 / A<input id="group-limit-${i}" type="number" min="0" step="any" value="5"></label>`).join('')}<input hidden id="group-hold" value="200"></div><p class="tiny muted">电流保护默认开启，每路 5 A，达到门限即停止 PWM 并锁定。电池模式任意单节到达主板低压门限时停止 PWM，保持 Wi-Fi 连接；电压恢复后须手动解除锁定并重新启动。外接电源模式仅显示总压和提醒。电流采样异常仍单独报告，不能保证此时过流保护有效。</p><div class="page-actions">${button('group-configure','应用电流门限')}${button('group-run','五路 ±20 μs 小幅测试','play','primary')}${button('group-stop','停止全部 PWM')}${button('group-reset','解除故障锁定')}</div><button id="group-protection-toggle" class="button" type="button">切换电流保护</button><p id="group-fault-detail" class="tiny muted"></p><p id="group-message" class="notice"></p></div>`;
  $('main').appendChild(panel);
  $('power-mode').value=state?.servo_group?.power_mode||'battery';
  $('power-mode').onchange=()=>{$('power-mode').dataset.dirty='true';};
  $('power-mode-apply').onclick=()=>task($('power-mode-apply'),async()=>{const mode=$('power-mode').value;const r=await api('/gcs/api/servos/group',{action:'power_mode',mode});if(r.power_mode!==mode)throw Error('供电模式读回不一致');state.servo_group=r;delete $('power-mode').dataset.dirty;setText('group-message',mode==='external_supply'?'外接电源模式已启用；重启恢复电池模式':'电池模式已启用');updateServoGroup();});
  $('pwm-rate').onchange=()=>{$('pwm-rate').dataset.dirty='true';};
  $('pwm-rate-apply').onclick=()=>task($('pwm-rate-apply'),async()=>{const frequency_hz=Number($('pwm-rate').value);const r=await api('/gcs/api/servos/group',{action:'pwm_frequency',frequency_hz});if(r.pwm_frequency_hz!==frequency_hz||r.enabled)throw Error('刷新率或停止状态读回不一致');state.servo_group=r;delete $('pwm-rate').dataset.dirty;setText('group-message',`PWM 刷新率已设为 ${frequency_hz} Hz；重启恢复 50 Hz`);updateServoGroup();});
  for(let i=0;i<5;i++)$('group-limit-'+i).oninput=()=>{$('group-limit-'+i).dataset.dirty='true';};
  $('group-configure').onclick=()=>task($('group-configure'),async()=>{const current_limit_a=Array.from({length:5},(_,i)=>Number($('group-limit-'+i).value));if(current_limit_a.some(v=>!Number.isFinite(v)||v<=0))throw Error('电流门限必须是大于 0 的有限数值');
    const r=await api('/gcs/api/servos/group',{action:'configure',current_limit_a,hold_ms:Number($('group-hold').value)});
    if(current_limit_a.some((v,i)=>Math.abs(v-r.protection?.current_limit_a?.[i])>Math.max(1e-6,Math.abs(v)*1e-6)))throw Error('电流门限读回不一致');
    for(let i=0;i<5;i++)delete $('group-limit-'+i).dataset.dirty;setText('group-message','电流保护已应用');state.servo_group=r;updateServoGroup();});
  $('group-protection-toggle').onclick=()=>task($('group-protection-toggle'),async()=>{
    const enabled=state?.servo_group?.protection?.enabled!==true;
    const r=await api('/gcs/api/servos/group',{action:'current_protection',enabled});
    if(r.protection?.enabled!==enabled)throw Error('电流保护开关读回不一致');
    state.servo_group=r;setText('group-message',enabled?'电流保护已开启':'电流保护已关闭，仅显示电流');updateServoGroup();
  });
  $('group-stop').onclick=()=>task($('group-stop'),async()=>{servoGroupRunning=false;await api('/gcs/api/servos/group',{action:'stop'});setText('group-message','全部 PWM 已停止，舵机电源仍接通');});
  $('group-reset').onclick=()=>task($('group-reset'),async()=>{const r=await api('/gcs/api/servos/group',{action:'reset_fault'});state.servo_group=r;setText('group-message','故障锁定已解除，输出保持关闭');updateServoGroup();});
  $('group-run').onclick=()=>task($('group-run'),runServoGroup);
  updateServoGroup();
};
window.updateServoGroup=function(){
  if(!$('group-state'))return;const g=state?.servo_group||{},p=g.protection||{},online=state?.source==='live'&&state?.link?.connected&&g.ready;
  for(let i=0;i<5;i++){const input=$('group-limit-'+i);if(!input.dataset.dirty&&Number.isFinite(p.current_limit_a?.[i]))input.value=p.current_limit_a[i];}
  const power=g.power_mode==='external_supply'?`外接电源 ${g.supply_valid?fmt(g.pack_v,3)+' V':'采样无效'}`:`电池 ${fmt(g.cell1_v,3)} / ${fmt(g.cell2_v,3)} V`;
  const voltageValid=g.power_mode==='external_supply'?g.supply_valid:g.battery_valid;
  const fault=g.supply_fault;
  setText('group-fault-detail',fault?`最近供电故障：采样 ${fmt(fault.pack_v,3)} V · ADC ${fault.adc_raw} / ${fault.adc_pin_mv} mV · S${fault.servo} 最近电流 ${fmt(fault.current_a,3)} A；电流不一定与故障同时采集。`:'本次上电尚无供电故障采样记录');
  setText('group-state',!online?'主控未连接或固件未提供五路联动':`${power} · ${!voltageValid?'电压采样无效':g.low_battery?'低电压提示':'电压状态正常'} · ${p.latched?'已锁定：'+p.reason+(p.fault_channel<5?' / S'+p.fault_channel:''):g.enabled?'PWM 已使能':'PWM 已停止'} · 电流阈值 ${(p.current_limit_a||[]).map(v=>fmt(v,2)).join(' / ')} A，达到门限即停止`);
  if(!$('power-mode').dataset.dirty && g.power_mode)$('power-mode').value=g.power_mode;
  $('power-mode').disabled=!online||g.enabled;
  if(!$('power-mode-apply').dataset.pending)$('power-mode-apply').disabled=!online||g.enabled;
  const rate=$('pwm-rate'), supported=Array.isArray(g.pwm_frequency_options_hz)
    ? g.pwm_frequency_options_hz.filter(hz=>Number.isInteger(hz)&&hz>0) : [50,200];
  const optionsKey=supported.join(',');
  if(rate.dataset.options!==optionsKey){
    const selected=Number(rate.value);
    rate.replaceChildren(...supported.map(hz=>new Option(hz===50?'50 Hz':`${hz} Hz · 空载试验`,String(hz))));
    rate.dataset.options=optionsKey;
    if(rate.dataset.dirty&&supported.includes(selected))rate.value=String(selected);
    else delete rate.dataset.dirty;
  }
  const rateAvailable=online&&supported.includes(g.pwm_frequency_hz);
  if(!rate.dataset.dirty&&rateAvailable)rate.value=String(g.pwm_frequency_hz);
  rate.disabled=!rateAvailable||g.enabled;
  if(!$('pwm-rate-apply').dataset.pending)$('pwm-rate-apply').disabled=!rateAvailable||g.enabled;
  $('group-run').disabled=!online||p.latched||servoGroupRunning||g.enabled;
  if(!$('group-configure').dataset.pending)$('group-configure').disabled=!online||servoGroupRunning||g.enabled;
  if(!$('group-protection-toggle').dataset.pending){$('group-protection-toggle').disabled=!online||g.enabled;$('group-protection-toggle').textContent=p.enabled?'关闭电流保护':'开启电流保护';}
  if(online&&!p.enabled)setText('group-state','电流保护已关闭，仅显示电流，不按电流门限停机。'+(g.enabled?'PWM 已启用':'PWM 已停止'));
  $('group-reset').disabled=!online||!p.latched||g.enabled;
  $('group-stop').disabled=!online;
};
async function runServoGroup(){
  servoGroupRunning=true;updateServoGroup();setText('group-message','正在进行空载小幅联动…');
  try{
    state.servo_group=await api('/gcs/api/servos/group',{action:'test'});
    setText('group-message','主板执行 4 秒小幅测试，1500±20 μs，到时自动停止；也可手动停止输出。');
  }finally{servoGroupRunning=false;updateServoGroup();}
}
