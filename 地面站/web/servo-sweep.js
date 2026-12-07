'use strict';
(() => {
  let timer = null, sending = false;
  const seconds = () => {
    const value = Number($('servo-sweep-seconds').value);
    if (!Number.isFinite(value) || value < .02) throw Error('单程时间至少为 0.02 秒');
    return value;
  };
  function summary(value) {
    setText('servo-sweep-period', `一个往返 ${fmt(2*value,2)} 秒 · ${fmt(1/(2*value),2)} Hz`);
  }
  async function changeSpeed() {
    clearTimeout(timer); timer = null;
    const session = state?.servo_live;
    if (!session?.active || !session.oscillating || session.servo !== selectedServo) return;
    if (sending) { timer = setTimeout(changeSpeed,150); return; }
    sending = true;
    try {
      const result = await api('/gcs/api/servos/live', {action:'sweep_speed',servo:session.servo,
        id:session.id, half_period_s:seconds()});
      if (state.servo_live?.active && state.servo_live.id === result.id) state.servo_live = result;
    } catch (error) { toast(error.message,true); }
    finally { sending = false; updateServoSweep(); }
  }
  function edit(value) {
    $('servo-sweep-seconds').value = value;
    $('servo-sweep-speed').value = value;
    summary(Number(value));
    clearTimeout(timer);
    if (state?.servo_live?.oscillating) timer = setTimeout(changeSpeed,150);
  }
  function mountServoSweep(section) {
    const box = document.createElement('section');
    box.className = 'servo-sweep-box';
    box.innerHTML = `<div class="servo-sweep-heading"><div><h3>限位间往复摆动</h3><p>使用舵机读回的最小、最大限位，从中位起步。</p></div><div class="page-actions">${button('servo-sweep-start','开始摆动','play','primary')}${button('servo-sweep-stop','停止摆动','stop','danger')}</div></div><div class="servo-sweep-speed"><label>单程用时 / 秒<input id="servo-sweep-seconds" type="number" min="0.02" step="0.1" value="2" aria-label="往复摆动单程用时"></label><div><input id="servo-sweep-speed" type="range" min="0.2" max="10" step="0.1" value="2" aria-label="往复摆动速度"><div class="servo-sweep-scale"><span>快</span><span>慢</span></div></div></div><p id="servo-sweep-period" class="tiny muted"></p><p id="servo-sweep-status" role="status">单程用时越短，摆动越快。主板独立执行，点击停止结束；关闭页面不会停止摆动。</p>`;
    section.querySelector('.live-feedback').before(box);
    $('servo-sweep-speed').oninput = e => edit(e.target.value);
    $('servo-sweep-seconds').oninput = e => { if (e.target.value !== '') edit(e.target.value); };
    $('servo-sweep-seconds').onchange = () => { try { summary(seconds()); changeSpeed(); } catch(e) { toast(e.message,true); } };
    $('servo-sweep-start').onclick = () => task($('servo-sweep-start'),async () => {
      clearTimeout(timer); timer = null;
      const result = await api('/gcs/api/servos/live', {action:'oscillate',servo:selectedServo,half_period_s:seconds()});
      ownedLiveId = result.id; liveGeneration++; liveMessage = '';
      state = await api('/gcs/api/state');
      workspace = await api('/gcs/api/workspace');
      servoDraft.channels[selectedServo].parameters = {...result.parameters};
      for (const [key,value] of Object.entries(result.parameters)) if ($('servo-form').elements[key]) $('servo-form').elements[key].value = value;
      syncLiveSliders(); drawReadback(); updateServoLive();
    });
    $('servo-sweep-stop').onclick = () => task($('servo-sweep-stop'),async () => {
      clearTimeout(timer); timer = null;
      await stopServoLive(); state = await api('/gcs/api/state');
      liveMessage = '往复摆动已停止'; updateServoLive();
    });
    summary(2); updateServoSweep();
  }
  function updateServoSweep() {
    if (!$('servo-sweep-start')) return;
    const s = state?.servo_live || {}, active = !!s.active && !!s.oscillating;
    if (!$('servo-sweep-start').dataset.pending) $('servo-sweep-start').disabled = !!s.active || !!state?.flap_center?.active || !state?.link?.connected || !!window.isPtkBusy?.();
    if (!$('servo-sweep-stop').dataset.pending) $('servo-sweep-stop').disabled = !active;
    const other = !!s.active && (!active || s.servo !== selectedServo);
    $('servo-sweep-seconds').disabled = other; $('servo-sweep-speed').disabled = other;
    if (active) {
      if (!timer && !sending && !['servo-sweep-seconds','servo-sweep-speed'].includes(document.activeElement?.id)) {
        $('servo-sweep-seconds').value = s.half_period_s; $('servo-sweep-speed').value = s.half_period_s;
        summary(s.half_period_s);
      }
      setText('servo-sweep-status',s.command_uncertain || s.telemetry_fresh===false
        ? '通信状态待确认；主板任务可能仍在运行，恢复连接后读取状态。'
        : `S${s.servo} 往复中 · 限位 ${s.parameters.min_angle}～${s.parameters.max_angle} · 指令位置 ${fmt(s.sweep_position,0)}`);
    } else if (s.output_error) {
      setText('servo-sweep-status',`摆动已中止：${s.output_error}${s.stop_confirmed===false?'；主板停止尚未确认':''}`);
    } else setText('servo-sweep-status', '点击开始后持续往复，点击停止结束；关闭页面不会停止摆动。');
  }
  window.mountServoSweep = mountServoSweep;
  window.updateServoSweep = updateServoSweep;
})();
