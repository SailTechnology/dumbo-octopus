import { api, bind, esc, notify } from '../api.js';
import { store, subscribe, fresh } from '../store.js';

const pages = [
  ['wrist', '腕部预演'], ['engineering', '步态与辨识'], ['servos', '舵机与保护'],
  ['optical', '水池光学采样'], ['navigation', '实时定位'], ['force', '三维力监控'],
  ['installation', '永久安装参数'], ['mapping', '三维对照']
];

export function modeLabel(s) {
  if (!fresh()) return '状态未知';
  const protection = s.protection || s.servo_group?.protection || {};
  const sample = s.pool_sample || (Date.now()-(store.poolSampleAt||0)<2500 ? store.poolSample : null) || {};
  if (protection.latched || s.servo_group?.protection?.latched) return '保护已锁定';
  if (['countdown', 'starting', 'recording', 'diagnostic'].includes(sample.state) || s.motion?.pool_sample_ms > 0) return '板载采样中';
  if (s.mode === 'locked') return '保护已锁定';
  if (s.sweep?.active && s.sweep.reason==='air_direction') return '空中校向 S'+s.sweep.servo;
  if (!s.sweep && s.motion?.servo_program?.active && s.motion.servo_program.mode==='air_direction') return '空中校向 S'+s.motion.servo_program.servo;
  if (s.mode === 'sweep' || s.sweep?.active || s.servo_live?.oscillating) return `限位往复 S${s.sweep?.servo ?? s.servo_live?.servo ?? '—'}`;
  if (s.mode === 'motion' || s.motion?.active) return '双鳍步态运行中';
  if (s.mode === 'group') return '五路联动运行中';
  if (s.mode === 'manual' || s.servo_live?.active || s.servo_test?.enabled) return `手动保持 S${s.servo_live?.servo ?? s.servo_test?.servo ?? '—'}`;
  if (s.mode === 'idle') return '待机';
  if (s.motion?.active === false && s.motion?.pwm_enabled === false) return '待机';
  return '模式待确认';
}

function led(rgb, label) {
  const valid = Array.isArray(rgb) && rgb.length === 3 && rgb.every(x => Number.isFinite(x) && x >= 0 && x <= 255);
  return valid ? `<span class="led-dot" title="${label}" style="background:rgb(${rgb.join(',')})"></span>` : `<span title="${label}未知">◌</span>`;
}

export function mountTopbar(host, navigate) {
  host.innerHTML = `<nav aria-label="主导航"><button data-page="motion">池试</button><button data-page="logs">日志</button>
    <select id="tools" aria-label="工具"><option value="">工具</option>${pages.map(([key,label])=>`<option value="${key}">${label}</option>`).join('')}</select></nav>
    <div class="status"><button id="connect">正在搜索主板…</button> <span id="live-status">等待遥测</span></div>
    <span id="stop-status" role="alert"></span>
    <button type="button" class="danger" id="stop" aria-label="急停" title="停止全部 PWM 和运动任务，不切断电源">■ 急停</button>
    <dialog id="connection"><h2>主板连接</h2><div id="found">正在读取发现状态…</div>
    <div class="actions"><button id="scan">搜索主板</button><label>主板地址<input id="board-url" placeholder="http://172.20.10.2"></label>
    <button id="manual">手动连接</button><button id="disconnect">断开</button><button id="close">关闭</button></div>
    <p class="notice">请确认电脑与主板接入同一热点，再检查地址和设备身份。</p></dialog>`;
  host.querySelectorAll('[data-page]').forEach(button => button.onclick = () => navigate(button.dataset.page));
  host.querySelector('#tools').onchange = e => {if(e.target.value)navigate(e.target.value);else navigate('motion');};
  const dialog = host.querySelector('dialog');
  // Modal dialogs make the only stop button inert.
  host.querySelector('#connect').onclick = () => { dialog.show(); void discover(); };
  host.addEventListener('keydown',e=>{if(e.key==='Escape'&&dialog.open)dialog.close();});
  host.querySelector('#close').onclick = () => dialog.close();

  async function discover() {
    try {
      const data = await api('/gcs/api/discovery');
      const rows = data.devices || data.candidates || [];
      host.querySelector('#found').innerHTML = rows.length
        ? rows.map((row, i) => `<p>${esc(row.device_id)} · ${esc(row.url || row.ip)} <button data-device="${i}">连接</button></p>`).join('')
        : '暂无发现结果，可检查热点或手动输入地址。';
      host.querySelectorAll('[data-device]').forEach(button => button.onclick = async () => {
        try {
          const row = rows[Number(button.dataset.device)];
          await api('/gcs/api/connect', { source: 'live', url: row.url || `http://${row.ip}`, device_id: row.device_id });
          notify('连接请求已完成'); dialog.close();
        } catch (error) { notify(error.message, true); }
      });
    } catch (error) { host.querySelector('#found').textContent = error.message; }
  }
  bind(host, 'scan', async () => { await api('/gcs/api/discovery', { action: 'scan' }); await discover(); });
  bind(host, 'manual', async () => {
    const url = host.querySelector('#board-url').value.trim();
    if (!url) throw Error('请填写主板地址');
    await api('/gcs/api/connect', { source: 'live', url }); dialog.close(); notify('连接请求已完成');
  });
  bind(host, 'disconnect', async () => {
    store.cancelPreview?.(); await api('/gcs/api/connect', { source: 'offline' }); dialog.close(); notify('已请求断开');
  });
  // 急停始终接受点击，不使用普通 task 的执行中互斥。
  const stopStatus=host.querySelector('#stop-status');
  let stopRequest=0;
  host.querySelector('#stop').onclick = async () => {
    const request=++stopRequest;
    if(dialog.open)dialog.close();
    const response=api('/gcs/api/stop', {});
    window.dispatchEvent(new Event('trial-stop'));
    store.cancelPreview?.();
    stopStatus.textContent='等待急停回执';
    try {
      const result=await response;
      if(request!==stopRequest)return;
      stopStatus.textContent=result.ok===true&&result.pwm_stopped===true?'':'主板停机未确认';
      notify(result.message || '急停请求已返回，请核实 PWM 状态',!!stopStatus.textContent);
    } catch (error) {
      if(request!==stopRequest)return;
      stopStatus.textContent='急停未确认';
      notify('急停未确认：' + error.message, true);
    }
  };
  function update() {
    const s = store.state, link = s.link || {}, p = s.power || {}, group = s.servo_group || {}, leds = s.status_leds || s.leds || {};
    const live = fresh();
    host.querySelector('#tools').value=pages.some(([id])=>id===store.page)?store.page:'';
    host.querySelectorAll('[data-page]').forEach(b => b.classList.toggle('active', b.dataset.page === store.page));
    host.querySelector('#connect').textContent = live ? `已连接 · ${link.device_id || '主板'}` : '连接主板';
    host.querySelector('#connect').title=live?link.url||'主板连接':'离线或遥测过期';
    const powerMode = group.power_mode ?? p.mode ?? (p.external_supply === true ? 'external_supply' : p.external_supply === false ? 'battery' : null);
    const cell1 = group.cell1_v ?? p.cell_v?.[0], cell2 = group.cell2_v ?? p.cell_v?.[1];
    const voltage = !live ? '电源未知' : powerMode === 'external_supply'
      ? `外接电源 ${(group.supply_valid ?? p.supply_valid) ? (group.pack_v ?? p.pack_v) : '—'} V`
      : (group.battery_valid ?? p.battery_valid) ? `电池 ${group.pack_v ?? p.pack_v ?? '—'} V (${cell1 ?? '—'} / ${cell2 ?? '—'} V)`
      : `电源 ${p.pack_v ?? '—'} V · 单节未知`;
    const rtt = Number.isFinite(s.transport?.mean_rtt_ms) ? s.transport.mean_rtt_ms : '—';
    if(store.page==='motion'||store.page==='wrist'){
      host.querySelector('#live-status').textContent=live?voltage+' · '+rtt+' ms':'离线';
      return;
    }
    host.querySelector('#live-status').innerHTML = `${esc(modeLabel(s))} · ${esc(voltage)} · 电流 ${esc(live ? p.total_current_a ?? '—' : '—')} A · RTT ${esc(rtt)} ms · ${esc(live ? link.rssi_dbm ?? '—' : '—')} dBm · 板载 ${led(live ? leds.onboard_rgb : null, '板载灯')} 外灯 ${led(live ? leds.external_rgb : null, '外接灯')}`;
  }
  subscribe(update); setInterval(update, 1000); update(); return update;
}
