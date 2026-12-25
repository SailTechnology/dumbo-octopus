import { api, notify } from '../api.js';

export function mountDepth(container) {
  const section = document.createElement('section');
  section.className = 'card';
  section.innerHTML = `<h2>压力与相对水深</h2><p class="depth-data notice">等待读取深度传感器</p>
    <div class="actions"><button class="depth-read">读取</button><button class="depth-zero">水面归零</button>
    <label>板端采样率<select class="depth-rate" disabled><option value="5">5 Hz</option><option value="10">10 Hz</option><option value="20" disabled>20 Hz</option><option value="50" disabled>50 Hz</option></select></label>
    <label>水密度 kg/m³<input class="depth-density" type="number" min="100" max="3000" value="1000"></label>
    <button class="depth-config">应用密度</button></div><p class="small">水深以水面归零为参考；此处不执行定深控制。</p>`;
  container.prepend(section);
  let current = null, active = true, writingRate = false;
  const rate = section.querySelector('.depth-rate');

  async function read() {
    current = await api('/gcs/api/depth');
    if (!active) return;
    const d = current.depth || current;
    const rates = Array.isArray(d.rate_hz_options) ? d.rate_hz_options : [5, 10];
    for (const option of rate.options) option.disabled = !rates.includes(Number(option.value));
    rate.value = String(d.rate_hz ?? '');
    rate.disabled = writingRate || d.started !== true || !rates.includes(d.rate_hz);
    const depthCm = Number.isFinite(d.depth_cm) ? d.depth_cm : Number.isFinite(d.depth_m) ? d.depth_m * 100 : Number.isFinite(d.relative_depth_m) ? d.relative_depth_m * 100 : null;
    const address = Number.isInteger(d.i2c_address) ? '0x' + d.i2c_address.toString(16).toUpperCase().padStart(2, '0') : '—';
    const stage = d.last_error_stage && d.last_error_stage !== 'none' ? ` · 错误阶段 ${d.last_error_stage}` : '';
    const measured = Number.isFinite(d.measured_rate_hz) ? ` · 实测 ${d.measured_rate_hz.toFixed(2)} Hz` : '';
    section.querySelector('.depth-data').textContent = `压力 ${d.pressure_pa ?? '—'} Pa · 温度 ${d.temperature_c ?? '—'} °C · 相对水深 ${depthCm === null ? '—' : depthCm.toFixed(2)} cm · ${d.valid === true ? '有效' : d.valid === false ? '无效' : '有效性未知'} · 数据年龄 ${d.age_ms ?? '—'} ms · ${d.zeroed === true ? '已水面归零' : d.zeroed === false ? '未水面归零' : '归零状态未知'} · ${d.transport === 'i2c' ? 'I²C' : d.transport ?? '传输未知'} ${address} ${d.device_ack === true ? 'ACK' : d.device_ack === false ? '无 ACK' : 'ACK 未知'} · PROM ${d.prom_valid === true ? `有效 (${d.prom_crc_read}/${d.prom_crc_calculated})` : d.prom_valid === false ? '无效' : '未知'} · ${d.sample_count ?? '—'} 样本 · 设定 ${d.rate_hz ?? '—'} Hz${measured}${stage}`;
  }
  async function binding() {
    await read();
    const d = current.depth || current;
    if (typeof d.device_id !== 'string' || !Number.isInteger(d.boot_id)) throw Error('深度回读缺少设备身份或启动会话');
    return { device_id: d.device_id, boot_id: d.boot_id };
  }
  rate.onchange = async () => {
    const rate_hz = Number(rate.value);
    const shown = current?.depth || current;
    writingRate = true;
    rate.disabled = true;
    try {
      const id = await binding();
      if (!active || shown?.device_id !== id.device_id || shown?.boot_id !== id.boot_id)
        throw Error('主板会话已改变');
      await api('/gcs/api/depth', { action: 'config', rate_hz, ...id });
    } catch (error) { notify(error.message, true); }
    finally {
      writingRate = false;
      if (active) await read().catch(showError);
    }
  };
  const actions = {
    'depth-read': read,
    'depth-zero': async () => {
      await api('/gcs/api/depth', { action: 'zero', ...await binding() });
      await read(); notify('归零请求已完成');
    },
    'depth-config': async () => {
      const density_kg_m3 = Number(section.querySelector('.depth-density').value);
      if (!Number.isFinite(density_kg_m3) || density_kg_m3 < 100 || density_kg_m3 > 3000) throw Error('密度须在 100～3000 kg/m³');
      await api('/gcs/api/depth', { action: 'config', ...await binding(), density_kg_m3 });
      await read(); notify('深度配置请求已完成');
    }
  };
  for (const [name, action] of Object.entries(actions)) {
    const button = section.querySelector('.' + name);
    button.onclick = async () => {
      try { button.disabled = true; await action(); }
      catch (error) { notify(error.message, true); }
      finally { button.disabled = false; }
    };
  }
  function showError(error) {
    if (active) {
      rate.disabled = true;
      section.querySelector('.depth-data').textContent = '深度读取失败：' + error.message;
    }
  }
  read().catch(showError);
  const timer = setInterval(() => read().catch(showError), 2000);
  return () => { active = false; clearInterval(timer); };
}
