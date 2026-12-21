import './unified-motion.js';

// Body coordinates: +X toward the eyes, +Y left, +Z up. Side 1 is at -Y.
export const joints = ['A1', 'B1', 'A2', 'B2'];
export const names = ['右 Roll', '右 Flap', '左 Roll', '左 Flap'];
// Controller archive metadata is distinct from the CAD neutral reference in r66.json.
export const archive = {
  model_reference_id: 'R66-archive-10mm-bare-unified-20261214',
  model_reference_sha256: 'af5d8d4fa720836925cc47700e019c70da9ba76bb5df0d720801e4fb9b5b9e17',
  geometry_inventory_sha256: 'edc66c2326350d4500475dcf49710facbba60712ab67281d3158571fa1ca8d50',
  motion_source_sha256: '8d1ca8bc4c0b8886d01cc0d9880ea1bc9137d085fa02e42b7e276484642f0443'
};
const matchesArchive = data => Object.entries(archive).every(([k, v]) => data?.[k] === v);
export const bench = () => [1, 0, 4, 3].map((channel, i) => ({
  channel, sign: 1, center: 1500, span: 1000, degrees: i % 2 ? 60 : 90
}));
const vector = (a, n) => Array.isArray(a) && a.length === n && a.every(Number.isFinite);
const inRange = (x, min, max) => Number.isFinite(x) && min <= x && x <= max;

export function validMap(rows) {
  return Array.isArray(rows) && rows.length === 4 && rows.every((r, i) =>
    r && Number.isInteger(r.channel) && inRange(r.channel, 0, 4) && [-1, 1].includes(r.sign) &&
    inRange(r.center, 1, 4096) && Number.isInteger(r.span) && inRange(r.span, 1, 2048) &&
    (i % 2 ? inRange(r.degrees, 0.5, 180) : r.degrees === 90)) &&
    new Set(rows.map(r => r.channel)).size === 4;
}

export function boardMap(c) {
  if (!c || !vector(c.channel, 4) || !vector(c.direction, 4) || !vector(c.center_us, 5) ||
      !vector(c.trim_us, 5) || !vector(c.pwm_half_span_us, 4) || !Number.isFinite(c.flap_total_deg)) return null;
  const rows = c.channel.map((channel, i) => ({
    channel, sign: c.direction[i], center: c.center_us[channel] + c.trim_us[channel],
    span: c.pwm_half_span_us[i], degrees: i % 2 ? c.flap_total_deg / 2 : 90
  }));
  return validMap(rows) ? rows : null;
}

export function decode(pulses, rows) {
  return rows.map(({channel, center, sign, span, degrees}) => {
    const pwm = pulses?.[channel];
    return inRange(pwm, 1, 4096) ? (pwm - center) * sign * degrees / span : null;
  });
}

export function identity(m) {
  if (!m?.device_id || ![m.boot_id, m.session_id, m.parameter_revision].every(Number.isInteger) ||
      typeof m.active !== 'boolean' || typeof m.pwm_enabled !== 'boolean') return null;
  return [m.device_id, m.boot_id, m.session_id, m.parameter_revision, m.active, m.pwm_enabled].join('/');
}

export function liveIdentity(s, elapsed = 0) {
  const m = s.motion, l = s.link;
  if (s.source !== 'live' || l?.connected !== true || !l.device_id || !m?.fresh ||
      l.device_id !== m.device_id || !Number.isInteger(m.boot_id) || !Number.isInteger(m.parameter_revision) ||
      ![l.age_ms, m.receive_age_ms].every(age => Number.isFinite(age) && age >= 0 && age + elapsed < 2500)) return null;
  return identity(m);
}

// Same symmetric clamp as motion_control.h. Never use the editable preview
// or a pulse-derived angle to generate the expected controller output.
export function compareOutput({rows, pulses, reference, logical, limits}) {
  if (!rows || !reference) return [];
  return rows.map(({channel, center, sign, span, degrees}, i) => {
    const fromAngle = reference[i] * span / degrees;
    const demand = logical ? logical[i] : fromAngle;
    const bound = limits ? limits[i] : span;
    const expected = center + sign * Math.min(bound, Math.max(-bound, demand));
    const actual = pulses[channel];
    const delta = Number.isFinite(actual) ? actual - expected : null;
    return {channel, sign, expected, actual, delta, clipped: Math.abs(demand) > bound,
      mismatch: Math.abs(demand - fromAngle) > .001,
      ok: delta !== null && Math.abs(delta) <= .501 && Math.abs(demand - fromAngle) <= .001};
  });
}

export function liveFrame(m, binding) {
  if (!binding || identity(m) !== binding || m.protocol !== 'dumbo_motion_v1' ||
      !Number.isInteger(m.server_ms) || !Number.isInteger(m.updated_ms) ||
      m.updated_ms > m.server_ms || !Number.isInteger(m.ticks)) throw Error('控制器快照已失效');
  if (!m.pwm_enabled) return null;
  if (!Array.isArray(m.pulse_us) || m.pulse_us.length !== 5 ||
      !m.pulse_us.every(p => p === null || inRange(p, 0, 4096))) throw Error('控制器 PWM 字段缺失');
  const pulses = m.pulse_us.map(p => p || null);
  const rows = boardMap(m.config);
  const frame = {pulses, rows, time: m.server_ms, ticks: m.ticks, device: m.device_id, session: m.session_id};
  if (!m.active) return frame;
  if (m.server_ms - m.updated_ms > 100) throw Error('运动输出快照超过 100 ms');
  if (!rows || !vector(m.logical_us, 4) || !vector(m.config.min_us, 5) || !vector(m.config.max_us, 5)) {
    throw Error('缺少控制器逻辑输出或有效安装参数');
  }
  const limits = rows.map(r => Math.min(r.span, r.center - m.config.min_us[r.channel],
    m.config.max_us[r.channel] - r.center));
  if (limits.some(x => x < 0)) throw Error('控制器限幅无效');
  const unified = m.config.controller_id === 3 && m.config.stabilize === true;
  if (m.unified_active !== unified || (unified && (!vector(m.gait_angles_deg, 4) || !inRange(m.ramp, 0, 1)))) {
    throw Error('缺少当前控制周期的步态角或渐入系数');
  }
  const reference = unified ? m.gait_angles_deg.map(a => a * m.ramp) :
    rows.map((r, i) => m.logical_us[i] * r.degrees / r.span);
  return {...frame, reference, limits, logical: m.logical_us, unified, ramp: m.ramp,
    unknownReference: unified && !matchesArchive(m)};
}

export const poolMap = () => bench().map(r => ({...r, sign: -1}));

export const presets = {
  C001: [0, 0], C032: [-.3, 0], C033: [.3, 0], C070: [0, -.3], C071: [0, .3]
};

export function exampleFrame(code, time) {
  const [w, dw] = presets[code];
  const phase = time * Math.PI / 500;
  const reference = globalThis.UnifiedMotion.angles([1, w, 0, dw, 0, 0, 0, 0, 45, -30, 40, 0], phase);
  const rows = poolMap();
  const pulses = Array(5).fill(null);
  rows.forEach((r, i) => {
    pulses[r.channel] = Math.round(r.center + r.sign * reference[i] * r.span / r.degrees);
  });
  return {time, pulses, rows, reference};
}

export function parseLog(text) {
  const lines = text.trim().split(/\r?\n/);
  const header = JSON.parse(lines[0]);
  if (header?.kind !== 'dumbo_board_movement_log' || header.schema !== 1 ||
      header.pwm_semantics !== 'commanded_pulse_us_not_measured_angle' ||
      !matchesArchive(header)) {
    throw Error('需要 R66 统一控制的板载运动日志（JSONL）');
  }
  const frames = [], configs = new Map(), maps = new Map(), timing = new Map(), fast = new Set();
  // Events can arrive after samples in a paginated export.
  for (const line of lines.slice(1)) {
    if (!line.includes('water_timing') && !line.includes('water_setup')) continue;
    const v = JSON.parse(line);
    if (v.type !== 'event') continue;
    const data = Object.fromEntries(v.detail.split(' ').map(kv => kv.split('=')));
    const id = Number(data.session);
    if (v.action === 'water_setup' && data.strategy === 'r66-fast-v1') fast.add(id);
    if (v.action !== 'water_timing') continue;
    if (timing.has(id) || v.result !== 0 || data.timing !== 'phase-v1' ||
        !inRange(Number(data.stroke_ratio), 1, 2)) throw Error('快拍倍率记录无效');
    timing.set(id, Number(data.stroke_ratio));
  }
  for (let n = 1; n < lines.length; n++) {
    const v = JSON.parse(lines[n]);
    // movement_log.c stores mapping events separately from the sample ring.
    if (v.type === 'event' && ['motion_config', 'motion_mapping'].includes(v.action)) {
      const fields = Object.fromEntries(v.detail.split(' ').map(kv => kv.split('=')));
      const session = Number(fields.session);
      if (v.action === 'motion_config') {
        configs.set(session, Number(fields.rev));
      } else {
        const list = key => fields[key]?.split('/').map(Number);
        const rows = boardMap({channel:list('ch'), direction:list('dir'), center_us:list('center'),
          trim_us:[0,0,0,0,0], pwm_half_span_us:list('span'), flap_total_deg:Number(fields.flap)});
        if (!rows || !Number.isInteger(session)) throw Error('日志映射字段无效');
        maps.set(session, rows);
      }
      continue;
    }
    if (v.type !== 'sample' || v.controller_id !== 3 || (v.flags & 3) !== 3) continue;
    const ramp = v.ramp?.[0];
    if (!Number.isFinite(v.uptime_ms) || !Number.isInteger(v.seq) || !Number.isInteger(v.session) ||
        !vector(v.gait_parameters, 12) || !Number.isFinite(v.phase_rad) || !inRange(ramp, 0, 1) ||
        !Array.isArray(v.pwm_us) || v.pwm_us.length !== 5 ||
        !v.pwm_us.every(p => p === null || inRange(p, 1, 4096)) ||
        (frames.length && (v.uptime_ms < frames.at(-1).time || v.seq <= frames.at(-1).seq))) {
      throw Error('运动日志第 ' + (n + 1) + ' 行数据或顺序无效');
    }
    // A log contains same-sample gait, phase and ramp. This independent reference
    // also preserves irregular PWM frames instead of forcing a perfect match.
    if (fast.has(v.session) !== timing.has(v.session)) throw Error('快拍任务与倍率记录不符');
    const reference = globalThis.UnifiedMotion.angles(v.gait_parameters, v.phase_rad, timing.get(v.session)).map(x => x * ramp);
    if (!vector(reference, 4)) throw Error('步态角无效');
    frames.push({seq: v.seq, session: v.session, revision: v.revision, device: header.device_id, time: v.uptime_ms,
      pulses: v.pwm_us, reference});
  }
  if (!frames.length) throw Error('未找到启用 PWM 的统一控制样本');
  for (const f of frames) {
    f.rows = Number.isInteger(f.revision) && configs.get(f.session) === f.revision ? maps.get(f.session) : null;
  }
  return frames;
}
