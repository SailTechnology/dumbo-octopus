import {notify} from '../api.js';
import {store, subscribe} from '../store.js';
import {bench, boardMap, compareOutput, decode, exampleFrame, joints, liveFrame, liveIdentity, names, parseLog, poolMap, validMap} from '../fin-mapping.js';
import {mountScene} from '../fin-scene.js';
import {symbols} from '../vendor/r66-three.js';

const icon = name => `<svg width="17" height="17" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${symbols[name].map(([tag, attrs]) => `<${tag} ${Object.entries(attrs).map(([k,v])=>`${k}="${v}"`).join(' ')}/>`).join('')}</svg>`;
const tool = (id, symbol, title) => `<button id="${id}" title="${title}" aria-label="${title}">${icon(symbol)}</button>`;
const angle = x => Number.isFinite(x) ? (x >= .05 ? '+' : '') + (Math.abs(x) < .05 ? 0 : x).toFixed(1) + '°' : '—';
const segment = (key, items) => `<div class="mf-segment">${Object.entries(items).map(([value, label], i) =>
  `<button data-${key}="${value}" aria-pressed="${!i}">${label}</button>`).join('')}</div>`;
const axisName = i => `<strong>${joints[i]}</strong> ${names[i]}`;
const fields = (r, i) => `<tr data-edit="${i}"><td>${axisName(i)}</td>
  <td><select aria-label="${joints[i]} 通道" data-field="channel">${[0,1,2,3,4].map(c =>
    `<option value="${c}">S${c}</option>`).join('')}</select></td>
  <td><button data-field="sign" aria-label="${joints[i]} 方向" title="正角度对应的 PWM 方向"></button></td>
  <td><input aria-label="${joints[i]} 零点" data-field="center" type="number" min="1" max="4096" step="any"></td>
  <td><input aria-label="${joints[i]} 半行程" data-field="span" type="number" min="1" max="2048" step="1"></td></tr>`;

function markup() {
  return `<div class="mf-heading"><h1>双鳍三维对照</h1>
    ${segment('source', {live:'主板实时', log:'池试回放', demo:'离线步态'})}
    <a href="#motion" target="_blank" rel="noopener">运动与步态 ↗</a>
  </div>
  <div class="mf-layout">
    <div class="mf-main">
      <div class="mf-toolbar">
        ${segment('layer',{both:'叠加',reference:'仅参考',preview:'仅预览'})}
        <div class="mf-tools">
          <select id="mf-view" aria-label="观察视角"><option value="iso">轴测</option><option value="front">正视</option><option value="top">俯视</option><option value="rear">后视</option></select>
          ${tool('mf-in','ZoomIn','放大')}${tool('mf-out','ZoomOut','缩小')}${tool('mf-home','RotateCcw','复位视角')}
        </div>
      </div>
      <div class="mf-scene">
        <canvas id="mf-canvas" aria-label="R66 关节模型"></canvas>
        <span class="mf-side">右鳍 · A1 / B1</span><span class="mf-side">左鳍 · A2 / B2</span>
        <span class="mf-legend"><b id="mf-ref-name">几何零位</b><b>PWM 反算</b></span>
        <div class="mf-model">R66 · 66 × 42 × 1 mm</div>
        <canvas id="mf-compass" width="160" height="160" aria-hidden="true"></canvas>
        <div id="mf-error" role="status">正在载入本地模型…</div>
      </div>
      <div class="mf-transport">
        <div class="mf-line"><strong id="mf-status"></strong><span id="mf-time"></span>
          <button id="mf-jump" class="different" title="定位下一处控制器输出偏差" hidden></button>
          <button id="mf-freeze">${icon('Snowflake')}冻结</button></div>
        <div class="mf-line" id="mf-file" hidden>
          <select id="mf-log" aria-label="回放数据"><option value="builtin">12 月 15 日 · 前进试验 · 50 Hz</option></select>
          <button id="mf-open">${icon('FolderOpen')}本地日志</button><input type="file" hidden id="mf-logfile" accept=".jsonl">
        </div>
        <div class="mf-line" id="mf-wave" hidden>
          <select id="mf-preset" aria-label="离线工况"><option>C001 基准</option><option>C032 共同变速 −0.30</option><option>C033 共同变速 +0.30</option><option>C070 差动 −0.30</option><option>C071 差动 +0.30</option></select>
          <span>1 Hz · 模拟池试输出</span>
        </div>
        <div id="mf-player" hidden>
          ${tool('mf-prev','StepBack','上一帧')}${tool('mf-play','Play','播放')}${tool('mf-next','StepForward','下一帧')}
          <input id="mf-seek" type="range" min="0" max="199" step="1" value="0" aria-label="回放帧">
          <select id="mf-speed" aria-label="播放速度"><option value=".1">0.1×</option><option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1" selected>1×</option></select>
        </div>
        <div id="mf-note"></div>
      </div>
    </div>
    <div class="mf-panel">
      <div class="mf-line"><h2 id="mf-title">控制器输出</h2><span id="mf-check"></span></div>
      <table class="mf-values"><thead><tr><th>关节</th><th>通道</th><th>指令角</th><th>应发 μs</th><th>回报 μs</th><th>偏差 μs</th></tr></thead>
        <tbody>${joints.map((j,i)=>`<tr data-output="${j}"><td>${axisName(i)}</td><td></td><td></td><td></td><td></td><td></td></tr>`).join('')}</tbody>
      </table>
      <div id="mf-pulses"></div>
      <div id="mf-flags"></div>
      <div class="mf-line"><h2>角度对照</h2><span id="mf-count"></span></div>
      <table class="mf-values"><thead><tr><th>关节</th><th>PWM · μs</th><th>参考角</th><th>反算角</th><th>角度差</th></tr></thead>
        <tbody>${joints.map((j,i)=>`<tr data-axis="${j}"><td>${axisName(i)}</td><td></td><td></td><td></td><td></td></tr>`).join('')}</tbody>
      </table>
      <div class="mf-line mf-edit-head"><h2>映射预览</h2><span>仅本页 · 不下发</span>
        ${tool('mf-import','Upload','载入预览 JSON')}${tool('mf-export','Download','导出预览 JSON')}
        <input id="mf-config" type="file" hidden accept=".json">
      </div>
      <div class="mf-actions"><button id="mf-bench">台架正向</button><button id="mf-board">主板映射</button>
        <button id="mf-invert">${icon('ArrowDownUp')}四轴反向</button></div>
      <table class="mf-edit"><thead><tr><th>关节</th><th>通道</th><th>正角 PWM</th><th>零点 μs</th><th>半程 μs</th></tr></thead>
        <tbody>${bench().map(fields).join('')}</tbody>
      </table>
      <div class="mf-line mf-calibration"><span>Roll ±90°</span><label>Flap 总角 °<input type="number" min="1" max="360" step="any" id="mf-flap"></label></div>
      <div id="mf-warning" role="status"></div>
      <div class="mf-caption">+X 朝眼 · +Y 向左 · +Z 向上<br>PWM 为输出指令，机械中位和带载角度待实测。</div>
    </div>
  </div>`;
}

export function mount(root) {
  root.className = 'fin-mapping';
  root.innerHTML = markup();
  const $ = id => root.querySelector('#mf-' + id);
  const edits = [...root.querySelectorAll('[data-edit]')];
  const values = [...root.querySelectorAll('[data-axis]')];
  const outputs = [...root.querySelectorAll('[data-output]')];
  let source = 'live', layer = 'both', frame = null, rows = bench(), scene = null;
  let bound = null, frozen = false, disposed = false, requested = null, follow = true;
  let generation = 0, sampled = 0, lastRequest = -Infinity;
  let frames = [], imported, builtin, cursor = 0, playback = 0, epoch = 0, lastDraw = '';
  let discrepancies = [];
  const boardPreset = () => source === 'live' ? bound?.rows : frame?.rows;

  function renderOutput(reference) {
    const checks = frame ? compareOutput(frame) : [];
    const mismatches = checks.filter(c => !c.ok);
    const assumed = source === 'log' && $('log').value !== 'builtin';
    $('title').textContent = source === 'live' ? '控制器输出' : source === 'demo' ? '模拟输出' :
      assumed ? '日志映射估算' : '板载输出复算';
    $('check').textContent = !checks.length ? (frame ? (frame.reference ? '缺少会话映射' : '仅 PWM') : '等待数据') :
      mismatches.length ? `${mismatches.length} 轴待核对` : '4 轴偏差 ≤ 0.501 μs';
    $('check').classList.toggle('different', !!mismatches.length);
    const flags = [];
    for (const [i, tr] of outputs.entries()) {
      const c = checks[i], r = frame?.rows?.[i] || boardPreset()?.[i];
      tr.cells[1].textContent = r ? `S${r.channel} ${r.sign > 0 ? '↑' : '↓'}` : '—';
      tr.cells[2].textContent = angle(reference[i]);
      tr.cells[3].textContent = c ? c.expected.toFixed(2) : '—';
      tr.cells[4].textContent = frame?.pulses[r?.channel] ?? '—';
      tr.cells[5].textContent = Number.isFinite(c?.delta) ? c.delta.toFixed(3) : '—';
      tr.classList.toggle('different', !!c && !c.ok);
      if (c?.clipped) flags.push(joints[i] + ' 限幅');
      if (c?.mismatch) flags.push(joints[i] + ' 指令角与逻辑量不符');
      if (c && c.delta === null) flags.push(joints[i] + ' 缺 PWM');
    }
    if (frame?.rows?.some((r,i) => r.channel !== bench()[i].channel)) flags.push('通道顺序与 R66 台架不同，左右按模型逻辑轴标记');
    if (frame?.unknownReference) flags.push('控制器运动参考与 R66 存档不一致，模型仅示意');
    $('flags').textContent = flags.join(' · ');
    $('ref-name').textContent = !reference.length ? '几何零位' : source === 'log' ? '日志复算' :
      source === 'demo' ? '模拟角' : frame.unified ? '控制器指令' : '逻辑输出';
    $('ref-name').classList.toggle('neutral', !reference.length);
  }

  function render() {
    const pulses = frame?.pulses || [];
    const candidate = rows && (!follow || boardPreset()) ? decode(pulses, rows) : [];
    const reference = frame?.reference || [];
    renderOutput(reference);
    const diff = candidate.map((a,i) => Number.isFinite(a) && Number.isFinite(reference[i]) ? a - reference[i] : null);
    const available = diff.filter(Number.isFinite);
    const count = available.filter(x => Math.abs(x) > .1).length;
    $('count').textContent = available.length ? `${count} / ${available.length} 轴相差 > 0.1°` : '暂无可比指令';
    $('count').classList.toggle('different', count > 0);
    $('pulses').textContent = Array.from({length:5}, (_, i) => `S${i}  ${pulses[i] ?? '—'}`).join('   ');
    $('board').disabled = !boardPreset();
    $('board').textContent = source === 'live' ? '主板映射' : source === 'log' && $('log').value !== 'builtin' ? '日志映射' : '池试映射';
    $('board').classList.toggle('active', follow && !!boardPreset());
    $('bench').classList.toggle('active', !follow && !!rows && bench().every((r,i) =>
      Object.keys(r).every(k => r[k] === rows[i][k])));
    $('export').disabled = $('invert').disabled = !rows;
    $('warning').textContent = !rows ? '各轴须使用不同通道，零点和行程须有效。' :
      frame && follow && !boardPreset() ? '当前配置缺失，自动反算已暂停。' :
      frame && candidate.some(v => v == null) ? '缺少 PWM 的关节以几何零位示意，差值留空。' : '';
    for (const [i, tr] of values.entries()) {
      const ch = rows?.[i].channel;
      tr.cells[1].textContent = ch == null ? '—' : `S${ch}  ${pulses[ch] ?? '—'}`;
      tr.cells[2].textContent = angle(reference[i]);
      tr.cells[3].textContent = angle(candidate[i]);
      tr.cells[4].textContent = angle(diff[i]);
      tr.cells[4].classList.toggle('different', Math.abs(diff[i]) > .1);
    }
    const key = JSON.stringify([layer, reference, candidate]);
    if (scene && key !== lastDraw) {
      scene.update(reference, candidate, layer);
      lastDraw = key;
    }
  }

  function setRows(map, track = false) {
    if (!validMap(map) || map[1].degrees !== map[3].degrees) throw Error('映射预览格式无效');
    rows = structuredClone(map);
    edits.forEach((tr, i) => {
      tr.querySelectorAll('[data-field]').forEach(e => { e.value = rows[i][e.dataset.field]; });
    });
    $('flap').value = rows[1].degrees * 2;
    readRows(track);
  }

  function readRows(track = false) {
    follow = track === true;
    const next = edits.map((tr, i) => {
      const r = {degrees: i % 2 ? $('flap').valueAsNumber / 2 : 90};
      tr.querySelectorAll('[data-field]').forEach(e => {
        r[e.dataset.field] = e.type === 'number' ? e.valueAsNumber : Number(e.value);
        if (e.dataset.field === 'sign') {
          e.textContent = r.sign === 1 ? '↑ +1' : '↓ −1';
          e.classList.toggle('negative', r.sign === -1);
        }
      });
      return r;
    });
    rows = validMap(next) ? next : null;
    render();
  }

  for (const tr of edits) {
    tr.oninput = readRows;
    const sign = tr.querySelector('button');
    sign.onclick = () => { sign.value = -Number(sign.value); readRows(); };
    const channel = tr.querySelector('select');
    channel.onchange = () => { readRows(); };
  }
  $('flap').oninput = readRows;
  $('bench').onclick = () => setRows(bench());
  $('board').onclick = () => setRows(boardPreset(), true);
  $('invert').onclick = () => setRows(rows.map(r => ({...r, sign: -r.sign})));
  $('export').onclick = () => {
    const json = JSON.stringify({kind:'r66_mapping_preview', version:1, axes:joints, rows}, null, 2);
    const a = document.createElement('a');
    a.download = 'R66-映射预览.json';
    a.href = URL.createObjectURL(new Blob([json], {type:'application/json'}));
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  };
  $('import').onclick = () => $('config').click();
  $('config').onchange = async e => {
    try {
      const file = e.target.files[0];
      if (!file) return;
      if (file.size > 32768) throw Error('预览文件过大');
      const data = JSON.parse(await file.text());
      if (disposed) return;
      if (data.kind !== 'r66_mapping_preview' || data.version !== 1 ||
          JSON.stringify(data.axes) !== JSON.stringify(joints)) throw Error('需要 R66 映射预览文件');
      setRows(data.rows);
    } catch (error) { notify(error.message, true); }
    finally { e.target.value = ''; }
  };

  function status(text, time = '') {
    $('status').textContent = text;
    $('time').textContent = time;
  }

  function discard(message) {
    frame = null;
    frozen = false;
    $('freeze').disabled = true;
    $('freeze').innerHTML = icon('Snowflake') + '冻结';
    status(message);
    render();
  }

  const binding = () => liveIdentity(store.state, Math.max(0, Date.now() - store.updated));
  function invalidate() {
    ++generation;
    requested?.abort();
    bound = null;
  }

  // Compact telemetry only revokes a stale binding. Values for both layers
  // come from the same full GET, including the installation configuration.
  async function poll() {
    if (disposed || source !== 'live' || document.hidden) return;
    const id = binding(), now = performance.now();
    if (id !== bound?.id && (id || bound)) {
      invalidate();
      bound = id ? {id, rows: boardMap(store.state.motion.config)} : null;
      discard(id ? '等待完整输出' : '主板离线或遥测过期');
      if (follow && bound?.rows) setRows(bound.rows, true);
    }
    if (!id || frozen) return;
    if (!store.state.motion.pwm_enabled) {
      status('PWM 已关闭 · 几何零位');
      return;
    }
    if (frame && now - sampled > 1500) discard('控制器快照过期');
    if (requested || now - lastRequest < 240) return;
    const token = generation;
    const controller = requested = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 1500);
    lastRequest = now;
    try {
      const response = await fetch('/gcs/api/mapping', {cache:'no-store', signal:controller.signal});
      const m = await response.json();
      if (disposed || token !== generation || id !== binding() || frozen) return;
      if (!response.ok) throw Error(m.error || '读取输出失败');
      if (performance.now() - now > 1500 || m.server_ms <= (bound.time ?? -1)) throw Error('控制器快照过期');
      frame = liveFrame(m, id);
      sampled = now;
      bound.time = m.server_ms;
      bound.rows = frame.rows;
      if (follow && frame.rows && JSON.stringify(frame.rows) !== bound.key) {
        setRows(frame.rows, true);
        bound.key = JSON.stringify(frame.rows);
      }
      $('freeze').disabled = false;
      const mode = !frame.reference ? '仅 PWM' : frame.unified ? `统一控制 · 渐入 ${(frame.ramp * 100).toFixed(0)}%` : '逻辑输出';
      status('实时 · ' + mode, `${frame.device} · 会话 ${frame.session} · tick ${frame.ticks} · ${frame.time} ms`);
      render();
    } catch (error) {
      if (!disposed && token === generation && !frozen) discard(controller.signal.aborted ? '读取控制器超时' : error.message);
    } finally {
      clearTimeout(timeout);
      if (requested === controller) requested = null;
    }
  }

  $('freeze').onclick = () => {
    if (!frame) return;
    frozen = !frozen;
    ++generation;
    requested?.abort();
    if (!frozen) {
      discard('等待新快照');
      void poll();
    } else {
      $('freeze').innerHTML = icon('Radio') + '恢复';
      $('status').textContent = '已冻结 · 历史快照';
    }
  };

  function pause() {
    cancelAnimationFrame(playback);
    playback = 0;
    $('play').innerHTML = icon('Play');
    $('play').title = '播放';
    $('play').setAttribute('aria-label', '播放');
  }
  function seek(i) {
    if (!frames.length) return;
    cursor = Math.max(0, Math.min(frames.length - 1, i));
    const previous = frame?.rows;
    frame = frames[cursor];
    if (follow && frame.rows && frame.rows !== previous) setRows(frame.rows, true);
    $('seek').value = cursor;
    const label = source === 'demo' ? '合成步态' : '日志回放';
    const info = frame.seq != null ? `会话 ${frame.session} · #${frame.seq} · ` : '';
    status(label, `${info}${cursor + 1} / ${frames.length} · ${((frame.time - frames[0].time) / 1000).toFixed(3)} s`);
    $('prev').disabled = !cursor;
    $('next').disabled = cursor === frames.length - 1;
    render();
  }
  function play() {
    if (!frames.length) return;
    if (cursor === frames.length - 1) seek(0);
    const speed = Number($('speed').value);
    epoch = performance.now() - (frame.time - frames[0].time) / speed;
    $('play').innerHTML = icon('Pause');
    $('play').title = '暂停';
    $('play').setAttribute('aria-label', '暂停');
    function tick(t) {
      let next = cursor;
      const time = (t - epoch) * speed + frames[0].time;
      while (next < frames.length - 1 && frames[next + 1].time <= time) next++;
      if (next !== cursor) seek(next);
      if (cursor === frames.length - 1) {
        if (source !== 'demo') return pause();
        seek(0);
        epoch = t;
      }
      playback = requestAnimationFrame(tick);
    }
    playback = requestAnimationFrame(tick);
  }
  $('play').onclick = () => playback ? pause() : play();
  $('prev').onclick = () => { pause(); seek(cursor - 1); };
  $('next').onclick = () => { pause(); seek(cursor + 1); };
  $('jump').onclick = () => {
    pause();
    seek(discrepancies.find(i => i > cursor) ?? discrepancies[0]);
  };
  $('seek').oninput = e => { pause(); seek(e.target.valueAsNumber); };
  $('speed').onchange = () => { if (playback) { pause(); play(); } };

  async function selectSource(next) {
    invalidate();
    pause();
    const token = generation;
    source = next;
    frames = [];
    for (const b of root.querySelectorAll('[data-source]')) b.setAttribute('aria-pressed', b.dataset.source === source);
    $('freeze').hidden = source !== 'live';
    $('file').hidden = source !== 'log';
    $('wave').hidden = source !== 'demo';
    $('player').hidden = true;
    $('jump').hidden = true;
    $('note').textContent = '';
    discard(source === 'live' ? '等待主板连接' : '正在载入…');
    if (source === 'live') {
      $('note').textContent = '约 4 Hz 采样 · 同一响应内先取指令、后取 PWM，可能跨控制周期。';
      return poll();
    }
    if (source === 'demo') {
      const code = $('preset').value.split(' ')[0];
      const profile = poolMap();
      frames = Array.from({length:201}, (_,i) => ({...exampleFrame(code, i * 5), rows:profile}));
      $('note').textContent = '合成数据 · 四轴负向映射，无主板回报。';
    } else if ($('log').value === 'builtin') {
      try {
        if (!builtin) {
          const response = await fetch('/assets/r66-forward.json');
          if (!response.ok) throw Error('无法读取内置池试');
          const {trace} = await response.json();
          if (disposed || token !== generation) return;
          const profile = poolMap();
          builtin = trace.map(([time,pulses,reference]) => ({time,pulses,reference,rows:profile}));
        }
        frames = builtin;
        $('note').textContent = 'ac276ed30abc · 2026-12-15 · 前进 60 s。指令角由同帧步态参数、相位和渐入系数复算。';
      } catch (error) {
        if (token === generation) discard(error.message);
        return;
      }
    } else {
      frames = imported;
      $('note').textContent = '按会话和参数版本匹配日志映射。日志未记录微调和硬限位，估算采用零微调与配置半程。';
    }
    if (source === 'log') {
      discrepancies = [];
      let unavailable = 0;
      frames.forEach((f, i) => {
        const checks = compareOutput(f);
        if (!checks.length) unavailable++;
        else if (checks.some(c => !c.ok)) discrepancies.push(i);
      });
      if (unavailable) $('note').textContent += ` 缺会话映射 ${unavailable} 帧，未参与核对。`;
      if (discrepancies.length) {
        $('jump').textContent = `定位偏差 · ${discrepancies.length} 帧`;
        $('jump').hidden = false;
      }
    }
    $('seek').max = frames.length - 1;
    $('player').hidden = false;
    seek(0);
  }
  $('preset').onchange = $('log').onchange = () => selectSource(source);
  $('open').onclick = () => $('logfile').click();
  $('logfile').onchange = async e => {
    const token = generation;
    try {
      const file = e.target.files[0];
      if (!file) return;
      if (file.size > 64 * 1024 * 1024) throw Error('日志超过 64 MB');
      const text = await file.text();
      if (disposed || token !== generation) return;
      imported = parseLog(text);
      $('log').options[1] = new Option(file.name, 'local');
      $('log').value = 'local';
      await selectSource('log');
    } catch (error) { notify(error.message, true); }
    finally { e.target.value = ''; }
  };
  for (const b of root.querySelectorAll('[data-source]')) b.onclick = () => selectSource(b.dataset.source);
  for (const b of root.querySelectorAll('[data-layer]')) b.onclick = () => {
    layer = b.dataset.layer;
    for (const a of root.querySelectorAll('[data-layer]')) a.setAttribute('aria-pressed', a === b);
    render();
  };
  $('view').onchange = () => scene?.view($('view').value);
  $('home').onclick = () => { $('view').value = 'iso'; scene?.view('iso'); };
  $('in').onclick = () => scene?.zoom(1.2);
  $('out').onclick = () => scene?.zoom(1/1.2);
  const visibility = () => {
    if (!document.hidden) return void poll();
    pause();
    if (source === 'live' && !frozen) {
      invalidate();
      discard('页面已暂停');
    }
  };
  setRows(bench(), true);
  void selectSource('live');
  const unsubscribe = subscribe(poll);
  const interval = setInterval(poll, 100);
  document.addEventListener('visibilitychange', visibility);
  root._dispose = () => {
    disposed = true;
    invalidate();
    pause();
    unsubscribe();
    clearInterval(interval);
    document.removeEventListener('visibilitychange', visibility);
    scene?.dispose();
  };
  mountScene($('canvas'), root.querySelectorAll('.mf-side'), $('compass')).then(result => {
    if (disposed) return result?.dispose();
    scene = result;
    $('error').hidden = true;
    scene.view($('view').value);
    render();
  }).catch(error => {
    if (!disposed) $('error').textContent = '模型无法显示 · ' + error.message;
  });
}
