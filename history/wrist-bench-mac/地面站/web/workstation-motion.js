/* UI adaptation of code-animation-prompts M6 (visual) + F2 (relationships).
 * Pure presentation: this module never sends device or station API requests.
 * Reference and sharing terms: ../ANIMATION_SOURCES.md.
 */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.StationMotion = api;
})(typeof window === 'undefined' ? globalThis : window, function () {
  'use strict';
  const CONFIG = Object.freeze({ duration: 260, stagger: 35, easing: 'cubic-bezier(.2,.7,.2,1)', preference: 'dumbo.interface.motion.v1' });
  let preference = true, systemReduce, installed = false, currentAnimations = [];
  function project(snapshot = {}, serviceUp = true) {
    const source = snapshot.source || 'offline';
    const robot = serviceUp && source === 'live' && snapshot.link?.connected === true;
    const beacon = serviceUp && snapshot.beacon?.connected === true;
    const beaconRunning = beacon && snapshot.beacon?.status?.running === true;
    const recording = serviceUp && snapshot.recording?.active === true;
    return {
      serviceUp, source, robot, beacon, beaconRunning, recording,
      localLabel: serviceUp ? (source === 'replay' ? '记录回放 · 非现场' : '本机服务可用') : '本机服务已断开',
      robotLabel: !serviceUp ? '状态不可用' : source === 'replay' ? '回放 · 非现场' : robot ? '已连接 · 实机观测' : source === 'live' ? '无新数据' : '未连接',
      beaconLabel: !serviceUp ? '状态不可用' : beaconRunning ? '已连接 · 编码运行' : beacon ? '已连接 · 关灯' : '未连接',
      caption: !serviceUp ? '本机服务已断开，请重新启动地面站。' : source === 'replay' ? '正在查看历史记录；主板姿态来自回放。' : robot && beacon ? '主板与独立信标均已连接。' : robot ? '主板已连接，独立信标未连接。' : beacon ? '独立信标已连接，机器人主板未连接。' : '连接设备后，在这里查看主板与信标的独立状态。'
    };
  }
  const svg = id => `<svg aria-hidden="true"><use href="#i-${id}"/></svg>`;
  function networkMarkup() {
    return `<section class="station-network" aria-label="设备连接图">
      <div class="network-layout">
        <svg class="network-wires" viewBox="0 0 900 100" preserveAspectRatio="none" aria-hidden="true"><path class="network-wire robot-wire" d="M150 50H450"/><path class="network-wire beacon-wire" d="M450 50H750"/></svg>
        <button type="button" id="workbench-connect" class="network-node network-robot" data-status="offline"><span class="network-icon">${svg('sliders')}</span><span class="network-copy"><strong>机器人主板</strong><span id="network-robot-state">未连接</span></span><i class="network-status-dot" aria-hidden="true"></i></button>
        <div class="network-node network-local" data-status="online"><span class="network-icon">${svg('grid')}</span><span class="network-copy"><strong>本机工作台</strong><span id="network-local-state">本机服务可用</span></span><i class="network-status-dot" aria-hidden="true"></i></div>
        <a href="#beacons" class="network-node network-beacon" data-status="offline"><span class="network-icon">${svg('eye')}</span><span class="network-copy"><strong>独立信标</strong><span id="network-beacon-state">未连接</span></span><i class="network-status-dot" aria-hidden="true"></i></a>
      </div><div class="network-caption"><span class="network-caption-mark" aria-hidden="true"></span><span id="network-caption">连接设备后，在这里查看主板与信标的独立状态。</span><span class="network-recording" id="network-recording" hidden>正在记录</span></div>
    </section>`;
  }
  function setText(id, text) {
    const el = document.getElementById(id);
    if (el && el.textContent !== text) el.textContent = text;
  }
  function enabled() { return preference && !systemReduce?.matches; }
  function applyPreference() {
    document.documentElement.dataset.motion = enabled() ? 'on' : 'off';
    const button = document.getElementById('motion-toggle');
    if (button) {
      button.setAttribute('aria-pressed', String(enabled()));
      button.title = systemReduce?.matches ? '系统已开启减少动态效果' : enabled() ? '关闭界面动效' : '开启界面动效';
    }
    if (!enabled()) { currentAnimations.forEach(a => a.cancel()); currentAnimations = []; }
  }
  function install() {
    if (installed || typeof document === 'undefined') return;
    installed = true;
    try { preference = localStorage.getItem(CONFIG.preference) !== 'off'; } catch (_) { /* Private browsing can block storage. */ }
    systemReduce = window.matchMedia('(prefers-reduced-motion: reduce)');
    if (systemReduce.addEventListener) systemReduce.addEventListener('change', applyPreference);
    else systemReduce.addListener(applyPreference);
    document.getElementById('motion-toggle')?.addEventListener('click', () => {
      preference = !preference;
      try { localStorage.setItem(CONFIG.preference, preference ? 'on' : 'off'); } catch (_) { /* Preference remains valid for this page. */ }
      applyPreference();
    });
    document.addEventListener('visibilitychange', () => {
      document.documentElement.dataset.pageVisible = document.hidden ? 'no' : 'yes';
    });
    document.documentElement.dataset.pageVisible = document.hidden ? 'no' : 'yes';
    applyPreference();
  }
  function mount(page) {
    install();
    currentAnimations.forEach(a => a.cancel()); currentAnimations = [];
    document.documentElement.dataset.stationPage = page;
    document.querySelectorAll('[data-page]').forEach(link => {
      if (link.classList.contains('active')) link.setAttribute('aria-current', 'page');
      else link.removeAttribute('aria-current');
    });
    if (!enabled() || document.hidden) return;
    // Short, finite entrances only. Cards stay clickable from the first frame.
    const elements = document.querySelectorAll('#main > .page-heading, #main > .workbench, #main > .metrics, #main > .overview-grid, #main > .workbench-tabs');
    elements.forEach((el, i) => {
      if (typeof el.animate !== 'function') return;
      currentAnimations.push(el.animate([{ opacity: .65, transform: 'translateY(7px)' }, { opacity: 1, transform: 'translateY(0)' }], { duration: CONFIG.duration, delay: Math.min(i, 3) * CONFIG.stagger, easing: CONFIG.easing }));
    });
  }
  function update(snapshot, options = {}) {
    const model = project(snapshot, options.serviceUp !== false);
    if (typeof document === 'undefined') return model;
    const host = document.getElementById('workbench');
    if (host) {
      host.dataset.robotConnected = String(model.robot);
      host.dataset.beaconConnected = String(model.beacon);
      host.dataset.recording = String(model.recording);
      host.dataset.source = model.source;
      const robot = host.querySelector('.network-robot'), local = host.querySelector('.network-local'), beacon = host.querySelector('.network-beacon');
      if (robot) robot.dataset.status = model.robot ? 'online' : model.source === 'replay' ? 'replay' : 'offline';
      if (local) local.dataset.status = model.serviceUp ? 'online' : 'offline';
      if (beacon) beacon.dataset.status = model.beacon ? 'online' : 'offline';
      setText('network-robot-state', model.robotLabel);setText('network-local-state', model.localLabel);setText('network-beacon-state', model.beaconLabel);setText('network-caption', model.caption);
      const record = document.getElementById('network-recording');
      if (record) { record.hidden = !model.recording; setText('network-recording', `正在记录 · ${Number.isFinite(snapshot.recording?.count) ? snapshot.recording.count : '—'} 帧`); }
    }
    return model;
  }
  if (typeof document !== 'undefined') {
    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', install, { once: true });
    else install();
  }
  return { CONFIG, project, networkMarkup, mount, update };
});
