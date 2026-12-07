'use strict';
(() => {
  let rendered = '', binding = '', refreshing = false;
  function render(s) {
    const d = s.discovery || {}, connected = s.source === 'live' && s.link?.connected;
    setText('discovery-status', d.message || '等待自动搜索主板');
    const scan = $('discover-button');
    if (scan) { scan.disabled = !!d.searching; scan.textContent = d.searching ? '搜索中…' : '重新搜索'; }
    if (!connected && s.source !== 'replay' && d.enabled && pollFailures <= 2) {
      setText('source-label', d.phase === 'choose' ? '选择主板' : '自动连接中');
      setText('footer-status', d.message || '正在搜索主板');
    }
    const devices = [...(d.devices || [])];
    if (connected && !devices.some(row => row.device_id === s.link.device_id && row.url === s.link.url))
      devices.unshift({device_id:s.link.device_id, url:s.link.url, version:s.link.version});
    const key = JSON.stringify([devices, connected && s.link.device_id, connected && s.link.url]);
    if (key !== rendered && $('discovery-devices')) {
      rendered = key;
      $('discovery-devices').innerHTML = devices.map((row, i) => {
        const current = connected && row.device_id === s.link.device_id && row.url === s.link.url;
        return `<div class="discovery-device"><div><strong>主板 ${esc(row.device_id.slice(-6).toUpperCase())}</strong><small>${esc(row.url)} · ${esc(row.version)}</small></div>${current ? '<span class="discovery-current">已连接</span>' : `<button type="button" class="button" data-discovered-index="${i}">连接此主板</button>`}</div>`;
      }).join('');
      $('discovery-devices').querySelectorAll('[data-discovered-index]').forEach(button => {
        const row = devices[Number(button.dataset.discoveredIndex)];
        button.onclick = () => task(button, async () => {
          setText('connect-error', '正在连接选中的主板…');
          await api('/gcs/api/connect', {source:'live', url:row.url, device_id:row.device_id});
          workspace = await api('/gcs/api/workspace');
          state = await api('/gcs/api/state');
          setText('connect-error', '');
          $('connect-dialog').close();
          updatePage();
          toast('主板已连接，地址已记住');
        });
      });
    }
    const nextBinding = connected ? `${s.link.device_id}|${s.link.url}` : '';
    if (nextBinding && nextBinding !== binding && !refreshing) {
      binding = nextBinding;
      const form = $('connect-form');
      form.elements.url.value = s.link.url;
      form.elements.device_id.value = s.link.device_id;
      setText('connect-error', '');
      refreshing = true;
      api('/gcs/api/workspace').then(next => {
        workspace = next;
        if (!servoDirty) servoDraft = structuredClone(next.servos);
      }).catch(error => toast(error.message, true)).finally(() => { refreshing = false; });
    }
  }
  $('discover-button').onclick = () => task($('discover-button'), async () => {
    setText('connect-error', '');
    await api('/gcs/api/discovery', {action:'scan'});
    state = await api('/gcs/api/state');
    updatePage();
  });
  // Editing a manual address starts a new identity lookup instead of retaining an old board ID.
  $('connect-form').elements.url.addEventListener('input', () => {
    $('connect-form').elements.device_id.value = '';
  });
  window.ControllerDiscovery = {render};
})();
