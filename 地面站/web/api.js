export async function api(path, body) {
  const options = body === undefined
    ? { cache: 'no-store' }
    : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) };
  const response = await fetch(path, options);
  const text = await response.text();
  let data;
  try { data = JSON.parse(text); } catch { data = { message: text }; }
  if (!response.ok || data.ok === false) throw Error(data.error || data.message || `请求失败 (${response.status})`);
  return data;
}
export function notify(message, error = false) {
  const element = document.querySelector('#toast');
  element.textContent = message;
  element.className = error ? 'error' : 'show';
  clearTimeout(notify.timer);
  notify.timer = setTimeout(() => element.className = '', 5000);
}
export async function task(button, fn) {
  if (button.dataset.busy) { notify('操作正在执行'); return; }
  const label = button.textContent;
  button.dataset.busy = '1'; button.textContent = '执行中…';
  try { await fn(); } catch (error) { notify(error.message, true); }
  finally { delete button.dataset.busy; button.textContent = label; }
}
export function esc(value) {
  return String(value ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}
export function bind(root, id, fn) {
  const button = root.querySelector('#' + id);
  button.onclick = () => task(button, fn);
}
export function pretty(value) { return JSON.stringify(value, null, 2); }
