const { chromium } = require('playwright');
const assert = require('assert');
const base = 'http://127.0.0.1:18870';
(async () => {
  const browser = await chromium.launch({ executablePath:'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe', headless:true, args:['--no-sandbox'] });
  const page = await browser.newPage();
  const errors = [], failed = [], external = [], calls = [];
  page.on('pageerror', e => errors.push(String(e)));
  page.on('request', r => { if (!r.url().startsWith(base)) external.push(r.url()); if (r.method() === 'POST') calls.push([r.url(),r.postDataJSON()]); });
  page.on('response', r => { if (r.status() >= 400) failed.push([r.status(),r.url()]); });
  page.on('dialog', d => d.accept());
  try {
    await page.goto(base);
    await page.waitForSelector('text=101325 Pa');
    for (const hz of [50, 10]) {
      await page.locator('.depth-rate').selectOption(String(hz));
      await page.waitForFunction(n => document.querySelector('.depth-data')?.textContent.includes('/ '+n+' Hz'), hz);
      assert(calls.some(([url, body]) => url.endsWith('/gcs/api/depth') && body.action === 'config' && body.rate_hz === hz && body.boot_id === 31));
    }
    await page.waitForFunction(() => document.querySelector('#parameter-status')?.textContent.includes('修订'));
    await page.click('#start');
    await page.waitForFunction(() => document.querySelector('#live-status').textContent.includes('步态运行'));
    await page.locator('#freq-range').fill('0.75');
    await page.waitForTimeout(500);
    assert(calls.some(([url,body]) => url.endsWith('/gcs/api/motion') && body.action === 'set_frequency' && body.session_id === 2));
    await page.click('#main #stop');
    await page.waitForFunction(() => document.querySelector('#live-status').textContent.includes('待机'));
    await page.click('.depth-zero');
    await page.waitForFunction(() => document.querySelector('.depth-data').textContent.includes('已水面归零'));
    await page.click('[data-page=servos]');
    await page.click('#read');
    await page.waitForFunction(() => document.querySelector('#read-status').textContent.includes('快照'));
    const neutral = page.locator('[data-number=neutral]');
    const before = Number(await neutral.inputValue());
    await neutral.fill(String(before + 1));
    await page.click('#write');
    await page.waitForFunction(() => document.querySelector('#toast').textContent.includes('写入与读回完成'));
    await page.click('#limits-apply');
    await page.waitForTimeout(300);
    assert(calls.some(([url,body]) => url.endsWith('/gcs/api/servos/group') && body.action === 'configure'));
    assert.deepStrictEqual(errors,[]); assert.deepStrictEqual(failed,[]); assert.deepStrictEqual(external,[]);
    console.log('PASS: 真实 Handler + 真实业务：motion start/frequency/stop；PTK 整块读取与 CAS 写入及读回；保护阈值；depth 归零');
    console.log('PASS: 无页面脚本异常、HTTP 失败或外网请求；设备层使用 FakeDevice/transport 桩');
  } finally { await browser.close(); }
})().catch(error => { console.error(error); process.exitCode=1; });
