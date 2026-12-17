import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createRequire} from 'node:module';
import {parseLog, boardMap} from './web/fin-mapping.js';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {fileURLToPath} from 'node:url';

const require = createRequire(import.meta.url);
const {chromium} = require('playwright');
const sourceDir = new URL('../docs/experiments/pool-20261215/forward60-reverse-recovery/ac276ed30abc-2252584166-1/', import.meta.url);
const config = JSON.parse(fs.readFileSync(new URL('motion.json', sourceDir), 'utf8'));
const log = parseLog(fs.readFileSync(new URL('board-log.jsonl', sourceDir), 'utf8'));
const row = log[1760], rows = boardMap(config.config);
const logical = row.reference.map((v,i) => v * rows[i].span / rows[i].degrees);
const controller = {
  ...config,
  active:true, pwm_enabled:true, unified_active:true, server_ms:10000,
  updated_ms:9999, ticks:row.seq, config:config.config, gait_angles_deg:row.reference,
  ramp:1, logical_us:logical, pulse_us:row.pulses
};
const initial = {
  source:'live', link:{connected:true,device_id:controller.device_id,age_ms:0,url:'mock'},
  motion:{fresh:true,receive_age_ms:0,device_id:controller.device_id,boot_id:controller.boot_id,
    session_id:controller.session_id,parameter_revision:controller.parameter_revision,
    active:true,pwm_enabled:true, gait_angles_deg:[88,88,88,88],pulse_us:[1,1,1,1,1]},
  mode:'motion', power:{}, channels:[]
};

const browser = await chromium.launch({
  executablePath:process.env.CHROMIUM_PATH,
  headless:true, args:['--enable-unsafe-swiftshader','--use-angle=swiftshader']
});
try {
  const page = await browser.newPage({viewport:{width:1440,height:980}});
  page.setDefaultTimeout(8000);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.addInitScript(({state, controller}) => {
    window.__state = state;
    window.__controller=controller;
    window.__mappingRequests=0;
    window.__unexpected=[];
    window.EventSource = class {
      constructor() {
        window.__pushState = next => { window.__state=next; this.onmessage?.({data:JSON.stringify({state:next})}); };
        setInterval(() => window.__pushState(window.__state), 200);
      }
      close() {}
    };
    const fetch0=window.fetch.bind(window);
    window.fetch=async(input,init={}) => {
      const url=typeof input==='string'?input:input.url;
      if(url.endsWith('/gcs/api/state'))return Response.json({state:window.__state});
      if(url.endsWith('/gcs/api/mapping') && (!init.method || init.method==='GET')){
        const time=10000 + ++window.__mappingRequests * 250;
        return Response.json({...window.__controller,server_ms:time,updated_ms:time-1});
      }
      if(url.endsWith('/gcs/api/view'))return Response.json({ok:true});
      if(url.includes('/gcs/api/')) {
        window.__unexpected.push(url);
        throw Error('Unexpected request');
      }
      return fetch0(input,init);
    };
  }, {state:initial, controller});
  await page.goto(new URL('/#mapping', process.argv[2] || 'http://127.0.0.1:8870/').href);
  await page.waitForFunction(() => document.querySelector('#mf-error')?.hidden);
  await page.waitForFunction(() => document.querySelector('#mf-check')?.textContent.includes('0.501'));
  assert.equal(await page.locator('#mf-flags').textContent(),'');
  assert.match(await page.locator('#mf-status').textContent(), /实时/);
  assert.equal(await page.locator('[data-output="A1"] td:nth-child(6)').textContent(), '0.215');
  const outputBefore=await page.locator('#mf-check').textContent();
  await page.locator('.mf-edit [data-field="sign"]').first().click();
  assert.equal(await page.locator('#mf-check').textContent(),outputBefore);
  assert.match(await page.locator('[data-axis="A1"] td:last-child').textContent(), /\+/);
  const pixels=async () => page.locator('#mf-canvas').evaluate(c => {
    const gl=c.getContext('webgl2'), data=new Uint8Array(c.width*c.height*4);
    gl.readPixels(0,0,c.width,c.height,gl.RGBA,gl.UNSIGNED_BYTE,data);
    let cyan=0, orange=0, solid=0;
    for(let i=0;i<data.length;i+=4){
      if(data[i+3]<100) continue;
      if(data[i+1]-data[i]>60) cyan++;
      if(data[i]-data[i+1]>45) orange++;
      solid++;
    }
    return {cyan,orange,solid};
  });
  const desktop=await pixels();
  assert.ok(desktop.solid>30000 && desktop.cyan>100 && desktop.orange>100);
  await page.screenshot({path:join(tmpdir(),'r66-mapping-desktop.png'),fullPage:true});
  const next = log[1780];
  await page.evaluate(({pulses,reference,logical,seq}) => {
    Object.assign(window.__controller,{pulse_us:pulses,gait_angles_deg:reference,logical_us:logical,ticks:seq});
  }, {...next, logical:next.reference.map((v,i) => v * rows[i].span / rows[i].degrees)});
  await page.waitForFunction(seq => document.querySelector('#mf-time').textContent.includes('tick '+seq+' '), next.seq);
  assert.notDeepEqual(await pixels(),desktop);
  assert.equal(await page.locator('#mf-check').textContent(),outputBefore);
  await page.locator('#mf-freeze').click();
  const requests=await page.evaluate(()=>window.__mappingRequests);
  await page.waitForTimeout(600);
  assert.equal(await page.evaluate(()=>window.__mappingRequests),requests);
  const frozenStatus=await page.locator('#mf-status').textContent();
  assert.match(frozenStatus,/冻结/);
  await page.setViewportSize({width:390,height:844});
  assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
  await page.waitForFunction(()=>document.querySelector('#mf-canvas').width<=390);
  const mobile=await pixels();
  assert.ok(mobile.solid>5000 && mobile.cyan>50 && mobile.orange>50);
  await page.screenshot({path:join(tmpdir(),'r66-mapping-mobile.png'),fullPage:true});
  await page.locator('#mf-freeze').click();
  await page.evaluate(()=>window.__controller.pulse_us[1]+=9);
  await page.waitForFunction(()=>document.querySelector('#mf-check').textContent.includes('1 轴待核对'));
  await page.evaluate(() => {
    const next=structuredClone(window.__state);
    next.motion.pwm_enabled=false;
    window.__pushState(next);
  });
  await page.waitForFunction(() => document.querySelector('#mf-status')?.textContent.includes('PWM 已关闭'));
  assert.equal(await page.locator('#mf-time').textContent(),'');
  await page.evaluate(() => {
    const next=structuredClone(window.__state);
    next.link.connected=false;
    window.__pushState(next);
  });
  await page.waitForFunction(() => document.querySelector('#mf-count')?.textContent==='暂无可比指令');
  assert.match(await page.locator('#mf-status').textContent(),/离线/);
  await page.click('[data-source=log]');
  await page.waitForFunction(()=>document.querySelector('#mf-time').textContent.includes('3000'));
  const before=await pixels();
  await page.click('#mf-play');
  await page.waitForFunction(()=>document.querySelector('#mf-seek').valueAsNumber>10);
  await page.click('#mf-play');
  assert.notDeepEqual(await pixels(),before);
  await page.click('#mf-board');
  assert.match(await page.locator('#mf-count').textContent(),/^0 \/ 4/);
  assert.equal(await page.locator('#mf-jump').isVisible(),false);
  const yawLog = new URL('../../hold60-yaw-recovery/ac276ed30abc-2754604067-2/board-log.jsonl', sourceDir);
  await page.locator('#mf-logfile').setInputFiles(fileURLToPath(yawLog));
  await page.click('#mf-jump');
  assert.match(await page.locator('#mf-time').textContent(),/#356 /);
  assert.match(await page.locator('#mf-check').textContent(),/3 轴待核对/);
  assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
  await page.click('#mf-invert');
  await page.click('[data-source=demo]');
  await page.selectOption('#mf-preset',{index:3});
  await page.click('#mf-next');
  assert.equal(await page.locator('#mf-seek').inputValue(),'1');
  await page.selectOption('[aria-label="A1 通道"]','0');
  assert.equal(await page.locator('#mf-export').isDisabled(),true);
  await page.click('#mf-bench');
  assert.equal(await page.locator('#mf-export').isDisabled(),false);
  assert.deepEqual(await page.evaluate(()=>window.__unexpected),[]);
  assert.deepEqual(errors,[]);
  console.log(JSON.stringify({liveCheck:outputBefore,desktop,mobile,requests}));
} finally {
  await browser.close();
}
