/* Browser -> actual station handler -> in-process fake devices; no LAN traffic. */
const assert = require('node:assert/strict');
const { spawn } = require('node:child_process');
const { once } = require('node:events');
const { createInterface } = require('node:readline');
const { chromium } = require('playwright');
const { join } = require('node:path');
const { existsSync } = require('node:fs');

async function main(){
  const fixture = [
    'import sys, threading', 'from test_pool_sample import PoolSampleTests',
    'case=PoolSampleTests(); case.setUp(); a=case.a',
    'a.beacon.verify(); a.beacon.control_enabled=True',
    'threading.Thread(target=a.beacon_worker,daemon=True).start()',
    'threading.Thread(target=case.server.serve_forever,daemon=True).start()',
    'print(case.server.server_port,flush=True)', 'sys.stdin.readline()',
    'a.stop.set(); case.server.shutdown(); case.tearDown()'
  ].join('\n');
  const child=spawn(process.env.STATION_PYTHON||'python',['-B','-X','utf8','-c',fixture],{cwd:__dirname,stdio:['pipe','pipe','inherit']});
  const exited=once(child,'exit'); let browser;
  try{
    const lines=createInterface({input:child.stdout});
    const [port]=await Promise.race([once(lines,'line'),exited.then(()=>{throw Error('test fixture failed to start');})]);
    assert.match(port,/^\d+$/);
    browser=await chromium.launch({channel:'msedge',headless:true});
    const page=await browser.newPage({viewport:{width:1440,height:900}});
    const errors=[];page.on('pageerror',e=>errors.push(e.message));
    await page.goto('http://127.0.0.1:'+port+'/#engineering');
    const wait=(id,text)=>page.locator('#'+id).filter({hasText:text}).waitFor();
    await wait('sample-state','待机');assert.equal(await page.locator('[data-lamp]').count(),6);
    await page.getByRole('button',{name:'辨认 H5，单灯 5 秒',exact:true}).click();
    await wait('sample-r8','单灯辨认');
    assert.equal(await page.locator('#sample-start').isDisabled(),true);
    await page.locator('#sample-off').click();
    await page.locator('#sample-probe').click();await wait('sample-r8','按频率编码');
    await wait('sample-state','待机');await page.locator('#sample-off').click();
    await page.locator('#sample-start').click();
    await wait('sample-state','倒计时');await wait('sample-r8','本轮绑定');
    assert.equal(await page.locator('[data-lamp="5"]').isDisabled(),true);
    await page.locator('#sample-cancel').click();await wait('sample-state','已取消');
    assert.equal(await page.locator('#sample-release').isDisabled(),true);
    await page.locator('#sample-export').click();await wait('sample-job','incomplete.jsonl');
    page.once('dialog',d=>d.accept());await page.locator('#sample-release').click();
    await wait('sample-state','待机');
    const diagnostic=await page.evaluate(()=>{
      drawPoolSample(poolTestStatus,{...poolSampleStatus,state:'diagnostic',first_fault:'eye_io_error',fault_source:2,
        begin_us:30000000,fault_us:32000000,remaining_ms:58000,arena_bytes:7327008,imu_capacity:50882,eye_capacity_shared:38161});
      return {label:document.querySelector('#sample-state').textContent,capacity:document.querySelector('#sample-storage').textContent,
        cancel:!document.querySelector('#sample-cancel').disabled,release:!document.querySelector('#sample-release').disabled};
    });
    assert.match(diagnostic.label,/红黄交替.*0x45 eye_io_error/);assert.match(diagnostic.capacity,/6\.99 MiB.*38161/);
    assert.ok(diagnostic.cancel&&!diagnostic.release);
    for(const width of [1440,390]){
      await page.setViewportSize({width,height:900});
      await page.locator('#pool-test').scrollIntoViewIfNeeded();
      const overflowing=await page.locator('#pool-test').evaluate(el=>el.scrollWidth-el.clientWidth);
      assert.ok(overflowing<=1,'pool panel overflow '+overflowing);
      if(process.env.POOL_SCREEN_DIR&&existsSync(process.env.POOL_SCREEN_DIR))
        await page.screenshot({path:join(process.env.POOL_SCREEN_DIR,'pool-beacon-'+width+'.png')});
    }
    assert.deepEqual(errors,[]);
    console.log('PASS: browser identify/probe/off/start/cancel/export/release; desktop and mobile');
  }finally{
    if(browser)await browser.close();
    child.stdin.end();await exited;
  }
}
main().catch(e=>{console.error(e);process.exitCode=1;});
