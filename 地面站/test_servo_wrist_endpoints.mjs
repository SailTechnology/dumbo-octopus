// 离线运行：node test_servo_wrist_endpoints.mjs。所有页面及接口请求均由 Playwright 拦截。
import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {fileURLToPath} from 'node:url';

const {chromium}=createRequire(import.meta.url)('playwright');
const origin='http://127.0.0.1';
const browser=await chromium.launch({headless:true,
  executablePath:process.env.CHROMIUM_PATH||process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE,
  args:['--disable-background-networking','--disable-sync','--disable-component-update','--host-resolver-rules=MAP * ~NOTFOUND']});
try{
  await exercise(1440,1);
  await exercise(390,0);
  await exercise(320,1);
}finally{await browser.close();}

async function exercise(width,inversion){
  const page=await browser.newPage({viewport:{width,height:width===390?844:960},offline:true,serviceWorkers:'block'});
  const errors=[],posts=[],dialogs=[];
  let confirm=false,badRead=false,badWrite=false,pendingRead=null;
  const state={source:'live',link:{device_id:'v1-mock',connected:true,age_ms:1,version:'1.6.1-n8r8'},
    capabilities:{ptk_servos:[0,1,2,3,4],servo_write:true},motion:{active:false,pwm_enabled:false,boot_id:9}};
  const original={min_angle:820,neutral:2010,max_angle:3300,min_pulse_us:620,max_pulse_us:2270,
    inversion,gain:11,damping:12,deadband:4,stall_time_ms:5000,stall_power:3,soft_start:0,max_power:145};
  const devices=Array.from({length:5},()=>({...original}));
  const snapshot=servo=>({servo,device_id:'v1-mock',gpio:servo+4,valid:true,snapshot_id:'snap-'+posts.length,
    parameters:{...devices[servo]}});
  const backups=[{servo:2,device_id:'other',name:'other.json'},{servo:3,device_id:'v1-mock',name:'fin.json'}];
  page.setDefaultTimeout(5000);
  page.on('pageerror',e=>errors.push(e.message));
  page.on('dialog',async dialog=>{
    dialogs.push(dialog.message());
    if(confirm)await dialog.accept();else await dialog.dismiss();
  });
  await page.addInitScript(()=>{
    window.EventSource=class {
      constructor(){window.pushState=s=>this.onmessage({data:JSON.stringify(s)});}
    };
  });
  await page.route('**/*',async route=>{
    const req=route.request(),url=new URL(req.url()),path=url.pathname;
    const send=json=>route.fulfill({json});
    if(url.origin===origin&&req.method()==='GET'){
      if(path==='/'||path.startsWith('/assets/')){
        const file=path==='/'?'index.html':path.slice('/assets/'.length);
        return route.fulfill({path:fileURLToPath(new URL('./web/'+file,import.meta.url))});
      }
      if(path==='/gcs/api/state')return send(state);
      if(path==='/gcs/api/workspace')return send({servos:{channels:devices.map((_,i)=>({label:'通道'+i}))},
        readbacks:{2:{...snapshot(2),parameters:{...original,neutral:1800}}}});
      if(path==='/gcs/api/servos/backups')return send({backups});
    }
    if(url.origin===origin&&req.method()==='POST'){
      if(path==='/gcs/api/view')return send({ok:true});
      if(path==='/gcs/api/stop')return send({ok:true,pwm_stopped:true});
      const body=req.postDataJSON(),{servo}=body;
      posts.push([path.split('/').at(-1),body]);
      if(path==='/gcs/api/servos/read'){
        if(pendingRead)await pendingRead;
        return send(snapshot(badRead?4:servo));
      }
      if(path==='/gcs/api/servos/live')return send({id:'manual',servo,active:body.action!=='stop'});
      if(path==='/gcs/api/servos/write'){
        const saved={servo,name:'saved-'+servo+'.json',device_id:'v1-mock',before:devices[servo]};
        backups.push(saved);
        devices[servo]={...devices[servo],...body.parameters};
        const after=snapshot(servo);
        if(badWrite)after.parameters.max_pulse_us=2400;
        return send({verified:badWrite!=='unverified',backup:saved.name,snapshot:after});
      }
      if(path==='/gcs/api/servos/restore'){
        devices[servo]=backups.find(x=>x.name===body.name).before;
        return send({verified:true,snapshot:snapshot(servo)});
      }
    }
    errors.push(req.method()+' '+url.href);
    return route.abort();
  });

  const click=async selector=>{
    await page.locator(selector).click();
    await page.locator(selector+':not([data-busy])').waitFor();
  };
  const position=k=>page.locator('[data-number="'+k+'"]');
  const problem=()=>page.innerText('#wrist-error');
  await page.goto(origin+'/#servos');
  await click('#wrist-endpoints');
  assert.ok(await page.isDisabled('#write'));
  assert.ok(await page.isDisabled('#hold'));
  assert.ok(await page.isHidden('#servo-advanced'));
  assert.equal(await position('neutral').count(),0,'不能沿用缓存的 S2 值');
  assert.deepEqual(posts,[]);
  await page.evaluate(s=>window.pushState(s),{...state,link:{...state.link,version:'2.0-tiny'}});
  await click('#read');
  assert.match(await problem(),/V1/);
  await page.evaluate(s=>window.pushState(s),{...state,capabilities:{ptk_servos:[4]}});
  await click('#read');
  assert.match(await problem(),/S2 参数通道/);
  assert.deepEqual(posts,[]);
  await page.evaluate(s=>window.pushState(s),state);
  badRead=true;
  await click('#read');
  assert.ok(await page.isDisabled('#write'));
  badRead=false;
  await click('#read');
  assert.equal(await problem(),'');
  assert.deepEqual(posts.at(-1),['read',{servo:2,action:'block'}]);
  assert.equal(await position('neutral').inputValue(),'2010');
  assert.match(await page.innerText('#read-status'),/620–2270 μs/);
  assert.deepEqual(await page.locator('#position label').allTextContents(),[
    '最小位置 · '+(inversion?2500:500)+' μs','中位 · 1500 μs','最大位置 · '+(inversion?500:2500)+' μs']);
  assert.equal(await page.locator('#backups option').count(),1);
  assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth-innerWidth),0);
  if(process.argv.includes('--screenshots'))
    await page.screenshot({path:join(tmpdir(),'s2-'+width+'.png'),fullPage:true});

  await page.evaluate(s=>window.pushState(s),{...state,capabilities:{...state.capabilities,servo_write:false}});
  await click('#write');
  assert.match(await problem(),/未开放/);
  await page.evaluate(s=>window.pushState(s),{...state,link:{...state.link,device_id:'other'}});
  await click('#write');
  assert.match(await problem(),/设备/);
  await page.evaluate(s=>window.pushState(s),state);
  for(const value of ['','1530.5','4097','3400']){
    await position('neutral').fill(value);
    await click('#write');
    assert.match(await problem(),/位置计数/);
  }
  assert.equal(dialogs.length,0);
  await position('neutral').fill('2050');
  await position('min_angle').fill('900');
  await click('[data-step="max_angle"][data-delta="-10"]');
  await click('#write');
  assert.match(dialogs.at(-1),/S2.*EEPROM.*\n.*900 \/ 2050 \/ 3290.*\n.*500–2500 μs/);
  assert.deepEqual(posts.map(x=>x[0]),['read','read'],'编辑、取消确认均不得写入或启动');

  confirm=true;
  let release;
  pendingRead=new Promise(resolve=>{release=resolve;});
  const pending=page.waitForRequest('**/servos/read');
  await page.click('#write');
  await pending;
  await click('#stop');
  release();
  pendingRead=null;
  await page.locator('#write:not([data-busy])').waitFor();
  assert.match(await problem(),/已取消/);
  assert.ok(posts.every(([op])=>op==='read'));
  devices[2].min_angle++;
  await click('#write');
  assert.match(await problem(),/已变化/);
  assert.ok(posts.every(([op])=>op==='read'));
  devices[2].min_angle--;
  await click('#read');
  await click('#hold');
  await position('min_angle').fill('900');
  await position('neutral').fill('2050');
  await position('max_angle').fill('3290');
  await click('#write');
  assert.deepEqual(posts.filter(([op])=>op==='live').map(([,x])=>x.action).filter(x=>x!=='preview'),['start','stop']);
  assert.deepEqual(posts.slice(-3).map(([op])=>op),['live','read','write']);
  assert.equal(posts.at(-3)[1].action,'stop');
  const target={min_angle:900,neutral:2050,max_angle:3290,min_pulse_us:500,max_pulse_us:2500};
  assert.deepEqual(posts.at(-1)[1],{servo:2,snapshot_id:'snap-'+(posts.length-1),parameters:target});
  assert.deepEqual(devices[2],{...original,...target});
  assert.match(await page.innerText('#read-status'),/900 \/ 2050 \/ 3290.*500–2500 μs/);
  const n=posts.length;
  await click('#write');
  assert.equal(posts.length,n,'同值不得重写');
  await page.selectOption('#backups','saved-2.json');
  await click('#restore');
  assert.deepEqual(posts.at(-1),['restore',{servo:2,name:'saved-2.json'}]);
  assert.deepEqual(devices[2],original);
  assert.equal(await position('neutral').inputValue(),'2010');
  badWrite=true;
  await click('#write');
  assert.deepEqual(posts.at(-1)[1].parameters,{min_pulse_us:500,max_pulse_us:2500});
  assert.match(await problem(),/读回与目标不符/);
  assert.ok(await page.isDisabled('#write'));
  badWrite='unverified';
  await click('#read');
  await position('min_angle').fill('860');
  await click('#write');
  assert.match(await problem(),/未确认/);
  assert.ok(await page.isDisabled('#write'));
  assert.deepEqual(posts.at(-1)[1].parameters,{min_angle:860});
  assert.ok(posts.every(([,body])=>body.servo===2));

  badWrite=false;
  for(const servo of [0,1,2,3,4]){
    await click('[data-channel="'+servo+'"]');
    await click('#read');
    assert.ok(await page.isVisible('#servo-advanced'));
    await position('neutral').fill('2020');
    await click('#write');
    assert.deepEqual(posts.at(-1),['write',{servo,parameters:{neutral:2020},snapshot_id:'snap-'+(posts.length-1)}]);
  }
  assert.deepEqual(errors,[]);
  console.log('PASS S2 腕部端点 · '+width+'px · 反向 '+inversion+' · 离线模拟');
  await page.close();
}
