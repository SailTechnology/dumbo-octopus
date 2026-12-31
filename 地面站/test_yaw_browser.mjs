import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import {readFileSync} from 'node:fs';
import {fileURLToPath} from 'node:url';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {forwardFixture} from './test_forward_fixture.mjs';
import {onlineFixture} from './test_water_fixture.mjs';
import {taskProof,c4Id,c4Sha,c5Id,c5Proof,c5Sha} from './web/water-review.js';
const {chromium}=createRequire(import.meta.url)('playwright');
// --mock-pool needs no server. Both assets and API responses are fulfilled in memory.
const offline=process.argv.includes('--mock-pool');
const url=new URL(offline?'http://127.0.0.1/':process.argv[2]);
assert.equal(url.hostname,'127.0.0.1');
const browser=await chromium.launch({executablePath:process.env.CHROMIUM_PATH,
  headless:true,args:['--enable-unsafe-swiftshader','--use-angle=swiftshader',
    ...(offline?['--disable-background-networking','--disable-sync','--disable-component-update',
      '--proxy-server=http://127.0.0.1:9','--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE 127.0.0.1']:[])]});
try{
  const name='desktop',width=1440,height=960;
  if(offline){
    await checkPool(name,width,height,false,false,false,true);
    await checkPool('narrow',320,720,false,false,false,true);
  }
  if(!process.argv.includes('--field-only'))await checkPool(name,width,height);
  if(offline&&!process.argv.includes('--field-only')){
    await checkPool('desktop',1440,960,false,false,true);
    await checkPool('mobile',390,844,false,false,true);
    await checkPool('desktop',1440,960,false,true);
    await checkPool('mobile',390,844,false,true);
    await checkPool('mobile',390,844,true);
  }else if(!offline&&!process.argv.includes('--pool-only')){
    const page=await browser.newPage({viewport:{width,height}});
    const errors=[],posts=[];
    let readback={},parameters,delayRead,stops=0;
    page.on('pageerror',e=>errors.push(e.message));
    await page.addInitScript(()=>{
      window.EventSource=class {
        constructor(){window.pushMotion=motion=>this.onmessage({data:JSON.stringify({state:{motion,link:{}}})});}
        close(){}
      };
    });
    const motion={channel:[1,0,4,3],direction:[-1,-1,-1,-1],center_us:[1500,1500,0,1500,1500],
      trim_us:[0,0,0,0,0],min_us:[0,0,0,0,0],max_us:[4096,4096,4096,4096,4096],
      pwm_half_span_us:[1000,1000,1000,1000],flap_total_deg:120};
    const snap={device_id:'mock',boot_id:9,revision:'test',motion,saved:{},
      imu:{angles_deg:[0,0,0]},eyes:{left_eye:0,rpy_deg:[[0,0,0],[0,0,0]],position_mm:[[0,0,0],[0,0,0]]}};
    await page.route('**/gcs/api/**',async route=>{
      const request=route.request(),path=new URL(request.url()).pathname;
      if(path==='/gcs/api/stop' && request.method()==='POST'){
        stops++;
        return route.fulfill({json:{ok:true,pwm_stopped:true}});
      }
      if(path==='/gcs/api/parameters' && request.method()==='POST' && request.postDataJSON().action==='read'){
        if(delayRead)await delayRead;
        return route.fulfill({json:{...parameters,board:{...parameters.board,...readback}}});
      }
      if(request.method()==='POST'&&path!=='/gcs/api/view'){
        const body=request.postDataJSON();posts.push(body);
        if(path==='/gcs/api/motion'&&body.action==='pool_trial_start')return route.fulfill({json:{accepted:true}});
        if(path!=='/gcs/api/installation'||!['air_start','air_status'].includes(body.action)){
          errors.push('unexpected command '+path);return route.abort();
        }
        return route.fulfill({json:{active:body.action==='air_start',servo:body.servo,session_id:3,before:1}});
      }
      if(path==='/gcs/api/installation')return route.fulfill({json:snap});
      if(path==='/gcs/api/parameters'){
        const json=await (await route.fetch()).json();
        json.board={device_id:'mock',boot_id:9,yaw_controller_id:'heading-recheck-20261218',
          active:false,pwm_enabled:false,pool_trial_state:'idle',parameter_revision:4,yaw_probe_protocol:'r66_probe_v1',
          yaw_window_protocol:'r66_window_v1',
          config:{...json.draft,unified_yaw_recheck:false}};
        parameters=json;
        return route.fulfill({json});
      }
      return route.continue();
    });
    await page.goto(url+'#installation');
    page.setDefaultTimeout(9000);
    await page.locator('.air-check summary').click();
    assert.equal(await page.locator('#stop').count(),1);
    assert.equal(await page.locator('#air-stop').count(),0);
    await page.locator('#air-unloaded').check();
    await page.waitForFunction(()=>!document.getElementById('air-run').disabled);
    const canvas=page.locator('#air-model');
    await page.locator('.air-check').evaluate(e=>e.scrollIntoView({block:'start'}));
    assert.ok(await canvas.evaluate(el=>el.getBoundingClientRect().top>=document.querySelector('#top').getBoundingClientRect().bottom));
    const pixels=()=>canvas.evaluate(c=>{
      const g=c.getContext('webgl2'),a=new Uint8Array(c.width*c.height*4);
      g.readPixels(0,0,c.width,c.height,g.RGBA,g.UNSIGNED_BYTE,a);
      let solid=0,checksum=0;
      for(let i=0;i<a.length;i+=4)if(a[i+3]>240){solid++;checksum=(checksum+i*a[i+1])%1000000007;}
      return {solid,checksum};
    });
    const p1=await pixels();
    await page.waitForTimeout(520);
    const p2=await pixels();
    assert.ok(p1.solid>5000 && p2.solid>5000);assert.notEqual(p1.checksum,p2.checksum);
    await page.locator('.air-check').screenshot({path:join(tmpdir(),'air-'+name+'.png')});
    assert.ok(await page.locator('.air-check').evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    for(let i=0;i<4;i++){
      await page.locator('#air-run').click();
      await page.locator(i===0?'#air-plus':'#air-minus').click();
    }
    assert.equal(await page.isDisabled('#air-run'),true);
    await page.locator('#air-apply').click();
    assert.deepEqual(await page.locator('[data-key="direction"]').evaluateAll(a=>a.map(e=>Number(e.value))),[1,-1,-1,-1]);
    assert.deepEqual(posts.filter(b=>b.action==='air_start').map(b=>b.servo),motion.channel);
    assert.equal(posts.length,8);
    await page.goto(url+'#engineering');
    await page.locator('.yaw-check:not(.track-check) summary').click();
    await page.waitForSelector('[data-key=unified_frequency_max_hz]',{state:'attached'});
    assert.equal(await page.locator('#stop').count(),1);
    assert.equal(await page.locator('#pool-trial-stop,#water-stop').count(),0);
    assert.ok(await page.isDisabled('#yc-recovery'));
    for(const key of ['unified_yaw_recovery','unified_cruise_refine']){
      const field=page.locator('[data-key='+key+']');
      assert.equal(await field.isChecked(),false);
      await field.evaluate(e=>{e.checked=true;e.dispatchEvent(new Event('input'));});
    }
    assert.equal(await page.inputValue('#yc-window'),'7');
    assert.ok(await page.isHidden('#yc-axis') && await page.isHidden('#yc-lock'));
    await page.check('#yc-fixed');
    await page.selectOption('#yc-axis','DW');
    await page.selectOption('#yc-order','2');
    await page.click('#yc-draft');
    await page.waitForFunction(()=>document.querySelector('#parameter-status').textContent.includes('固定辨识草稿'));
    assert.equal(await page.inputValue('[data-key=unified_identification_gait][data-index="3"]'),'-0.02');
    assert.equal(await page.isChecked('[data-key=depth_hold]'),false);
    for(const key of ['unified_yaw_recovery','unified_cruise_refine'])
      assert.equal(await page.isChecked('[data-key='+key+']'),false);
    const yaw=page.locator('.yaw-check:not(.track-check)');
    await yaw.evaluate(e=>e.scrollIntoView({block:'start'}));
    await page.waitForFunction(()=>getComputedStyle(document.getElementById('toast')).opacity==='0');
    await yaw.screenshot({path:join(tmpdir(),'yaw-'+name+'.png')});
    assert.ok(await yaw.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    const status=page.locator('#yc-status');
    await page.evaluate(()=>window.pushMotion({active:true,fresh:true,yaw_response_dps:-12,
      yaw_eq_prior_enabled:true,yaw_cycle_state:4,yaw_target_dps:-12,yaw_cycle_dps:-.4,
      yaw_bias_dps:0,yaw_trim_updates:1,forward_fraction:0,yaw_recovery_enabled:true,
      yaw_recovery_state:2,yaw_lost:true,yaw_losses:3,yaw_capped:true,yaw_limit_n:.064,
      yaw_recheck_enabled:true,yaw_recheck_state:2,yaw_recheck_step:6,yaw_recheck_drive_dps:-4,
      cruise_refine_enabled:false,cruise_refined:false}));
    await status.waitFor();
    assert.match(await status.locator('strong').innerText(),/失航 · 暂停推进.*失航 3 次.*64.00 mN/);
    assert.match(await status.innerText(),/响应采集[\s\S]*6 \/ 12 拍.*-4.00/);
    assert.ok(await status.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    await status.screenshot({path:join(tmpdir(),'guard-'+name+'.png')});
    await page.evaluate(()=>window.pushMotion({active:true,fresh:true,yaw_response_dps:-12,
      yaw_recovery_enabled:true,yaw_recheck_enabled:true,yaw_lost:true,yaw_recheck_state:5,
      yaw_recheck_reason:4,yaw_recheck_step:12,yaw_losses:1}));
    assert.match(await status.innerText(),/本次锁止推进.*未通过.*响应不一致/);
    await page.evaluate(()=>window.pushMotion({active:true,fresh:true,yaw_response_dps:-12,
      yaw_recovery_enabled:true,yaw_lost:true,yaw_losses:1}));
    assert.match(await status.innerText(),/本次锁止推进/);
    await page.evaluate(()=>window.pushMotion({active:false,fresh:false}));
    assert.ok(await status.isHidden());
    await page.locator('.track-check summary').click();
    await page.locator('.track-check').evaluate(e=>e.scrollIntoView({block:'start'}));
    assert.ok(await page.locator('.track-check').evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    assert.ok(await page.isDisabled('#ft-analyze'));
    const {log,sheet}=forwardFixture(true);
    await page.setInputFiles('#ft-log',{name:'mock.jsonl',mimeType:'text/plain',buffer:Buffer.from(log)});
    await page.waitForFunction(()=>!document.querySelector('#ft-session').disabled);
    await page.setInputFiles('#ft-track',{name:'mock.json',mimeType:'application/json',
      buffer:Buffer.from(JSON.stringify(sheet))});
    await page.click('#ft-analyze');
    await page.waitForSelector('#ft-output table');
    assert.match(await page.locator('#ft-output').innerText(),/后退[\s\S]+-0\.200/);
    assert.match(await page.locator('#ft-output').innerText(),/失航帧[\s\S]+39\.8/);
    assert.ok(await page.locator('.track-check').evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    await page.locator('.track-check').evaluate(e=>e.scrollIntoView({block:'start'}));
    await page.locator('.track-check').screenshot({path:join(tmpdir(),'track-'+name+'.png')});
    const pending=page.waitForEvent('download');
    await page.click('#ft-export');
    const file=await pending;
    assert.equal(file.suggestedFilename(),'R66-result-7-9.json');
    const chunks=[];
    for await(const chunk of await file.createReadStream())chunks.push(chunk);
    assert.equal(JSON.parse(Buffer.concat(chunks)).levels[0].along_mps,.1);
    assert.equal(posts.length,8);
    assert.equal(await page.locator('[data-key=unified_yaw_recheck]').count(),0);
    const box=page.locator('#pool-recheck');
    assert.ok(!await box.isChecked());
    await page.evaluate(()=>{
      for(const [k,v] of Object.entries({unified_yaw_recovery:true,unified_heading_gate:true,
          unified_depth_kp:.8,unified_yaw_response_dps:-12,unified_identification_mode:0})){
        const el=document.querySelector('[data-key='+k+']');
        if(el.type==='checkbox')el.checked=v;else el.value=String(v);
      }
    });
    const card=page.locator('#pool-trial-1').locator('xpath=ancestor::section[1]');
    assert.ok(await card.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    await box.check();
    await card.screenshot({path:join(tmpdir(),'recheck-'+name+'.png')});
    page.once('dialog',d=>d.dismiss());
    await page.click('#pool-trial-1');
    assert.ok(!await box.isChecked());assert.equal(posts.length,8);
    await box.check();
    page.once('dialog',d=>d.accept());
    const accepted=page.waitForResponse(r=>r.url().endsWith('/gcs/api/motion'));
    await page.click('#pool-trial-3');await accepted;
    assert.ok(!await box.isChecked());
    assert.equal(posts.at(-1).confirm_yaw_recheck,true);
    assert.equal(posts.at(-1).config.unified_yaw_recheck,true);
    const next=page.waitForResponse(r=>r.url().endsWith('/gcs/api/motion'));
    await page.click('#pool-trial-1');await next;
    assert.equal(posts.length,10);assert.ok(!('confirm_yaw_recheck' in posts.at(-1)));
    assert.equal(posts.at(-1).config.unified_yaw_recheck,false);
    await page.check('#yc-auto');
    await page.locator('[data-key=unified_frequency_max_hz]').evaluate(e=>{e.value='1.5';});
    await page.selectOption('#yc-window','5');
    await page.selectOption('#yc-axis','DW');
    await page.evaluate(()=>window.pushMotion({fresh:true,active:false,pwm_enabled:false,
      device_id:'mock',boot_id:9,pool_trial_state:'idle'}));
    // Resolving an old bare-fin read must not arm the robot after a wrist change.
    let releaseRead;
    delayRead=new Promise(done=>{releaseRead=done;});
    const request=page.waitForRequest(r=>r.url().endsWith('/gcs/api/parameters')&&r.method()==='POST'&&
      r.postDataJSON().action==='read');
    const unexpected=d=>{errors.push(d.message());return d.dismiss();};
    page.on('dialog',unexpected);
    await page.click('#yc-probe');await request;
    await page.click('#water-options > summary');
    await page.selectOption('#water-wrist','2');
    assert.ok(await page.isDisabled('#yc-probe'));
    await page.selectOption('#water-wrist','');
    await page.click('#water-options > summary');
    releaseRead();delayRead=null;
    await page.waitForFunction(()=>!document.querySelector('#yc-probe').dataset.busy);
    page.off('dialog',unexpected);
    assert.deepEqual(errors,[]);assert.equal(posts.length,10);
    page.once('dialog',d=>d.dismiss());
    await page.click('#yc-probe');
    await page.waitForFunction(()=>!document.querySelector('#yc-probe').dataset.busy);
    assert.equal(posts.length,10);
    page.once('dialog',d=>d.accept());
    const sent=page.waitForResponse(r=>r.url().endsWith('/gcs/api/motion'));
    await page.click('#yc-probe');await sent;
    assert.equal(posts.at(-1).confirm_yaw_probe,'DW');
    assert.equal(posts.at(-1).trial_id,5);
    assert.ok(!('confirm_probe_window' in posts.at(-1)));
    assert.equal(posts.at(-1).config.unified_identification_mode,2);
    assert.equal(posts.at(-1).config.unified_yaw_response_dps,0);
    assert.ok(!posts.at(-1).config.forward_force_n&&!posts.at(-1).config.unified_yaw_recheck);
    await page.evaluate(()=>window.pushMotion({fresh:true,active:true,pwm_enabled:true,heading_valid:true,
      target_yaw_deg:10,pool_trial_id:5,pool_trial_state:'running',probe_progress:{axis:'DW',step:7}}));
    assert.match(await page.innerText('#pool-trial-status'),/DW.*7 \/ 19/);
    assert.equal(await page.innerText('#heading-lock'),'仅观测，无回正');
    await page.evaluate(()=>window.pushMotion({fresh:true,active:false,pwm_enabled:false,device_id:'mock',
      boot_id:9,session_id:8,pool_trial_id:5,pool_trial_state:'complete',probe_progress:{axis:'DW',step:19}}));
    const reading={axis:'DW',state:3,step:19,reason:0,session:8,revision:9,stop_revision:10,current:true,
      previous_session:7,reverse:false,response_dps:-10,previous_response_dps:-11,paired_response_dps:-10.5,
      lag_s:.28,bias_dps:1,test_rms:.8,train_rms:.6,min_hz:.94,max_hz:1.02,rest_ms:0};
    readback={pool_trial_id:5,pool_trial_state:'complete',parameter_revision:10,session_id:8,yaw_probe:reading};
    await page.click('#yc-read');
    await page.waitForFunction(()=>document.querySelector('#yc-result').textContent.includes('均值 -10.50'));
    assert.ok(await page.isDisabled('#yc-use'));
    await page.check('#yc-verified');
    await yaw.evaluate(e=>e.scrollIntoView({block:'start'}));
    await page.waitForFunction(()=>getComputedStyle(document.getElementById('toast')).opacity==='0');
    await yaw.screenshot({path:join(tmpdir(),'probe-'+name+'.png')});
    assert.ok(await yaw.evaluate(e=>e.scrollWidth<=e.clientWidth+1));
    readback.boot_id=10;
    await page.click('#yc-use');
    await page.waitForFunction(()=>document.querySelector('#yc-use').disabled);
    assert.equal(await page.inputValue('[data-key=unified_yaw_response_dps]'),'-12');
    readback.boot_id=9;
    await page.click('#yc-read');
    await page.waitForFunction(()=>document.querySelector('#yc-result').textContent.includes('均值 -10.50'));
    await page.check('#yc-verified');await page.click('#yc-use');
    await page.waitForFunction(()=>document.querySelector('[data-key=unified_yaw_response_dps]').value==='-10.5');
    assert.equal(await page.inputValue('[data-key=unified_identification_mode]'),'0');
    assert.ok(await page.isChecked('[data-key=unified_yaw_autotrim]'));
    assert.equal(posts.length,11);
    const metrics={baseline_dps:-1.3,peak_depth_m:.031,peak_tilt_deg:9,peak_speed_mps:.04,mean_hz:.98};
    for(const [id,cycles,profile,axis] of [[7,6,'neutral_6','EQ'],[6,8,'short_8','DW']]){
      await page.selectOption('#yc-window',String(id));
      assert.ok(await page.isDisabled('#yc-use'));
      assert.equal(await page.isHidden('#yc-lock'),id===7);
      readback={};
      let confirmation='';
      page.once('dialog',d=>{confirmation=d.message();return d.accept();});
      const start=page.waitForResponse(r=>r.url().endsWith('/gcs/api/motion'));
      await page.click('#yc-probe');await start;
      assert.match(confirmation,/最长 12 秒/);
      assert.match(confirmation,id===7?/零差动，双鳍仍会拍动/:/仅 DW/);
      const cmd=posts.at(-1);
      assert.equal(cmd.trial_id,id);
      assert.equal(cmd.confirm_probe_window,profile);
      assert.equal(cmd.confirm_yaw_probe,axis);
      assert.deepEqual(cmd.config.unified_identification_gait,[1,0,0,0,0,0,0,0,45,-30,40,0]);
      await page.evaluate(({id,axis})=>window.pushMotion({fresh:true,active:true,pwm_enabled:true,
        pool_trial_id:id,pool_trial_state:'running',probe_progress:{axis,step:2}}),{id,axis});
      assert.ok((await page.innerText('#pool-trial-status')).includes('2 / '+cycles));
      assert.equal(await page.innerText('#heading-lock'),'仅观测，无回正');
      await page.evaluate(({id,axis,cycles})=>window.pushMotion({fresh:true,active:false,pwm_enabled:false,
        device_id:'mock',boot_id:9,session_id:8,pool_trial_id:id,pool_trial_state:'complete',
        probe_progress:{axis,step:cycles}}),{id,axis,cycles});
      const p={...reading,...metrics,axis,cycles,step:cycles,previous_hz:1,prediction_rms:.9};
      if(id===7)Object.assign(p,{state:6,previous_session:0,response_dps:0,previous_response_dps:0,paired_response_dps:0});
      readback={pool_trial_id:id,pool_trial_state:'complete',parameter_revision:10,session_id:8,yaw_probe:p};
      await page.click('#yc-read');
      await page.waitForFunction(text=>document.querySelector('#yc-result').textContent.includes(text),
        id===7?'零差动检查通过':'反序预测误差');
      assert.ok(await page.isDisabled('#yc-use'));
      if(id===6)await page.check('#yc-verified');
      await yaw.evaluate(e=>e.scrollIntoView({block:'start'}));
      await page.waitForFunction(()=>getComputedStyle(document.getElementById('toast')).opacity==='0');
      assert.ok(await yaw.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
      await yaw.screenshot({path:join(tmpdir(),profile+'-'+name+'.png')});
    }
    assert.equal(posts.length,13);
    readback.yaw_probe.prediction_rms=4;
    await page.click('#yc-use');
    await page.waitForFunction(()=>document.querySelector('#yc-use').disabled);
    assert.equal(posts.length,13);
    await page.selectOption('#yc-axis','EQ');
    assert.ok(await page.isDisabled('#yc-use'));
    const clearance='c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550';
    readback={water_protocol:'r66_wrist_k4b',water_clearance_sha256:clearance,water_max_hz:1.5,water_s2_us:0,water_battery_ready:true,pose_valid:true,depth_sensor_valid:true,
      water_pressure_hz:10,water_pressure_measured_hz:9.96,
      water_rest_ms:0,pool_trial_id:12,pool_trial_state:'complete',session_id:10,parameter_revision:22,
      water:{id:12,wrist:2,weight_mn:70,w4_extra_um:520,pressure_hz:10},yaw_probe:{axis:'K',current:true,step:10,cycles:10,lock_ready:true,
        reason:0,baseline_mask:0,response_dps:10.3,paired_response_dps:10.1,previous_session:9,reverse:true,mean_hz:1.35,peak_depth_m:.019}};
    await page.evaluate(()=>window.pushMotion({fresh:true,device_id:'mock',boot_id:9,session_id:10,
      parameter_revision:22,pool_trial_id:12,pool_trial_state:'complete',water_progress:{wrist:2,step:10},pwm_enabled:false}));
    assert.equal(await page.locator('#water-direct').count(),0);
    assert.ok(await page.isHidden('#water-id'));
    assert.equal(await page.locator('#water-extra').count(),0);
    await page.click('#water-options > summary');
    assert.match(await page.innerText('#water-id'),/组合辨识 · 10 拍/);
    assert.ok(await page.isDisabled('#water-start'));
    await page.selectOption('#water-wrist','1');
    assert.equal(await page.locator('#water-id option').count(),3);
    assert.ok(await page.isDisabled('#start') && await page.isDisabled('#yc-probe'));
    await page.selectOption('#water-id','13');
    assert.match(await page.innerText('#water-bounds'),/43.75.*47.5.*1.50/);
    await page.click('#water-start');
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    assert.equal(posts.length,13);
    await page.selectOption('#water-wrist','2');
    assert.match(await page.innerText('#water-bounds'),/33.75.*37.5.*1.50.*W4/);
    assert.ok(await page.isEnabled('#water-start'));
    assert.match(await page.innerText('#water-bounds'),/15\.000 mm/);
    await page.click('#water-start');
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    assert.equal(posts.length,13);
    await page.selectOption('#water-id','14');
    await page.selectOption('#water-id','13');
    readback.water.w4_extra_um=680;
    readback.water_clearance_sha256='wrong';
    await page.click('#water-start');
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    assert.equal(posts.length,13);
    readback.water_clearance_sha256=clearance;
    for(const [version,count] of [['r66_wrist_k3',10],['r66_wrist_k4',10],['r66_wrist_k4g',10],['r66_wrist_k4t',10],['r66_wrist_k4y',10],['r66_wrist_k4s',10],['r66_wrist_k4r',10],['r66_wrist_k4b',8]]){
      readback.water_protocol=version;
      readback.yaw_probe.cycles=readback.yaw_probe.step=count;
      await page.click('#water-start');
      await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
      assert.equal(posts.length,13);
      assert.doesNotMatch(await page.innerText('#water-result'),/双轮通过/);
    }
    readback.yaw_probe.cycles=readback.yaw_probe.step=10;
    readback.yaw_probe.reason=11;
    readback.yaw_probe.baseline_mask=12;
    await page.click('#water-start');
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    assert.match(await page.innerText('#water-result'),/拒收.*深差 >4 cm.*倾角 >15°/);
    assert.equal(posts.length,13);
    readback.yaw_probe.reason=0;
    readback.yaw_probe.baseline_mask=0;
    for(const [freq,rate] of [[5,10],[10,7.9],[20,20]]){
      readback.water_pressure_hz=freq;readback.water_pressure_measured_hz=rate;
      await page.click('#water-start');
      await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
      if(freq===20)assert.match(await page.innerText('#water-result'),/压力档位已变/);
      assert.equal(posts.length,13);
    }
    readback.water_pressure_hz=10;readback.water_pressure_measured_hz=9.96;
    readback.parameter_revision=23;
    await page.click('#water-start');
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    assert.equal(posts.length,13);
    readback.parameter_revision=22;
    delayRead=new Promise(done=>{releaseRead=done;});
    const preflight=page.waitForRequest(r=>r.url().endsWith('/gcs/api/parameters')&&r.method()==='POST'&&
      r.postDataJSON().action==='read');
    page.on('dialog',unexpected);
    await page.click('#water-start');await preflight;
    const stopReply=page.waitForResponse(r=>r.url().endsWith('/gcs/api/stop'));
    await page.click('#top #stop');await stopReply;
    releaseRead();delayRead=null;
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    page.off('dialog',unexpected);
    assert.deepEqual(errors,[]);assert.equal(posts.length,13);assert.equal(stops,1);
    assert.ok(await page.isDisabled('#water-export'));
    await page.click('#water-read');
    await page.waitForFunction(()=>document.querySelector('#water-result').textContent.includes('双轮通过'));
    assert.match(await page.innerText('#water-result'),/均频 1.35 Hz.*1.90 cm/);
    const panel=page.locator('.water-panel');
    assert.ok(await panel.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
    await page.waitForFunction(()=>getComputedStyle(document.getElementById('toast')).opacity==='0');
    await panel.screenshot({path:join(tmpdir(),'water-'+name+'.png')});
    if(process.env.R66_WATER_FIXTURE_DIR)for(const wrist of [1,2]){
      const review=page.locator('.water-review');
      await review.locator('summary').click();
      await page.setInputFiles('#wr-log',join(process.env.R66_WATER_FIXTURE_DIR,'W'+wrist+'-synthetic.jsonl'));
      await page.waitForFunction(()=>!document.querySelector('#wr-session').disabled);
      assert.match(await page.innerText('#wr-source'),/合成测试.*6 轮.*0 轮异常/);
      assert.match(await page.innerText('#wr-session'),wrist===1?/收腕/:/展腕/);
      assert.match(await page.innerText('#wr-metrics'),/双轮锚点/);
      assert.match(await page.innerText('#wr-metrics'),/首个锁航样本/);
      assert.match(await page.innerText('#wr-metrics'),/锁航最大频差/);
      await page.fill('#wr-from','4');
      await page.fill('#wr-to','7');
      await page.click('#wr-calc');
      assert.match(await page.innerText('#wr-window-result'),/帧.*Hz.*深度斜率/);
      await page.fill('#wr-video','fixture-6');
      await page.fill('#wr-begin','5');
      await page.fill('#wr-end','6');
      await page.check('#wr-free');await page.click('#wr-note');
      assert.doesNotMatch(await page.innerText('#wr-status'),/未标扰动/);
      assert.ok(await review.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
      await review.evaluate(e=>e.scrollIntoView({block:'start'}));
      assert.ok(await page.locator('#wr-metrics div').first().evaluate(el=>{
        const box=el.getBoundingClientRect();
        return box.top>=document.querySelector('#top').getBoundingClientRect().bottom&&box.bottom<=innerHeight&&
          el.contains(document.elementFromPoint(box.left+5,box.top+5));
      }));
      await review.screenshot({path:join(tmpdir(),'lock-'+name+'-W'+wrist+'.png')});
      assert.match(await page.innerText('#wr-metrics'),/末 1 s 平均深差/);
      assert.match(await page.innerText('#wr-metrics'),/日志内更新率/);
      assert.match(await page.innerText('#wr-metrics'),/最大采样间隔/);
      for(const label of ['末段上调余量','末段下调余量','末段深度趋势','末段配平贴限'])
        assert.ok((await page.innerText('#wr-metrics')).includes(label));
      if(wrist===2)assert.match(await page.innerText('#wr-metrics'),/0\.520 mm/);
      await page.selectOption('#wr-session','2');
      assert.equal(await page.innerText('#wr-window-result'),'');
      assert.ok(await page.isHidden('#wr-begin'));
      assert.match(await page.innerText('#wr-status'),/未标扰动/);
      await page.fill('#wr-video','fixture-2');
      await page.fill('#wr-end','6');
      await page.check('#wr-free');await page.click('#wr-note');
      assert.match(await page.innerText('#wr-status'),wrist===1?/回稳 0\.40/:/回稳 0\.34/);
      await page.selectOption('#wr-session','3');
      assert.match(await page.innerText('#wr-status'),/待核位移/);
      assert.ok(!await page.isChecked('#wr-free')&&await page.isHidden('#wr-end'));
      for(const [key,value] of Object.entries({video:'fixture-3',along:'11',drift:'5',error:'1'}))
        await page.fill('#wr-'+key,value);
      await page.check('#wr-match');await page.check('#wr-free');await page.click('#wr-note');
      assert.match(await page.innerText('#wr-status'),/前进.*6\.0 cm/);
      assert.ok(await review.evaluate(el=>el.scrollWidth<=el.clientWidth+1));
      await review.evaluate(e=>e.scrollIntoView({block:'start'}));
      assert.ok(await review.evaluate(el=>el.getBoundingClientRect().top>=document.querySelector('#top').getBoundingClientRect().bottom));
      await review.screenshot({path:join(tmpdir(),'review-'+name+'-W'+wrist+'.png')});
      const pendingReview=page.waitForEvent('download');
      await page.click('#wr-export');
      const download=await pendingReview,parts=[];
      for await(const chunk of await download.createReadStream())parts.push(chunk);
      const report=JSON.parse(Buffer.concat(parts));
      assert.equal(report.protocol,'r66_wrist_k4b');
      assert.ok(report.runs.every(r=>r.support&&!r.support.engaged&&Number.isFinite(r.support.depth_slope_cm_s)));
      assert.equal(report.runs[4].pressure_hz,wrist===1?10:50);
      assert.equal(report.runs[4].depth_trace.pressure.hz,report.runs[4].pressure_hz);
      assert.equal(report.runs[4].probe.cycles,10);
      assert.equal(report.runs[1].evidence.video,'fixture-2');
      assert.equal(report.runs[2].evidence.net_cm,6);
      assert.equal(report.runs[5].evidence.begin_s,5);
      assert.equal(report.runs[5].interval.from_s,4);
      assert.equal(report.runs[5].interval.to_s,7);
      assert.ok(report.fixture&&report.runs.every(r=>r.wrist===wrist));
      await page.fill('#wr-drift','');
      assert.match(await page.innerText('#wr-status'),/待核位移/);
      await page.setInputFiles('#wr-log',{name:'wrong.jsonl',mimeType:'text/plain',buffer:Buffer.from('{}')});
      await page.waitForFunction(()=>document.querySelector('#wr-source').textContent.includes('不匹配'));
      assert.ok(await page.isDisabled('#wr-export')&&await page.isHidden('#wr-video'));
      await review.locator('summary').click();
      assert.equal(posts.length,13);
    }
    let waterQuestion='';
    page.once('dialog',d=>{waterQuestion=d.message();return d.dismiss();});
    await page.click('#water-start');
    await page.waitForFunction(()=>!document.querySelector('#water-start').dataset.busy);
    assert.match(waterQuestion,/展腕.*定深锁航[\s\S]*带载膜面上拱[\s\S]*S2 无脉冲/);
    assert.match(waterQuestion,/超过 30°[\s\S]*跟踪误差 ≤5° 和启停、反转净空/);
    assert.equal(posts.length,13);
    readback.water_s2_us=1500;
    page.once('dialog',d=>{waterQuestion=d.message();return d.accept();});
    const lock=page.waitForResponse(r=>r.url().endsWith('/gcs/api/motion'));
    await page.click('#water-start');await lock;
    assert.match(waterQuestion,/额外侵入预算 0.68 mm[\s\S]*S2 标定中位 1500/);
    assert.deepEqual(posts.at(-1),{action:'pool_trial_start',trial_id:13,weight_mn:70,
      device_id:'mock',boot_id:9,parameter_revision:22,prior_session:10,confirm_water:'r66_wrist_k4b',wrist:2,w4_extra_mm:.68,clearance_checked:true,clearance_sha256:clearance});
    await page.evaluate(()=>window.pushMotion({fresh:true,active:true,device_id:'mock',boot_id:9,session_id:11,
      parameter_revision:23,pool_trial_id:13,pool_trial_state:'running',water_progress:{wrist:2,step:0},pwm_enabled:true}));
    assert.ok(await page.isDisabled('#water-wrist') && await page.isDisabled('#water-start'));
    assert.equal(await page.locator('#water-stop').count(),0);
    assert.ok(await page.isEnabled('#top #stop'));
    assert.match(await page.innerText('#unified-amplitudes'),/33.75°.*40°/);
    await page.evaluate(()=>window.pushMotion({fresh:true,active:false,device_id:'mock',boot_id:10,
      session_id:0,parameter_revision:1,pool_trial_id:0,pool_trial_state:'idle',pwm_enabled:false}));
    await page.selectOption('#water-wrist','');
    await page.click('#water-options > summary');
    await page.locator('.water-panel').evaluate(e=>window.scrollBy(0,e.getBoundingClientRect().top-
      document.querySelector('header').getBoundingClientRect().bottom-10));
    await panel.screenshot({path:join(tmpdir(),'direct-'+name+'.png')});
    page.on('dialog',unexpected);
    assert.equal(posts.length,14);
    await page.evaluate(()=>window.pushMotion({fresh:true,active:true,device_id:'mock',boot_id:10,session_id:1,
      parameter_revision:3,pool_trial_id:15,pool_trial_state:'running',water_progress:{wrist:2,step:0},pwm_enabled:true}));
    assert.equal(await page.locator('#water-stop').count(),0);
    assert.ok(await page.isEnabled('#top #stop'));
    assert.match(await page.innerText('#water-live'),/展腕直启.*运行中/);
    assert.match(await page.innerText('#unified-amplitudes'),/33.75°.*40°/);
    if(process.env.R66_WATER_FIXTURE_DIR){
      await page.click('.water-review > summary');
      await page.setInputFiles('#wr-log',join(process.env.R66_WATER_FIXTURE_DIR,'DIRECT-synthetic.jsonl'));
      await page.waitForFunction(()=>document.querySelector('#wr-session').textContent.includes('展腕直启'));
      assert.match(await page.innerText('#wr-metrics'),/在线配平/);
      assert.match(await page.innerText('#wr-metrics'),/3000\s*\/\s*3000/);
      for(const wrist of [1,2]){
        await page.setInputFiles('#wr-log',join(process.env.R66_WATER_FIXTURE_DIR,'COORD'+wrist+'-synthetic.jsonl'));
        await page.waitForFunction(source=>document.querySelector('#wr-metrics').textContent.includes(source),
          wrist===1?'裸鳍 CFD + 拆腕台架差量':'裸鳍 CFD + 历史 8 mm 展腕台架差量');
        assert.match(await page.innerText('#wr-metrics'),/模型预测水平推力/);
        assert.doesNotMatch(await page.innerText('#wr-metrics'),/平衡拍频估计/);
        assert.equal(await page.isVisible('#wr-along'),wrist===2);
        assert.equal(await page.isEnabled('#wr-export'),true);
      }
    }
    await page.goto(url+'#servos');
    await page.waitForSelector('#sweep');
    assert.equal(await page.locator('#stop').count(),1);
    assert.equal(await page.locator('#sweep-stop').count(),0);
    await page.evaluate(()=>window.scrollTo(0,document.body.scrollHeight));
    assert.ok(await page.locator('#stop').evaluate(el=>{
      const r=el.getBoundingClientRect();
      return r.top>=0 && r.bottom<=innerHeight && document.elementFromPoint(r.x+r.width/2,r.y+r.height/2)===el;
    }));
    const servoStop=page.waitForResponse(r=>r.url().endsWith('/gcs/api/stop'));
    await page.click('#stop');await servoStop;
    await page.waitForFunction(()=>document.querySelector('#preview-status').textContent.includes('预览已取消'));
    assert.equal(stops,2);
    assert.deepEqual(errors,[]);
    console.log(name,JSON.stringify({p1,p2,actions:posts.length}));
    await page.close();
  }
}finally{await browser.close();}

async function checkPool(name,width,height,maneuverOnly=false,wristOnly=false,c5Only=false,field=false){
  const page=await browser.newPage({viewport:{width,height},offline,serviceWorkers:'block'});
  const errors=[],sent=[];
  let stops=0,readback=null,dropTaskField=null;
  const state={link:{connected:true,device_id:'mock',age_ms:1,version:'1.5.0-n8r8'},
    channels:Array.from({length:5},(_,i)=>({current_a:.12*i,valid:true,bus_v:7.9})),
    servo_group:{battery_valid:true,pack_v:7.95,cell1_v:3.93,cell2_v:4.02},
    motion:{fresh:true,device_id:'mock',boot_id:7,session_id:0,parameter_revision:1,
      water_controller:'r66-pilot9-adaptive-v1',
      depth_sensor_valid:true,depth_sensor_m:1.2,pose_valid:true,body_rpy_deg:[0,0,25],servo_reason:'idle',
      active:false,pwm_enabled:false,pool_trial_state:'idle'}};
  const push=async patch=>{
    Object.assign(state.motion,patch);
    await page.evaluate(s=>window.stream.push(s),state);
  };
  // Mock a live SSE stream even during slow screenshots/downloads. A stale frame stops it.
  await page.addInitScript(offline=>{
    window.EventSource=class {
      constructor(){window.stream=this;}
      push(s){
        clearInterval(this.timer);
        const send=()=>this.onmessage({data:JSON.stringify(s)});
        send();
        if(offline&&s.motion.fresh===true)this.timer=setInterval(send,500);
      }
      close(){clearInterval(this.timer);}
    };
  },offline);
  page.on('pageerror',e=>errors.push(e.message));
  if(offline)await page.route('**/*',async route=>{
    const request=route.request(),u=new URL(request.url());
    if(u.origin!==url.origin||request.method()!=='GET'||
        !(u.pathname==='/'||/^\/assets\/(?:[\w-]+\/)*[\w-]+\.(?:css|js|ico)$/.test(u.pathname))){
      errors.push('Unexpected request: '+u.pathname);return route.abort();
    }
    const file=u.pathname==='/'?'index.html':u.pathname.slice('/assets/'.length);
    return route.fulfill({path:fileURLToPath(new URL('./web/'+file,import.meta.url))});
  });
  await page.route('**/gcs/api/**',async route=>{
    const req=route.request(),path=new URL(req.url()).pathname;
    if(new URL(req.url()).origin!==url.origin){errors.push('foreign origin');return route.abort();}
    if(path==='/gcs/api/view')return route.fulfill({json:{ok:true}});
    if(path==='/gcs/api/state')return route.fulfill({json:state});
    if(path==='/gcs/api/trial'){
      const json={...state.motion,water_task_version:3,water_task_sha256:taskProof,...readback};
      if(readback)await new Promise(resolve=>setTimeout(resolve,80));
      return route.fulfill({json});
    }
    if(path==='/gcs/api/depth'){
      assert.deepEqual(req.postDataJSON(),{action:'zero',device_id:'mock',boot_id:7});
      return route.fulfill({json:{device_id:'mock',boot_id:7,zeroed:true}});
    }
    if(path==='/gcs/api/discovery'&&req.method()==='GET')return route.fulfill({json:{devices:[]}});
    if(path==='/gcs/api/servos/group'&&c5Only){
      const p=req.postDataJSON();
      assert.equal(p.action,'current_protection');
      state.motion.protection_enabled=p.enabled;
      return route.fulfill({json:{device_id:'mock',boot_id:state.motion.boot_id}});
    }
    if(path==='/gcs/api/stop'){
      stops++;
      return route.fulfill({json:stops===1?{ok:false,message:'PWM 关断异常'}:{ok:true,pwm_stopped:true,message:'主板已确认全部 PWM 停止'}});
    }
    if(path==='/gcs/api/motion'&&req.method()==='POST'){
      const p=req.postDataJSON();sent.push(p);
      if(p.action==='water_upload'){
        readback={water_plan:{plan_id:sent.length,id:p.trial_id,wrist:p.wrist,weight_mn:p.weight_mn,
          w4_extra_um:p.wrist===2?680:0,parameter_revision:p.parameter_revision,prior_session:p.prior_session,task:{...p.water_task}}};
        if(dropTaskField)delete readback.water_plan.task[dropTaskField];
      }else{
        assert.equal(p.action,'water_launch');
        assert.equal(p.plan_id,readback.water_plan.plan_id);
        readback={pool_trial_state:'waiting_placement',parameter_revision:p.parameter_revision+1,water:readback.water_plan};
      }
      return route.fulfill({json:{accepted:true}});
    }
    if(path==='/gcs/api/board/diagnostics')return route.fulfill({json:{device_id:'mock',boot_id:8,reset_reason_name:'panic',
      crash:{available:true,pc:1234,stack_min_free_bytes:{servo_test:1600}}}});
    if(path==='/gcs/api/board-log/export')return route.fulfill({body:'{}\n',headers:{'X-Motion-Samples':'3000','X-Motion-Transfer':'DML1','X-Motion-Reused':'0'}});
    errors.push(path);return route.abort();
  });
  page.setDefaultTimeout(7500);
  await page.goto(url+(field?'':'?legacy=1')+'#motion');
  if(field){
    await page.waitForSelector('#trial-profile');
    state.link.version='1.9.6-n8r8';
    await push({boot_id:8,water_route:'w480-route-v1',water_c4:c4Id,water_c4_sha256:c4Sha,water_w480_delay:true,
      water_c5:c5Id,water_c5_proof:c5Proof,water_c5_sha256:c5Sha,water_direct_id:15,water_grasp_lead:true,
      overcurrent_stop_supported:true,protection_enabled:true,water_allocator:'r66-coord-v1',
      water_wrist_grasp:'r66-wrist-grasp-v3',water_grasp_lift:'c4-grasp-v1',water_grasp_release_on_reach:true});
    for(const key of ['hold','forward','hover','straight','rise','cruise','cycle','grasp']){
      await page.selectOption('#trial-profile',key);
      await page.waitForSelector('#trial-upload:enabled');
      assert.ok(await page.isDisabled('#trial-start'));
      assert.ok(await page.isHidden('#c5-open')&&await page.isHidden('#grasp-c4')&&await page.isHidden('#wrist-assist'));
      assert.ok(await page.isVisible('#trial-current')&&await page.isVisible('#stop'));
      assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),name+' '+key);
      await page.click('#trial-upload');
      await page.waitForSelector('#trial-start:enabled');
      const t=sent.at(-1).water_task;
      assert.equal(key==='grasp'?t.grasp_c4_beta_pct:t.w480_beta_pct,50);
      assert.equal(t.log_enabled,true);
      await page.evaluate(()=>window.scrollTo({top:0,behavior:'instant'}));
      if(key==='forward'){
        for(const id of ['#forward_pct','#forward-slider']){
          const r=await page.locator(id).boundingBox();
          assert.ok(r.x>=0&&r.x+r.width<=width&&r.y+r.height<=height);
        }
      }
      if(['cycle','grasp','rise','hold'].includes(key))
        await page.screenshot({path:join(tmpdir(),'field-'+key+'-'+name+'.png'),fullPage:true});
    }
    await page.click('#trial-start');
    await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
    assert.deepEqual(errors,[]);
    await page.close();
    console.log(name,'field profiles: 8 mode uploads, C4 launch and responsive layout passed');
    return;
  }
  assert.equal(await page.locator('#top #stop').count(),1);
  assert.equal(await page.locator('#water-stop,#pool-trial-stop,#sweep-stop,#air-stop').count(),0);
  await page.waitForSelector('#trial-upload:enabled');
  assert.ok(await page.isDisabled('#trial-start'));
  if(offline&&c5Only){
    state.link.version='1.9.0-n8r8';
    await page.check('#c5-open');
    assert.ok(await page.isDisabled('#trial-upload'));
    await push({boot_id:8,water_c4:c4Id,water_c4_sha256:c4Sha,water_w480_delay:true,water_c5:c5Id,water_c5_proof:c5Proof,water_c5_sha256:c5Sha,
      overcurrent_stop_supported:true,protection_enabled:true,water_allocator:'r66-coord-v1'});
    await page.waitForSelector('#trial-upload:enabled');
    assert.equal(await page.inputValue('#a_deg'),'54.9');
    assert.equal(await page.inputValue('#b_deg'),'54.9');
    assert.equal(await page.locator('#c5-settings input[type=range]').count(),1);
    assert.ok(await page.isChecked('#trial-current'));
    assert.ok(!await page.isChecked('#stop-at-end'));
    for(const [k,value] of Object.entries({depth_kp:1.8,depth_ki:.04,depth_kd:4,yaw_kp:.08,yaw_kd:.035}))
      assert.equal(Number(await page.inputValue('#'+k)),value);
    await page.focus('#w480_beta_pct');
    await page.keyboard.press('End');
    assert.equal(await page.inputValue('#w480_beta_pct'),'100');
    await page.uncheck('#c5-open');
    assert.equal(await page.inputValue('#b_deg'),'40');
    await page.check('#c5-open');
    assert.equal(await page.inputValue('#w480_beta_pct'),'100');
    await page.click('#trial-upload');
    await page.waitForSelector('#trial-start:enabled');
    assert.equal(sent.at(-1).clearance_sha256,c5Proof);
    assert.equal(sent.at(-1).water_task.w480_beta_pct,100);
    assert.ok(!Object.hasOwn(sent.at(-1).water_task,'c5_up_mn'));
    await page.focus('#w480_beta_pct');
    await page.keyboard.press('Home');
    assert.ok(await page.isDisabled('#trial-start'));
    await page.check('#full-wrist');
    assert.ok(await page.isHidden('#c5-row')&&await page.isHidden('#wrist-assist'));
    await page.fill('#w480_wrist_hz','0.90');
    assert.equal(await page.inputValue('#w480_delay_s'),'5');
    await page.fill('#w480_delay_s','8');
    await page.check('#stop-at-end');
    await page.focus('#w480_beta_pct');
    await page.keyboard.press('Home');
    assert.ok(await page.isChecked('#trial-current'));
    page.once('dialog',d=>d.accept());
    await page.click('#trial-current');
    await page.waitForFunction(()=>!document.getElementById('trial-current').checked&&!document.getElementById('trial-current').disabled);
    assert.ok(await page.isChecked('#stop-at-end'));
    await page.click('#trial-current');
    await page.waitForFunction(()=>document.getElementById('trial-current').checked&&!document.getElementById('trial-current').disabled);
    await page.click('#trial-upload');
    await page.waitForSelector('#trial-start:enabled');
    assert.equal(sent.at(-1).water_task.w480_beta_pct,0);
    assert.equal(sent.at(-1).water_task.w480_wrist_hz,.9);
    assert.equal(sent.at(-1).water_task.w480_delay_s,8);
    assert.equal(sent.at(-1).water_task.forward_pct,0);
    assert.equal(sent.at(-1).water_task.stop_at_end,true);
    assert.equal(sent.at(-1).trial_id,16);
    await page.evaluate(()=>window.scrollTo({top:0,behavior:'instant'}));
    await page.screenshot({path:join(tmpdir(),'c5-'+name+'.png'),fullPage:true});
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    await page.click('#trial-start');
    await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
    assert.deepEqual(sent.map(p=>p.action),['water_upload','water_upload','water_launch']);
    readback.pool_trial_state='running';
    Object.assign(readback.water,{model_source:c5Id,model_sha256:c5Sha,request_fx_fz_mz:[0,480,4],
      wrist_phase:'fin',wrist_close_ms:400,wrist_cycle_ms:1250,wrist_stroke_pct:100,
      wrist_strokes:2,wrist_pwm_us:500,wrist_trim_mn:77,proxy_fx_fz_mz:[0,475,3.91],trim_mn:7,control_flags:1024|128});
    await push({active:true,pwm_enabled:true,pool_trial_state:'running',pool_trial_id:readback.water.id,
      parameter_revision:readback.parameter_revision,session_id:1});
    await page.waitForSelector('#w480-live:visible');
    assert.equal(await page.textContent('#force-goal-1'),'480.0');
    assert.equal(await page.textContent('#live-wrist-phase'),'纯鳍精调');
    assert.equal(await page.textContent('#force-model-2'),'3.91');
    assert.match(await page.textContent('#force-status'),/竖推限幅.*PWM 限速/);
    await page.screenshot({path:join(tmpdir(),'w480-live-'+name+'.png'),fullPage:true});
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    for(const [wrist_phase,wrist_pwm_us] of [['close',1200],['recover',500],['fin',500]]){
      Object.assign(readback.water,{wrist_phase,wrist_pwm_us});
      await push({water_progress:{wrist:readback.water.wrist,wrist_phase,wrist_pwm_us}});
      await page.waitForFunction(expected=>document.getElementById('force-model-2').textContent===expected,
        wrist_phase==='fin'?'3.91':'--');
      assert.equal(await page.textContent('#force-goal-1'),'480.0');
    }
    assert.deepEqual(errors,[]);
    await page.close();
    console.log(name,'offline: C5 gating, draft isolation, beta limits, re-upload and launch passed');
    return;
  }
  if(offline&&wristOnly){
    state.link.version='1.7.0-n8r8';
    await push({water_allocator:'r66-coord-v1',water_wrist_assist:'r66-wrist-v2',parameter_revision:2});
    await page.check('#wrist-assist');
    await page.waitForSelector('#trial-upload:enabled');
    const level=page.locator('#wrist_aggression');
    assert.equal(await level.inputValue(),'50');
    await level.press('End');
    assert.ok(await page.isDisabled('#trial-upload'));
    assert.match(await page.innerText('#wrist-status'),/仅支持标准档/);
    await page.click('#wrist-standard');
    await page.waitForSelector('#trial-upload:enabled');
    state.link.version='1.7.1-n8r8';
    await push({boot_id:8,water_wrist_aggression:'r66-wrist-aggression-v1'});
    await level.fill('75');
    await page.waitForSelector('#trial-upload:enabled');
    assert.match(await page.innerText('#wrist-gate'),/70%/);
    assert.match(await page.innerText('#wrist-depth-line'),/6\.13 cm/);
    await page.click('#trial-upload');
    await page.waitForSelector('#trial-start:enabled');
    assert.equal(sent[0].water_task.wrist_aggression,75);
    await level.press('Home');
    assert.ok(await page.isDisabled('#trial-start'));
    await page.click('#trial-upload');
    await page.waitForSelector('#trial-start:enabled');
    assert.match(await page.innerText('#command-status'),/介入激进度 0/);
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth&&
      [...document.querySelectorAll('#wrist-gait label,.wrist-level, #wrist-gate')].every(e=>e.scrollWidth<=e.clientWidth+1)));
    await page.evaluate(()=>window.scrollTo(0,0));
    await page.screenshot({path:join(tmpdir(),'wrist-level-'+name+'.png'),fullPage:true});
    await page.click('#trial-start');
    await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
    assert.ok(await level.isDisabled());
    assert.equal(sent[2].water_task.wrist_aggression,0);
    assert.equal(sent[2].water_task.wrist_variable,undefined);
    readback=null;
    await push({boot_id:9,session_id:1,parameter_revision:4,pool_trial_state:'idle'});
    await page.waitForSelector('#trial-upload:enabled');
    const variable=page.locator('#wrist_variable');
    assert.ok(await variable.isDisabled());
    const importWrist=file=>page.setInputFiles('#package-file',fileURLToPath(new URL('./examples/'+file,import.meta.url)));
    await importWrist('water-wrist-variable-16.json');
    await page.waitForSelector('#wrist_variable:checked');
    assert.ok(await page.isDisabled('#trial-upload'));
    state.link.version='1.7.2-n8r8';
    await push({boot_id:10,water_wrist_variable:'r66-wrist-variable-v1'});
    await page.waitForSelector('#trial-upload:enabled');
    await importWrist('water-wrist-16.json');
    await page.waitForSelector('#wrist_variable:not(:checked)');
    await page.click('#defaults');
    await page.waitForSelector('#wrist_variable:checked');
    assert.match(await page.innerText('#wrist-depth-line'),/3\.94 cm/);
    assert.match(await page.innerText('#wrist-cycle'),/0\.83 至 1\.00 Hz/);
    dropTaskField='wrist_variable';
    await page.click('#trial-upload');
    await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('草稿不一致'));
    assert.ok(await page.isDisabled('#trial-start'));
    dropTaskField=null;
    await page.click('#trial-upload');
    await page.waitForSelector('#trial-start:enabled');
    await page.click('#trial-start');
    await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
    assert.ok(sent.length===6&&sent.slice(3).every(p=>p.water_task.wrist_variable===true));
    const progress={wrist:2,wrist_phase:'close',wrist_strokes:0,wrist_pwm_us:1100,wrist_trim_mn:70,
      wrist_close_ms:216,wrist_cycle_ms:1016,wrist_stroke_pct:81.6};
    readback={water:readback.water};
    await push({parameter_revision:5,session_id:2,pool_trial_id:16,pool_trial_state:'running',
      active:true,pwm_enabled:true,water_progress:progress});
    await page.waitForSelector('#wrist-variable-live:visible');
    assert.ok(await variable.isDisabled());
    assert.equal(await page.innerText('#live-wrist-close'),'216');
    await push({water_progress:{...progress,wrist_strokes:1,wrist_close_ms:326,wrist_cycle_ms:1126,wrist_stroke_pct:51.8}});
    assert.equal(await page.innerText('#live-wrist-close'),'326');
    assert.equal(await page.innerText('#live-wrist-cycle'),'1126');
    assert.equal(await page.innerText('#live-wrist-stroke'),'51.8');
    assert.equal(await page.innerText('#live-wrist-hz'),'0.89');
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth&&
      [...document.querySelectorAll('#wrist-variable-live output,#wrist-gait label')].every(e=>e.scrollWidth<=e.clientWidth+1)));
    await page.evaluate(()=>window.scrollTo(0,0));
    await page.screenshot({path:join(tmpdir(),'wrist-variable-'+name+'.png'),fullPage:true});
    readback=null;
    state.link.version='1.7.5-n8r8';
    await push({boot_id:11,parameter_revision:6,pool_trial_id:0,pool_trial_state:'idle',
      active:false,pwm_enabled:false,water_progress:null,water_controller:null,water_wrist_grasp:'r66-wrist-grasp-v3'});
    await importWrist('water-grasp-16.json');
    await page.waitForSelector('#wrist-grasp:checked');
    assert.ok(await page.isDisabled('#trial-upload'));
    await push({boot_id:12,water_controller:'r66-pilot9-adaptive-v1',water_wrist_grasp:null});
    await page.waitForSelector('#trial-upload:disabled');
    await push({boot_id:13,water_wrist_grasp:'r66-wrist-grasp-v3'});
    await page.waitForSelector('#trial-upload:enabled');
    assert.equal(await page.inputValue('#grasp_release_cm'),'20');
    assert.ok(!await page.isChecked('#grasp_auto_release'));
    await page.click('#trial-upload');
    await page.waitForSelector('#trial-start:enabled');
    await page.click('#trial-start');
    await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
    assert.equal(sent.length,8);
    for(const p of sent.slice(6)){
      const t=p.water_task;
      assert.ok(t.wrist_grasp && !t.wrist_reverse && !t.wrist_assist && !t.grasp_auto_release);
      assert.equal(t.min_hz,.2);assert.equal(t.grasp_close_ms,1200);assert.equal(t.grasp_dwell_ms,100);assert.equal(t.forward_pct,0);
    }
    readback={water:readback.water};
    await push({parameter_revision:7,session_id:3,pool_trial_id:16,pool_trial_state:'running',
      active:true,pwm_enabled:true,water_progress:{wrist:2,wrist_phase:'lift',wrist_strokes:1,wrist_pwm_us:500,wrist_trim_mn:80}});
    await page.waitForSelector('#grasp-live:visible');
    assert.equal(await page.innerText('#live-wrist-phase'),'抓持上浮');
    assert.equal(await page.innerText('#live-wrist-pwm'),'500');
    assert.ok(await page.isHidden('#wrist-variable-live'));
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    await page.evaluate(()=>window.scrollTo(0,0));
    await page.screenshot({path:join(tmpdir(),'grasp-'+name+'.png'),fullPage:true});
    assert.deepEqual(errors,[]);
    console.log(name,'offline: wrist legacy, aggression, variable, network gating, grasp launch and closed hold passed');
    await page.close();
    return;
  }
  if(offline){
    // A 1.5 board can advertise coordination without maneuver support.
    await push({water_allocator:'r66-coord-v1',parameter_revision:2});
    const option=page.getByRole('checkbox',{name:'机动优先（试验）'});
    const fast=page.getByRole('checkbox',{name:'快拍慢回（试验）'});
    const fastDefaults={fast_stroke:true,stroke_ratio:1.5,lift_ratio:1};
    const stroke=page.getByRole('slider',{name:'快拍相位倍率'});
    const lift=page.getByRole('slider',{name:'上浮双程倍率'});
    const select=id=>page.locator('[name=kind][value="'+id+'"]+span').click();
    const downloadJson=async selector=>{
      const event=page.waitForEvent('download');
      await page.click(selector);
      const file=await event,data=JSON.parse(readFileSync(await file.path(),'utf8'));
      if(data.water_task?.fast_stroke)assert.match(file.suggestedFilename(),/-maneuver-fast\.json$/);
      return data;
    };
    const load=async (id,changes)=>{
      const path=fileURLToPath(new URL('./examples/water-maneuver-'+id+'.json',import.meta.url));
      const pkg=JSON.parse(readFileSync(path,'utf8'));
      if(changes)Object.assign(pkg.water_task,changes);
      await page.setInputFiles('#package-file',changes?
        {name:'draft.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(pkg))}:path);
      await page.waitForFunction(p=>Number(document.querySelector('[name=kind]:checked').value)===p.trial_id&&
        document.querySelector('#maneuver').checked&&document.querySelector('#fast-stroke').checked===!!p.water_task.fast_stroke&&
        document.querySelector('#forward_pct').valueAsNumber===p.water_task.forward_pct&&
        document.querySelector('#command-status').textContent.includes('已导入'),pkg);
      assert.equal(await page.inputValue('#ballast_g'),'30');
      assert.deepEqual(await downloadJson('#export-task'),pkg);
      return pkg;
    };
    assert.ok(await option.isVisible()&&!await option.isChecked()&&await option.isDisabled());
    assert.equal(await page.inputValue('[name=kind]:checked'),'15');
    assert.deepEqual(await page.locator('[name=kind]+span').allTextContents(),['定深锁航','锁航前进','悬停抗扰','前进(不锁航)']);
    assert.ok(await page.isHidden('#forward-row')&&await fast.isDisabled()&&!await fast.isChecked());
    assert.ok(await page.isHidden('#fast-ratios'));
    await select(16);await page.waitForSelector('#trial-upload:enabled');
    assert.equal(await page.inputValue('#forward_pct'),'50');
    assert.equal(await page.inputValue('#forward-slider'),'50');
    assert.ok(await page.isHidden('#forward-guard'));
    const checkLayout=async()=>assert.ok(await page.evaluate(()=>{
      const labels=Array.from(document.querySelectorAll('[name=kind]+span'));
      const pct=document.querySelector('#forward_pct'),slider=document.querySelector('#forward-slider');
      const visible=el=>{
        const r=el.getBoundingClientRect();
        return r.width>0&&r.height>0&&r.left>=0&&r.right<=innerWidth&&el.scrollWidth<=el.clientWidth;
      };
      return document.documentElement.scrollWidth<=innerWidth&&labels.every(visible)&&
        labels[0].getBoundingClientRect().top===labels[1].getBoundingClientRect().top&&
        !document.querySelector('#tune').open&&!pct.closest('details')&&visible(pct)&&visible(slider)&&
        slider.getBoundingClientRect().bottom<=innerHeight;
    }));
    await checkLayout();
    await page.screenshot({path:join(tmpdir(),'forward-'+name+'.png')});
    if(width<500){
      await page.setViewportSize({width:320,height:720});await checkLayout();
      await page.setViewportSize({width,height});
    }
    await page.fill('#forward-slider','64');assert.equal(await page.inputValue('#forward_pct'),'64');
    await page.fill('#forward_pct','0');assert.equal(await page.inputValue('#forward-slider'),'0');
    await select(11);assert.equal(await page.inputValue('#forward_pct'),'100');
    assert.match(await page.innerText('#plan'),/前进\(不锁航\)/);
    await select(16);assert.equal(await page.inputValue('#forward_pct'),'0');
    assert.match(await page.innerText('#plan'),/零推进对照/);
    await select(15);
    await page.evaluate(()=>localStorage.setItem('r66.task.v3.16.2',JSON.stringify({
      forward_pct:100,run_s:11,maneuver:true,fast_stroke:true,stroke_ratio:2,lift_ratio:1.8
    })));
    await push({fresh:true});await select(16);
    assert.equal(await page.inputValue('#forward_pct'),'100');
    assert.ok(!await option.isChecked()&&!await fast.isChecked());
    assert.ok(await page.isVisible('#forward-guard')&&await page.isDisabled('#trial-upload'));
    await page.check('#confirm-forward');assert.ok(await page.isEnabled('#trial-upload'));
    await select(15);await select(16);
    assert.ok(!await page.isChecked('#confirm-forward')&&await page.isDisabled('#trial-upload'));
    await page.click('#defaults');
    assert.equal(await page.inputValue('#forward_pct'),'50');
    assert.ok(await page.isHidden('#forward-guard')&&await page.isEnabled('#trial-upload'));
    await load(16,{forward_pct:0});
    assert.ok(await page.isVisible('#forward-zero'));
    assert.match(await page.innerText('#plan'),/零推进对照（0%）/);
    assert.doesNotMatch(await page.innerText('#plan'),/前进/);
    await push({fresh:true});
    for(const id of [15,16]){
      await load(id);
      assert.ok(await page.isDisabled('#trial-upload')&&await page.isDisabled('#trial-start'));
      assert.match(await page.innerText('#maneuver-status'),/未确认/);
      await option.uncheck();
      assert.ok(!Object.hasOwn((await downloadJson('#export-task')).water_task,'maneuver'));
      await page.waitForSelector('#trial-upload:enabled');
    }
    assert.equal(sent.length,0);
    for(const id of [10,11]){
      await select(id);
      assert.ok(await page.isHidden('#maneuver')&&await page.isHidden('#fast-stroke'));
    }
    for(const id of [15,16]){
      readback=null;
      state.link.version='1.6.0-n8r8';
      await push({boot_id:id,water_allocator:'r66-coord-v1',pool_trial_state:'idle',active:false,pwm_enabled:false,
        water_maneuver:'r66-maneuver-v1'});
      await select(id);
      await page.waitForSelector('#maneuver:enabled');
      assert.ok(!await option.isChecked());
      await option.check();assert.ok(await fast.isDisabled());
      await load(id,fastDefaults);
      assert.ok(await fast.isChecked()&&await page.isDisabled('#trial-upload')&&await page.isDisabled('#trial-start'));
      assert.match(await page.innerText('#fast-stroke-status'),/未确认/);
      await fast.uncheck();assert.ok(await option.isChecked()&&await page.isEnabled('#trial-upload'));
      assert.ok(await page.isHidden('#fast-ratios'));
      await option.uncheck();
      const pkg=await load(id),before=sent.length;
      await push({fresh:true});
      assert.ok(await page.isEnabled('#trial-upload')&&await page.isDisabled('#trial-start'));
      if(id===16)assert.match(await page.innerText('#plan'),/推进 80%/);
      else assert.equal(await page.inputValue('#yaw_kp'),'0.085');
      dropTaskField='maneuver';
      await page.click('#trial-upload');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('不一致'));
      assert.ok(await page.isDisabled('#trial-start'));
      assert.equal(sent.length,before+1);
      dropTaskField=null;
      await page.click('#trial-upload');await page.waitForSelector('#trial-start:enabled');
      await option.uncheck();assert.ok(await page.isDisabled('#trial-start'));
      await option.check();assert.ok(await page.isDisabled('#trial-start'));
      await page.click('#trial-upload');await page.waitForSelector('#trial-start:enabled');
      readback.water_plan.task.yaw_kp=.12;
      await page.click('#trial-start');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('回读已变化'));
      assert.equal(sent.length,before+3);
      await push({fresh:true});
      await page.click('#trial-upload');await page.waitForSelector('#trial-start:enabled');
      assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
      await page.evaluate(()=>scrollTo(0,0));
      await page.screenshot({path:join(tmpdir(),'maneuver-'+id+'-'+name+'.png'),fullPage:true});
      const plan=readback.water_plan.plan_id;
      await page.click('#trial-start');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
      assert.equal(sent.at(-1).plan_id,plan);
      assert.deepEqual(sent.slice(before).map(p=>p.action),[...Array(4).fill('water_upload'),'water_launch']);
      for(const request of sent.slice(before)){
        assert.equal(request.trial_id,id);assert.equal(request.clearance_sha256,taskProof);
        assert.deepEqual(request.water_task,pkg.water_task);
      }
      await push({pool_trial_state:'running',pool_trial_id:id,water_progress:{wrist:2},pwm_enabled:true,active:true});
      await page.waitForFunction(()=>document.querySelector('#running-task').textContent.includes('机动优先'));
      if(id===16)assert.match(await page.innerText('#running-task'),/锁航前进 · 推进 80%/);
      await push({fresh:false});assert.ok(await page.isDisabled('#trial-start'));
      await push({fresh:true});
      if(id===15)await page.click('.water-review summary');
      const log=onlineFixture(id,id===16?80:0);
      await page.setInputFiles('#wr-log',{name:'offline.jsonl',mimeType:'application/x-ndjson',buffer:Buffer.from(log.jsonl())});
      await page.waitForFunction(id=>document.querySelector('#wr-session').selectedOptions[0]?.textContent.includes(id===15?'定深锁航':'协同控制'),id);
      assert.match(await page.innerText('#wr-metrics'),/裸鳍 Z\/K\/R 形态先验/);
      const [review]=(await downloadJson('#wr-export')).runs;
      assert.equal(review.trial,id);assert.equal(review.task.model.provider,'r66-zkr-v1');
      assert.equal(review.maneuver.maneuver_frames,150);
      assert.ok(Math.abs(review.coord.tail_z_residual_mn-25.921539)<.00001);
      assert.equal(sent.length,before+5);
    }
    const checkRatioLayout=async()=>assert.ok(await page.evaluate(()=>{
      const group=document.querySelector('#fast-ratios'),[a,b]=group.querySelectorAll('input');
      const first=a.getBoundingClientRect(),second=b.getBoundingClientRect();
      return !group.hidden&&first.width>0&&second.width>0&&first.right<second.left&&first.top===second.top&&
        [...group.querySelectorAll('div,small,span')].every(el=>el.scrollWidth<=el.clientWidth)&&
        document.documentElement.scrollWidth<=innerWidth;
    }));
    for(const id of [15,16]){
      const before=sent.length;
      readback=null;
      await push({boot_id:100+id,pool_trial_state:'idle',active:false,pwm_enabled:false,
        water_fast_stroke:'r66-fast-v1'});
      await select(id);await page.waitForSelector('#maneuver:enabled');
      assert.ok(!await option.isChecked()&&!await fast.isChecked()&&await fast.isDisabled());
      await option.check();assert.match(await page.innerText('#fast-stroke-status'),/默认关闭/);
      await fast.check();
      assert.match(await page.innerText('#fast-stroke-status'),/同频.*最高倍率.*非整拍倍速/);
      const notes=await page.innerText('#fast-notes');
      assert.match(notes,/满转或满推.*B 快程峰值目标最高 2 倍.*非实测/);
      assert.match(notes,/上浮 1\.00 关闭.*偏深且无明显前进或转向.*双程对称加速.*抵消水平分量/);
      assert.match(notes,/0\.066s\/60°.*909\.09°\/s.*200Hz 量化指令上限 900°\/s/);
      assert.equal(await page.innerText('#stroke_ratio-value'),'1.50×');
      assert.equal(await page.innerText('#lift_ratio-value'),'1.00×');
      await checkRatioLayout();
      if(width<500&&id===16){
        await page.setViewportSize({width:320,height:720});await checkRatioLayout();
        await page.setViewportSize({width,height});
      }
      for(const [slider,max] of [[stroke,'2'],[lift,'1.8']]){
        await slider.press('Home');assert.equal(await slider.inputValue(),'1');
        await slider.press('ArrowRight');assert.equal(await slider.inputValue(),'1.05');
        await slider.press('End');assert.equal(await slider.inputValue(),max);
      }
      await page.uncheck('#log_enabled');
      assert.ok(!await fast.isChecked()&&await fast.isDisabled()&&await page.isHidden('#fast-ratios'));
      await page.check('#log_enabled');assert.ok(!await fast.isChecked());
      await fast.check();assert.equal(await stroke.inputValue(),'1.5');assert.equal(await lift.inputValue(),'1');
      await option.uncheck();
      assert.ok(!await fast.isChecked()&&await fast.isDisabled());
      await option.check();await fast.check();
      await push({fresh:true});
      if(id===15){await stroke.press('End');await lift.press('End');}
      const pkg=id===15?await downloadJson('#export-task'):await load(16,{fast_stroke:true,stroke_ratio:1.637,lift_ratio:1.25,forward_pct:0});
      const strokeText=id===15?'2.00×':'1.637×',liftText=id===15?'1.80×':'1.25×';
      assert.equal(await page.innerText('#stroke_ratio-value'),strokeText);
      assert.equal(await page.innerText('#lift_ratio-value'),liftText);
      assert.equal(pkg.water_task.stroke_ratio,id===15?2:1.637);
      assert.equal(pkg.water_task.lift_ratio,id===15?1.8:1.25);
      assert.equal(pkg.water_task.fast_stroke,true);
      assert.equal(pkg.water_task.maneuver,true);
      assert.equal(pkg.water_task.log_enabled,true);
      assert.equal(pkg.water_task.start_hz,1);
      await push({fresh:true});
      readback={water_fast_stroke:'other'};
      await page.click('#trial-upload');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('未发送命令'));
      assert.equal(sent.length,before);
      readback=null;await push({parameter_revision:state.motion.parameter_revision+1});
      await page.waitForSelector('#trial-upload:enabled');
      dropTaskField=id===15?'fast_stroke':'lift_ratio';
      await page.click('#trial-upload');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('不一致'));
      assert.ok(await page.isDisabled('#trial-start'));
      dropTaskField=null;
      await page.click('#trial-upload');await page.waitForSelector('#trial-start:enabled');
      assert.match(await page.innerText('#command-status'),/已回读.*快拍慢回/);
      const adjusted=id===15?stroke:lift;
      await adjusted.press('ArrowLeft');assert.ok(await page.isDisabled('#trial-start'));
      await adjusted.press('ArrowRight');assert.ok(await page.isDisabled('#trial-start'));
      assert.match(await page.innerText('#command-status'),/重新上传/);
      await push({fresh:true});
      await page.click('#trial-upload');await page.waitForSelector('#trial-start:enabled');
      if(id===15)readback.water_plan.task.fast_stroke=1;
      else readback.water_plan.task.stroke_ratio=1.5;
      await page.click('#trial-start');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('回读已变化'));
      assert.equal(sent.length,before+3);
      await push({fresh:true});
      await page.click('#trial-upload');await page.waitForSelector('#trial-start:enabled');
      const ratioReceipt='相位最高 '+strokeText+' · 上浮双程 '+liftText;
      assert.ok((await page.innerText('#command-status')).includes(ratioReceipt));
      await checkRatioLayout();
      await page.evaluate(()=>scrollTo(0,0));
      await page.screenshot({path:join(tmpdir(),'fast-'+id+'-'+name+'.png')});
      await page.click('#trial-start');
      await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
      assert.match(await page.innerText('#command-status'),/快拍慢回/);
      assert.ok(await stroke.isDisabled()&&await lift.isDisabled());
      assert.deepEqual(sent.slice(before).map(p=>p.action),[...Array(4).fill('water_upload'),'water_launch']);
      for(const p of sent.slice(before)){
        assert.equal(p.trial_id,id);assert.deepEqual(p.water_task,pkg.water_task);
      }
      await push({pool_trial_state:'running',pool_trial_id:id,water_progress:{wrist:2},active:true,pwm_enabled:true});
      await page.waitForFunction(()=>document.querySelector('#running-task').textContent.includes('快拍慢回'));
      assert.ok((await page.innerText('#running-task')).includes(ratioReceipt));
      assert.ok(await stroke.isDisabled()&&await lift.isDisabled()&&await page.isDisabled('#trial-upload'));
      if(id===16){
        await select(11);
        assert.match(await page.innerText('#running-task'),/零推进对照（0%）/);
        assert.doesNotMatch(await page.innerText('#running-task'),/前进/);
      }
    }
    assert.deepEqual(errors,[]);assert.equal(stops,0);
    console.log(name,'offline: forward defaults, old-board rejection, #15/#16 maneuver, stroke/lift ratios, launch guards and Z/K/R review passed');
    if(maneuverOnly){await page.close();return;}
    sent.length=0;readback=null;
    state.link.version='1.5.0-n8r8';
    await page.evaluate(()=>localStorage.clear());
    await push({boot_id:7,parameter_revision:1,pool_trial_id:0,pool_trial_state:'idle',pwm_enabled:false,active:false,
      water_progress:undefined,water_maneuver:undefined,water_fast_stroke:undefined,water_allocator:undefined});
    await page.reload();await page.waitForSelector('#trial-upload:enabled');await push({});
  }
  const download=page.waitForEvent('download');
  await page.click('#export-task');
  const exported=await download;
  await page.fill('#run_s','11');
  await page.setInputFiles('#package-file',await exported.path());
  await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已导入'));
  assert.equal(sent.length,0);
  assert.equal(await page.locator('#water-start').count(),0);
  assert.equal(await page.inputValue('#run_s'),'60');
  await page.click('#trial-zero');
  await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('归零已确认'));
  await page.click('#trial-upload');
  await page.waitForSelector('#trial-start:enabled');
  assert.match(await page.innerText('#command-status'),/已回读/);
  assert.equal(sent.length,1);
  assert.equal(sent[0].trial_id,15);assert.equal(sent[0].wrist,2);
  assert.equal(sent[0].water_task.max_hz,1.5);assert.equal(sent[0].prior_session,0);
  assert.equal(sent[0].water_task.a_deg,45);assert.ok(!('clearance_checked' in sent[0]));
  assert.equal(sent[0].clearance_sha256,taskProof);
  assert.match(await page.innerText('#plan'),/A ≤ 45.00°.*在线配平/);
  assert.equal(sent[0].action,'water_upload');
  assert.equal(sent[0].water_task.log_enabled,true);
  assert.equal(sent[0].water_task.ballast_g,null);
  await page.click('#trial-start');
  await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
  assert.equal(sent[1].action,'water_launch');
  await push({pool_trial_id:15,pool_trial_state:'waiting_placement',pool_trial_wait_remaining_ms:19800,
    parameter_revision:2,water_progress:{wrist:2},servo_reason:'pool_trial_wait_placement'});
  assert.ok(await page.isDisabled('#trial-start'));assert.match(await page.innerText('#stage'),/19.8/);
  await push({pool_trial_state:'running',parameter_revision:3,session_id:1,elapsed_ms:12345,current_frequency_hz:1.22,
    servo_reason:'pool_trial_running',pwm_enabled:true,active:true,pulse_us:[1680,1220,0,1320,1780]});
  assert.ok(await page.isDisabled('#trial-zero'));
  assert.equal(await page.innerText('#pulse-1'),'1220');
  assert.equal(await page.innerText('#amp-1'),'0.120');
  assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
  await page.screenshot({path:join(tmpdir(),'pool-'+name+'.png'),fullPage:true});
  await push({reason:'duration_reached_manual_stop',elapsed_ms:61000});
  assert.match(await page.innerText('#stage'),/等待人工急停/);
  assert.equal(stops,0);
  await page.click('#connect');
  assert.ok(await page.isVisible('#connection'));
  await page.getByRole('button',{name:'急停',exact:true}).click();
  await page.waitForFunction(()=>document.querySelector('#stop-status').textContent==='急停未确认');
  assert.ok(await page.isHidden('#connection'));
  assert.match(await page.innerText('#toast'),/PWM 关断异常/);
  assert.equal(stops,1);
  await push({pool_trial_state:'failed',active:false,pwm_enabled:true,servo_reason:'pwm_stop_failed'});
  assert.equal(await page.innerText('#stage'),'停机未确认');
  assert.equal(await page.innerText('#pwm-state'),'PWM 关断未确认');
  assert.ok(await page.isEnabled('#stop'));
  await page.click('#stop');
  await page.waitForFunction(()=>document.querySelector('#toast').textContent.includes('已确认全部 PWM 停止'));
  assert.ok(await page.isHidden('#stop-status'));
  assert.equal(stops,2);
  readback=null;
  await push({boot_id:8,session_id:0,parameter_revision:1,pool_trial_state:'idle',active:false,pwm_enabled:false,
    servo_reason:'idle',reason:'idle'});
  assert.match(await page.innerText('#command-status'),/重启/);
  assert.equal(sent.length,2);
  await page.locator('input[name=wrist][value="1"]+span').click();
  await page.locator('input[name=kind][value="11"]+span').click();
  await page.fill('#run_s','9');await page.click('#tune summary');await page.fill('#ballast_g','45');
  await page.uncheck('#log_enabled');
  await page.fill('#max_hz','1.25');
  await page.fill('#b_deg','32');await page.fill('#forward_pct','60');
  await page.click('#trial-upload');
  await page.waitForSelector('#trial-start:enabled');
  assert.equal(sent.length,3);assert.equal(sent[2].wrist,1);assert.equal(sent[2].trial_id,11);
  assert.equal(sent[2].water_task.max_hz,1.25);assert.equal(sent[2].water_task.b_deg,32);
  assert.equal(sent[2].water_task.forward_pct,60);assert.equal(sent[2].water_task.run_s,9);
  assert.equal(sent[2].water_task.log_enabled,false);assert.equal(sent[2].water_task.ballast_g,45);
  await page.fill('#run_s','12');
  assert.ok(await page.isDisabled('#trial-start'));
  await page.click('#trial-upload');
  await page.waitForSelector('#trial-start:enabled');
  await page.click('#trial-start');
  await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
  assert.equal(sent[4].water_task.run_s,12);
  assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
  await push({pool_trial_state:'waiting_placement',parameter_revision:2});
  readback=null;
  await push({pool_trial_state:'failed',parameter_revision:3,servo_reason:'water_pressure'});
  assert.ok(await page.isDisabled('#trial-start'));
  await page.waitForSelector('#trial-upload:enabled');
  assert.match(await page.innerText('#command-status'),/异常停止/);
  assert.match(await page.innerText('#fault'),/压力/);
  await push({servo_reason:'idle',pool_trial_reason:'yaw_probe_power'});
  assert.match(await page.innerText('#fault'),/电源保护停机，请核对故障记录/);
  for(const button of ['#crash-export','#board-export']){
    const download=page.waitForEvent('download');
    await page.click(button);assert.ok((await download).suggestedFilename().endsWith(button==='#crash-export'?'.json':'.jsonl'));
  }
  await page.locator('input[name=kind][value="16"]+span').click();
  assert.ok(await page.isDisabled('#trial-upload'));
  assert.match(await page.innerText('#running-task'),/未确认协同分配器/);
  readback=null;
  await push({pool_trial_state:'idle',parameter_revision:4,servo_reason:'idle',pool_trial_reason:'idle',water_allocator:'r66-coord-v1'});
  await page.waitForSelector('#trial-upload:enabled');
  assert.equal(await page.inputValue('#forward_pct'),'50');
  assert.ok(await page.isEditable('#b_deg'));
  await page.fill('#forward_pct','0');
  assert.match(await page.innerText('#plan'),/零推进对照/);
  assert.equal(await page.inputValue('#b_deg'),'40');
  assert.ok(!await page.isEditable('#b_deg'));
  await page.click('#trial-upload');
  await page.waitForSelector('#trial-start:enabled');
  assert.equal(sent.at(-1).trial_id,16);
  assert.equal(sent.at(-1).water_task.forward_pct,0);
  assert.match(await page.innerText('#command-status'),/已回读.*零推进对照/);
  await page.fill('#forward_pct','85');
  assert.ok(await page.isDisabled('#trial-start'));
  assert.ok(await page.isEditable('#b_deg'));
  await page.fill('#b_deg','35');
  assert.match(await page.innerText('#plan'),/推进 85%.*模型外推/);
  assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
  await page.waitForFunction(()=>getComputedStyle(document.getElementById('toast')).opacity==='0');
  await push({fresh:true});
  await page.waitForSelector('#trial-upload:enabled');
  assert.ok(await page.isDisabled('#trial-start'));
  await page.evaluate(()=>window.scrollTo(0,0));
  await page.screenshot({path:join(tmpdir(),'coord-'+name+'.png'),fullPage:true});
  await page.click('#trial-upload');
  await page.waitForSelector('#trial-start:enabled');
  assert.equal(sent.at(-1).water_task.b_deg,35);
  await page.click('#trial-start');
  await page.waitForFunction(()=>document.querySelector('#command-status').textContent.includes('已启动'));
  assert.equal(sent.at(-1).action,'water_launch');
  assert.equal(sent.at(-1).trial_id,16);
  assert.equal(sent.at(-1).water_task.forward_pct,85);
  await push({fresh:false});
  assert.ok(await page.isDisabled('#trial-start'));assert.equal(await page.innerText('#pwm-state'),'输出未知');
  assert.deepEqual(errors,[]);
  await page.close();
}
