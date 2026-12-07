/* All state/control responses are simulated in the browser network router.
 * No control request can reach the HTTP service or a physical device. */
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const out=process.argv[2],M=require('../web/motion-math.js');
(async()=>{
 const browser=await chromium.launch({executablePath:'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',headless:true,args:['--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1440,height:1100}});
 const base=await (await fetch('http://127.0.0.1:8896/gcs/api/state')).json();
 let active=false,session=0,stale=false,supported=true,autonomousSupported=true,source='live',config=M.defaults(),generator=M.begin(config),last=Date.now(),endsAt=0,delayFrequency=false,releaseFrequency;
 const calls=[],errors=[],started=Date.now();
 function motion(){const now=Date.now(),t=(now-started)/1000;if(active&&now>=endsAt)active=false;if(active)M.advance(generator,Math.min(.1,(now-last)/1000));last=now;return {device_id:'browser-fixture',protocol:'dumbo_motion_v1',ready:true,boot_id:31,server_ms:now-started,session_id:session,active:stale?null:active,pwm_enabled:stale?null:active,pose_valid:!stale,fresh:!stale,receive_age_ms:stale?999:0,body_rpy_deg:stale?null:[12*Math.sin(t),7*Math.cos(t),t*3%180],pulse_us:!stale&&active?[...generator.output_us]:[null,null,null,null,null],config:generator.config,variable_frequency_available:supported,autonomous_stabilize_available:autonomousSupported,attitude_targets_available:autonomousSupported,current_frequency_hz:generator.current_frequency_hz,target_frequency_hz:generator.config.frequency_hz,phase_rad:generator.phase_rad,reason:active?'running':'idle',remaining_ms:Math.max(0,endsAt-now),accepted:true};}
 await page.route('**/*',async route=>{
   const request=route.request(),u=new URL(request.url());
   if(u.origin!=='http://127.0.0.1:8896')return route.abort();
   const respond=data=>route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(data)});
   if(u.pathname==='/gcs/api/state')return respond({...base,source,link:{...base.link,connected:source==='live'&&!stale},motion:source==='live'?motion():{},servo_group:{ready:true,enabled:active,protection:{latched:false}}});
   if(u.pathname==='/gcs/api/motion'&&request.method()==='GET')return respond({draft:config,motion:motion()});
   if(u.pathname==='/gcs/api/motion'&&request.method()==='POST'){
     const body=request.postDataJSON();calls.push(body);
     if(body.action==='start'){if(body.config.autonomous)assert(body.autonomous_confirmed&&body.attitude_confirmed);active=true;session++;config=body.config;generator=M.begin(config);last=Date.now();endsAt=last+config.duration_s*1000;}
     if(body.action==='stop')active=false;
     if(body.action==='set_frequency'){
       assert.equal(body.boot_id,31);assert.equal(body.session_id,session);assert(active&&supported);
       M.setFrequency(generator,body.frequency_hz);
       if(delayFrequency){const receipt=motion();await new Promise(resolve=>{releaseFrequency=resolve;});return respond(receipt);}
     }
     return respond(motion());
   }
   if(u.pathname==='/gcs/api/motion/save'&&request.method()==='POST'){config=request.postDataJSON();return respond({ok:true,draft:config});}
   if(request.method()!=='GET')return route.abort();
   return route.continue();
 });
 page.on('pageerror',e=>errors.push(e.message));
 await page.goto('http://127.0.0.1:8896/#motion');await page.waitForSelector('#motion-form');
 await page.waitForFunction(()=>document.querySelector('#motion-cad')?.dataset.model);
 const first=await page.locator('#motion-cad').getAttribute('data-pose');await page.waitForTimeout(500);
 assert.notEqual(first,await page.locator('#motion-cad').getAttribute('data-pose'));
 assert(await page.locator('#motion-start').isDisabled());await page.locator('#motion-map-confirm').check();
 await page.waitForFunction(()=>!document.querySelector('#motion-start').disabled);
 await page.locator('#motion-start').click();await page.waitForTimeout(1100);
 assert(calls.some(c=>c.action==='start'));assert(calls.filter(c=>c.action==='heartbeat').length>=2);
 assert(await page.locator('[name="frequency_hz"]').isDisabled());
 await page.locator('#motion-frequency-target').fill('1.2');await page.locator('#motion-frequency-apply').click();
 await page.waitForFunction(()=>document.querySelector('#motion-frequency-confirmed').textContent==='1.20 Hz');
 assert.equal(calls.filter(c=>c.action==='set_frequency').length,1);
 const frequency1=parseFloat(await page.locator('#motion-frequency-current').innerText());
 assert(frequency1>=.5&&frequency1<1.2);await page.waitForTimeout(600);
 assert(parseFloat(await page.locator('#motion-frequency-current').innerText())>frequency1);
 await page.screenshot({path:out+'/motion-live-fixture.png',fullPage:true});
 // Late response from a stopped session must not recreate ownership or renew.
 delayFrequency=true;await page.locator('#motion-frequency-target').fill('.3');await page.locator('#motion-frequency-apply').click();
 for(let n=0;n<40&&!releaseFrequency;n++)await page.waitForTimeout(25);
 assert(releaseFrequency);
 await page.locator('#motion-stop').click();await page.waitForTimeout(200);assert.equal(active,false);
 releaseFrequency();delayFrequency=false;await page.waitForTimeout(200);
 assert(await page.locator('#motion-frequency-apply').isDisabled());
 const count=calls.filter(c=>c.action==='heartbeat').length;await page.waitForTimeout(700);assert.equal(calls.filter(c=>c.action==='heartbeat').length,count);
 await page.locator('#motion-start').click();await page.waitForTimeout(500);await page.evaluate(()=>location.hash='sensors');await page.waitForTimeout(500);assert.equal(active,false);
 await page.evaluate(()=>location.hash='motion');await page.waitForSelector('#motion-form');await page.waitForTimeout(300);
 stale=true;await page.waitForTimeout(600);assert((await page.locator('#motion-source').innerText()).includes('暂停'));
 const frozen=await page.locator('#motion-cad').getAttribute('data-pose');await page.waitForTimeout(400);assert.equal(frozen,await page.locator('#motion-cad').getAttribute('data-pose'));assert(await page.locator('#motion-start').isDisabled());
 stale=false;await page.waitForTimeout(400);assert((await page.locator('#motion-source').innerText()).includes('实时'));assert.equal(active,false);
 supported=false;await page.locator('#motion-map-confirm').check();await page.locator('#motion-start').click();await page.waitForTimeout(400);
 assert(await page.locator('#motion-frequency-apply').isDisabled());assert((await page.locator('#motion-frequency-note').innerText()).includes('不支持'));
 await page.locator('#motion-stop').click();supported=true;autonomousSupported=false;
 await page.waitForFunction(()=>state?.motion?.autonomous_stabilize_available===false);
 await page.locator('[name="autonomous"]').check();await page.locator('#motion-attitude-confirm').check();
 assert(await page.locator('[name="stabilize"]').isChecked());assert(await page.locator('[name="stabilize"]').isDisabled());
 assert(await page.locator('#motion-start').isDisabled());await page.locator('#motion-autonomous-confirm').check();
 assert(await page.locator('#motion-start').isDisabled());autonomousSupported=true;await page.waitForTimeout(300);
 await page.locator('[name="target_roll_deg"]').fill('5');await page.locator('[name="target_pitch_deg"]').fill('-3');await page.locator('[name="duration_s"]').fill('3');
 const heartbeatsBeforeAuto=calls.filter(c=>c.action==='heartbeat').length;
 await page.locator('#motion-start').click();await page.waitForTimeout(900);assert(active);
 assert.equal(calls.filter(c=>c.action==='heartbeat').length,heartbeatsBeforeAuto);
 const lastStart=calls.filter(c=>c.action==='start').at(-1);assert(lastStart.config.autonomous&&lastStart.autonomous_confirmed);assert.equal(lastStart.config.target_roll_deg,5);
 await page.evaluate(()=>scrollTo(0,0));await page.screenshot({path:out+'/motion-autonomous.png',fullPage:true});
 const stopsBeforeLeave=calls.filter(c=>c.action==='stop').length;
 await page.evaluate(()=>{Object.defineProperty(document,'hidden',{configurable:true,get:()=>true});document.dispatchEvent(new Event('visibilitychange'));delete document.hidden;});
 await page.evaluate(()=>location.hash='sensors');await page.waitForTimeout(200);assert(active);assert.equal(calls.filter(c=>c.action==='stop').length,stopsBeforeLeave);
 await page.evaluate(()=>location.hash='motion');await page.waitForSelector('#motion-form');stale=true;await page.waitForTimeout(250);
 assert((await page.locator('#motion-state').innerText()).includes('失联不自动停机'));
 await page.waitForTimeout(1900);stale=false;await page.waitForTimeout(300);assert(!active);
 assert.equal(calls.filter(c=>c.action==='heartbeat').length,heartbeatsBeforeAuto);assert.equal(calls.filter(c=>c.action==='stop').length,stopsBeforeLeave);
 await page.locator('[name="autonomous"]').uncheck();await page.locator('[name="target_roll_deg"]').fill('0');await page.locator('[name="target_pitch_deg"]').fill('0');await page.locator('[name="duration_s"]').fill('15');
 source='offline';await page.waitForTimeout(400);
 const beforePreview=calls.length;await page.locator('#motion-preview').click();await page.waitForTimeout(300);
 await page.locator('#motion-frequency-target').fill('1.0');await page.locator('#motion-frequency-apply').click();
 await page.waitForTimeout(500);assert.equal(await page.locator('#motion-frequency-confirmed').innerText(),'1.00 Hz');
 const previewFrequency=parseFloat(await page.locator('#motion-frequency-current').innerText());assert(previewFrequency>.5&&previewFrequency<1);
 assert.equal(calls.length,beforePreview);assert((await page.locator('#motion-source').innerText()).includes('离线'));
 await page.screenshot({path:out+'/motion-frequency-preview.png',fullPage:true});
 await page.setViewportSize({width:390,height:844});await page.waitForTimeout(150);
 assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
 await page.screenshot({path:out+'/motion-frequency-mobile.png',fullPage:true});
 await page.locator('#motion-preview-stop').click();
 assert.deepEqual(errors,[]);
 const result={passed:true,hardware_io:false,control_requests_intercepted:true,checks:['IMU pose changes','explicit start gate','browser lease','live frequency target and ramp telemetry','late frequency response after stop ignored','manual stop','no renewal after stop','tethered page change stops','stale pose freezes','reconnect does not resume','old firmware capability gate','autonomous explicit consent and capability gate','autonomous targets sent','autonomous no heartbeat','autonomous hidden window and page exit do not stop','autonomous stale status and finite completion','offline preview frequency ramp without control POST','390px responsive view'],errors};
 fs.writeFileSync(out+'/ui-live-fixture.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));await browser.close();
})().catch(e=>{console.error(e);process.exit(1)});
