/* All state/control responses are simulated in the browser network router.
 * No control request can reach the HTTP service or a physical device. */
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const out=process.argv[2],M=require('../web/motion-math.js');
(async()=>{
 const browser=await chromium.launch({executablePath:'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',headless:true,args:['--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1440,height:1100}});
 const base=await (await fetch('http://127.0.0.1:8896/gcs/api/state')).json();
 let active=false,session=0,stale=false,config=M.defaults();const calls=[],errors=[],started=Date.now();
 function motion(){const t=(Date.now()-started)/1000;return {device_id:'browser-fixture',protocol:'dumbo_motion_v1',ready:true,boot_id:31,session_id:session,active:stale?null:active,pwm_enabled:stale?null:active,pose_valid:!stale,fresh:!stale,receive_age_ms:stale?999:0,body_rpy_deg:stale?null:[12*Math.sin(t),7*Math.cos(t),t*3%180],pulse_us:!stale&&active?[1500,Math.round(1500+30*Math.sin(t)),1500,Math.round(1500-30*Math.sin(t)),1500]:[null,null,null,null,null],config,reason:active?'running':'idle',remaining_ms:10000,accepted:true};}
 await page.route('**/*',async route=>{
   const request=route.request(),u=new URL(request.url());
   if(u.origin!=='http://127.0.0.1:8896')return route.abort();
   const respond=data=>route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(data)});
   if(u.pathname==='/gcs/api/state')return respond({...base,source:'live',link:{...base.link,connected:!stale},motion:motion(),servo_group:{ready:true,enabled:active,protection:{latched:false}}});
   if(u.pathname==='/gcs/api/motion'&&request.method()==='GET')return respond({draft:config,motion:motion()});
   if(u.pathname==='/gcs/api/motion'&&request.method()==='POST'){
     const body=request.postDataJSON();calls.push(body);
     if(body.action==='start'){active=true;session++;config=body.config;}
     if(body.action==='stop')active=false;
     return respond(motion());
   }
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
 await page.screenshot({path:out+'/motion-live-fixture.png',fullPage:true});
 await page.locator('#motion-stop').click();await page.waitForTimeout(200);assert.equal(active,false);
 const count=calls.filter(c=>c.action==='heartbeat').length;await page.waitForTimeout(700);assert.equal(calls.filter(c=>c.action==='heartbeat').length,count);
 await page.locator('#motion-start').click();await page.waitForTimeout(500);await page.evaluate(()=>location.hash='sensors');await page.waitForTimeout(500);assert.equal(active,false);
 await page.evaluate(()=>location.hash='motion');await page.waitForSelector('#motion-form');await page.waitForTimeout(300);
 stale=true;await page.waitForTimeout(600);assert((await page.locator('#motion-source').innerText()).includes('暂停'));
 const frozen=await page.locator('#motion-cad').getAttribute('data-pose');await page.waitForTimeout(400);assert.equal(frozen,await page.locator('#motion-cad').getAttribute('data-pose'));assert(await page.locator('#motion-start').isDisabled());
 stale=false;await page.waitForTimeout(400);assert((await page.locator('#motion-source').innerText()).includes('实时'));assert.equal(active,false);
 assert.deepEqual(errors,[]);
 const result={passed:true,hardware_io:false,control_requests_intercepted:true,checks:['IMU pose changes','explicit start gate','browser lease','manual stop','no renewal after stop','page change stops','stale pose freezes','reconnect does not resume'],errors};
 fs.writeFileSync(out+'/ui-live-fixture.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));await browser.close();
})().catch(e=>{console.error(e);process.exit(1)});
