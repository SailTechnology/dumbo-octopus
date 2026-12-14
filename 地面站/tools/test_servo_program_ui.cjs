/* Browser integration. Every POST is intercepted; no hardware command can escape. */
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const baseUrl=process.env.STATION_TEST_URL||'http://127.0.0.1:8872';
const out=process.argv[2];
(async()=>{
 const browser=await chromium.launch({executablePath:'C:/Program Files/Google/Chrome/Application/chrome.exe',headless:true});
 const page=await browser.newPage({viewport:{width:1440,height:1100}});
 const base=await (await fetch(baseUrl+'/gcs/api/state')).json();
 const parameters={min_angle:660,neutral:2048,max_angle:3436,min_pulse_us:500,max_pulse_us:2500,inversion:1,
   deadband:1,gain:10,damping:0,soft_start:1,max_power:150,stall_time_ms:3000,stall_power:1};
 let session={active:false},fresh=true,phase='',groupActive=false;const calls=[],errors=[];
 const ws=await(await fetch(baseUrl+'/gcs/api/workspace')).json();
 for(const c of ws.servos.channels){c.parameters={...parameters};c.label=['左鳍 A','左鳍 B','右鳍 A','右鳍 B','收腕'][c.id];ws.readbacks[String(c.id)]={servo:c.id,device_id:'fixture000001',snapshot_id:'snapshot',valid:true,parameters:{...parameters}};}
 await page.route('**/*',async route=>{
   const req=route.request(),u=new URL(req.url());
   if(u.origin!==baseUrl)return route.abort();
   const reply=data=>route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(data)});
   if(u.pathname==='/gcs/api/workspace')return reply(ws);
   if(u.pathname==='/gcs/api/state')return reply({...base,source:'live',ptk_snapshot_id:'snapshot',link:{...base.link,connected:fresh,
     device_id:'fixture000001',version:'0.9.0-n8r8',url:'http://127.0.0.2',age_ms:fresh?80:3400,rssi_dbm:-54},
     transport:{sample_count:64,success_percent:98.4,mean_rtt_ms:70,control:{protocol:'dumbo_control_v1',commands:phase?[{label:'开始往复',phase,error:phase==='unknown'?'等待主板回执':''}]:[]}},
     channels:base.channels.map(c=>({...c,current_a:.12})),
     servo_group:{ready:true,enabled:!!session.active||groupActive,test_active:groupActive,pwm_frequency_hz:200,protection:{enabled:true,current_limit_a:[5,5,5,5,5]}},
     capabilities:{...base.capabilities,ptk_read:true,ptk_servos:[0,1,2,3,4],servo_control:true,servo_write:true},servo_live:{...session,telemetry_fresh:fresh}});
   if(req.method()==='POST'){
     if(u.pathname==='/gcs/api/servos/live'){
       const b=req.postDataJSON();calls.push(b);
       if(b.action==='oscillate')session={active:true,oscillating:true,execution:'onboard',telemetry_fresh:true,
         id:'fixture:7:1',servo:b.servo,parameters,half_period_s:b.half_period_s,sweep_position:2048};
       else if(b.action==='sweep_speed'){assert.equal(b.id,session.id);session.half_period_s=b.half_period_s;}
       else if(b.action==='stop')session={...session,active:false,oscillating:false,stop_confirmed:true};
       else throw Error('Unexpected continuous-control POST: '+b.action);
       if(b.action==='oscillate')phase='queued';else if(b.action==='stop')phase='completed';
       return reply(session);
     }
     if(u.pathname==='/gcs/api/servos/group'&&req.postDataJSON().action==='test'){calls.push(req.postDataJSON());groupActive=true;return reply({device_id:'fixture000001',accepted:true,ready:true,enabled:true,test_active:true});}
     return route.fulfill({status:409,contentType:'application/json',body:JSON.stringify({error:'fixture blocked non-test mutation'})});
   }
   return route.continue();
 });
 page.on('pageerror',e=>errors.push(e.message));
 try {
   await page.goto(baseUrl+'/#servos');await page.waitForSelector('#servo-sweep-start');
   assert.equal(await page.locator('[data-servo-channel]').count(),5);
   assert.equal(await page.locator('.workbench-tabs').count(),0);
   assert(await page.locator('#servo-live-start').isVisible());assert(await page.locator('#servo-live-stop').isVisible());
   assert(!(await page.locator('#servo-sweep-stop').isVisible()));
   await page.locator('[data-servo-channel="0"]').click();await page.locator('[data-servo-channel="4"]').click();
   assert.equal(calls.length,0);
   assert((await page.locator('#servo-link-rssi').innerText()).includes('-54'));
   await page.screenshot({path:out+'/servo-workbench-desktop.png',fullPage:true});
   assert((await page.locator('#servo-sweep-status').innerText()).includes('关闭页面不会停止'));
   await page.locator('#servo-sweep-start').click();
   await page.waitForFunction(()=>document.querySelector('#servo-sweep-status').textContent.includes('往复中'));
   await page.waitForFunction(()=>document.querySelector('#servo-command-status').textContent.includes('已排队'));
   phase='completed';await page.waitForFunction(()=>document.querySelector('#servo-command-status').textContent.includes('已完成'));
   await page.waitForTimeout(900);assert.equal(calls.length,1);
   await page.locator('#servo-sweep-seconds').fill('1.2');await page.locator('#servo-sweep-seconds').press('Tab');
   await page.waitForTimeout(700);assert.equal(calls.filter(c=>c.action==='sweep_speed').length,1);
   fresh=false;phase='unknown';
   await page.waitForFunction(()=>document.querySelector('#servo-sweep-status').textContent.includes('状态待确认'));
   assert.equal(calls.length,2);await page.screenshot({path:out+'/sweep-link-unknown.png',fullPage:true});
   fresh=true;phase='completed';await page.reload();await page.waitForSelector('#servo-live-stop');
   await page.waitForFunction(()=>document.querySelector('#servo-sweep-status').textContent.includes('往复中'));
   assert.equal(calls.length,2);assert(await page.locator('#servo-sweep-start').isDisabled());
   await page.locator('#servo-live-stop').click();
   await page.waitForFunction(()=>document.querySelector('#servo-sweep-status').textContent.includes('点击开始'));
   assert.deepEqual(calls.map(c=>c.action),['oscillate','sweep_speed','stop']);assert.deepEqual(errors,[]);
   await page.getByText('高级参数 · 读回与修改对照',{exact:true}).click();
   await page.locator('#servo-parameter-search').fill('gain');assert.equal(await page.locator('#servo-parameter-rows tr:visible').count(),1);
   await page.locator('#servo-parameter-rows input[name=gain]').fill('12');
   await page.waitForFunction(()=>document.querySelector('[data-key=gain] [data-diff]').textContent==='待写入');
   await page.screenshot({path:out+'/servo-parameter-table.png',fullPage:true});
   await page.getByText('高级参数 · 读回与修改对照',{exact:true}).click();
   await page.getByText('五路联动 · 电流保护与供电',{exact:true}).click();
   await page.locator('#group-run').click();await page.waitForTimeout(900);
   assert.equal(calls.filter(c=>c.action==='test').length,1);assert.equal(calls.length,4);
   await page.getByText('五路联动 · 电流保护与供电',{exact:true}).click();
   await page.setViewportSize({width:390,height:844});await page.evaluate(()=>scrollTo(0,0));await page.screenshot({path:out+'/servo-workbench-mobile.png',fullPage:true});
   assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),'mobile overflow');
   await page.locator('a[data-page=overview]').click();await page.waitForTimeout(250);
   assert(!(await page.locator('#main').getAttribute('class')||'').includes('servo-workbench'));assert.deepEqual(errors,[]);
   fs.writeFileSync(out+'/browser_test.json',JSON.stringify({passed:true,hardware:false,calls,errors},null,2));
   console.log('PASS browser: unified workspace, command phases, no streaming, offline unknown, reload, parameter table, onboard group, desktop/mobile; all POSTs intercepted');
 }catch(error){
   await page.screenshot({path:out+'/browser-failure.png',fullPage:true});
   console.error(JSON.stringify({errors,text:(await page.locator('body').innerText()).slice(0,3000)}));
   throw error;
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
