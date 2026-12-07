/* Read-only UI fixture: every board/state response is synthetic; no control POST. */
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const M=require('../web/motion-math.js'),out=process.argv[2];
(async()=>{
 const base=await(await fetch('http://127.0.0.1:8896/gcs/api/state')).json();assert.equal(base.source,'offline');
 const browser=await chromium.launch({executablePath:'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',headless:true,args:['--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1440,height:1100}}),errors=[],posts=[];
 let source='live',ledState='idle',policy=3,ready=true;
 const patterns={idle:'蓝色常亮',servo_manual:'紫色常亮',fin_generator:'青色常亮',attitude_assist:'绿色常亮',autonomous_stabilize:'绿色常亮',motion_finishing:'黄色常亮',motion_limited:'黄色常亮',motion_complete:'白色常亮',motion_stopped:'蓝色常亮',motion_fault:'红色常亮',updating:'白色常亮'};
 await page.route('**/*',async route=>{
  const r=route.request(),u=new URL(r.url());
  if(u.origin!=='http://127.0.0.1:8896')return route.abort();
  if(r.method()!=='GET'){posts.push(u.pathname);return route.abort();}
  const respond=data=>route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(data)});
  const config=M.defaults();
  if(u.pathname==='/gcs/api/motion')return respond({draft:config,motion:{}});
  if(u.pathname==='/gcs/api/state')return respond({...base,source,link:{...base.link,connected:source==='live'},
    motion:{fresh:source==='live',ready:true,active:false,pwm_enabled:false,protocol:'dumbo_motion_v1',config},
    status_leds:source==='live'?{state:ledState,movement_policy_version:policy,onboard_driver_ready:true,external_driver_ready:ready,onboard_rgb:[0,102,0],external_rgb:[0,102,0]}:{}});
  return route.continue();
 });
 page.on('pageerror',e=>errors.push(e.message));
 await page.goto('http://127.0.0.1:8896/#motion');await page.waitForSelector('#motion-large-led-state');
 for(const [state,pattern] of Object.entries(patterns)){
  ledState=state;
  await page.waitForFunction(pattern=>document.querySelector('#motion-large-led-state').textContent.includes(pattern),pattern);
  assert.equal(await page.locator('.motion-led-legend .active').count(),1);
  assert.equal(await page.locator('.motion-led-legend .active').getAttribute('data-led-state'),state);
 }
 ledState='autonomous_stabilize';await page.waitForFunction(()=>document.querySelector('#motion-large-led-state').textContent.includes('绿色常亮'));
 await page.evaluate(()=>scrollTo(0,document.querySelector('#motion-large-led-state').getBoundingClientRect().top+scrollY-120));
 await page.screenshot({path:out+'/led-legend.png'});
 policy=1;await page.waitForFunction(()=>document.querySelector('#motion-large-led-state').textContent.includes('旧版灯语'));
 assert.equal(await page.locator('.motion-led-legend .active').count(),0);
 policy=3;ready=false;await page.waitForFunction(()=>document.querySelector('#motion-large-led-state').textContent.includes('驱动异常'));
 assert.equal(await page.locator('.motion-led-legend .active').count(),0);
 source='offline';await page.waitForFunction(()=>document.querySelector('#motion-large-led-state').textContent==='未读取大灯状态');
 ready=true;policy=3;source='live';ledState='autonomous_stabilize';
 await page.setViewportSize({width:390,height:844});await page.waitForFunction(()=>document.querySelector('#motion-large-led-state').textContent.includes('绿色常亮'));
 assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
 await page.locator('.motion-led').last().screenshot({path:out+'/led-legend-mobile.png'});
 assert.deepEqual(errors,[]);assert.deepEqual(posts,[]);
 const report={passed:true,hardware_io:false,control_posts:posts,state_patterns:patterns,checks:['all 11 labels and active rows','legacy firmware annotation','failed LED driver is not reported as lit','offline state unknown','390px layout'],errors};
 fs.writeFileSync(out+'/led-ui.json',JSON.stringify(report,null,2));console.log(JSON.stringify(report));await browser.close();
})().catch(error=>{console.error(error);process.exit(1)});
