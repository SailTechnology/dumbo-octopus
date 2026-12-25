const {chromium}=require('playwright');
const http=require('http'),fs=require('fs'),path=require('path'),assert=require('assert');
const web=path.join(__dirname,'web'), calls=[];let previewCount=0, phase='idle', archived=false;
const params={min_angle:1000,neutral:2048,max_angle:3000,min_pulse_us:1000,max_pulse_us:2001,gain:12};
const servoParameters=Array.from({length:5},()=>({...params})), versions=Array(5).fill(0);
const snapshot=servo=>({servo,device_id:'abc',valid:true,snapshot_id:`id${servo}-${++versions[servo]}`,parameters:servoParameters[servo]});
let holding=false;
const sample=()=>({available:true,state:phase,device_id:'abc',boot_id:1,session_id:2,beacon_receipt_version:1,beacon:{connected:true,device_id:'r8',readback:{mode:'off',timing_fault:false}},job:archived?{state:'done',raw_verified:true,device_id:'abc',boot_id:1,session_id:2}:{}});
const lamps=Array.from({length:10},(_,i)=>({channel:i+1,label:'H'+(i+1),enabled:[1,2,3,5,6,7].includes(i+1),frequency_hz:i+10,duty:.2,position_m:[0,0,0]}));
const state={source:'live',link:{connected:true,device_id:'abc',url:'http://board'},motion:{pwm_enabled:false,active:false,boot_id:1},channels:[],telemetry:{rpy:[0,1,2]},power:{}};
const server=http.createServer(async(req,res)=>{let body='';for await(const c of req)body+=c;let p={};try{p=JSON.parse(body||'{}');}catch{}calls.push([req.method,req.url,p]);let url=new URL(req.url,'http://localhost'),data={};
 if(url.pathname==='/'){res.setHeader('Content-Type','text/html');return res.end(fs.readFileSync(path.join(web,'index.html')));}
 if(url.pathname.startsWith('/assets/')){const f=path.join(web,url.pathname.slice(8));if(!f.startsWith(web)||!fs.existsSync(f)){res.statusCode=404;return res.end('missing');}res.setHeader('Content-Type',f.endsWith('.js')?'text/javascript':f.endsWith('.css')?'text/css':'image/x-icon');return fs.createReadStream(f).pipe(res);}
 if(url.pathname==='/gcs/api/stream'){res.writeHead(200,{'Content-Type':'text/event-stream','Cache-Control':'no-cache'});res.write('data: '+JSON.stringify(state)+'\n\n');return;}
 switch(url.pathname){
 case '/gcs/api/state':data=state;break;
 case '/gcs/api/view':data={ok:true};break;
 case '/gcs/api/depth':data={device_id:'abc',boot_id:1,pressure_pa:101325,temperature_c:20,depth_m:0,valid:true,age_ms:10,zeroed:false};break;
 case '/gcs/api/parameters':data={draft_revision:'r',board:{device_id:'abc',boot_id:1,parameter_revision:1,parameters_saved:p.action==='save_nvs'},profiles:{},draft:{frequency_hz:.5,channel:[0,1,2,3],center_us:[1500,1500,1500,1500,1500],trim_us:[0,0,0,0,0],min_us:[0,0,0,0,0],max_us:[4096,4096,4096,4096,4096],pwm_half_span_us:[500,500,500,500]},schema:{parameters:[{key:'frequency_hz',label:'拍频',type:'float',default:.5}]}};break;
 case '/gcs/api/workspace':data={servos:{channels:Array.from({length:5},(_,i)=>({label:'舵机'+i}))},readbacks:{},fields:{},records:[]};break;
 case '/gcs/api/servos/backups':data={backups:[]};break;
 case '/gcs/api/servos/read':data=snapshot(p.servo);break;
 case '/gcs/api/servos/write':
   if(holding||p.snapshot_id!==`id${p.servo}-${versions[p.servo]}`){res.statusCode=409;data={error:'保持测试仍在运行或快照已过期'};break;}
   Object.assign(servoParameters[p.servo],p.parameters);data={snapshot:snapshot(p.servo)};break;
 case '/gcs/api/servos/live':if(p.action==='start'){holding=true;snapshot(p.servo);data={id:'session',servo:p.servo,parameters:servoParameters[p.servo]};}else if(p.action==='stop'){holding=false;}else if(p.action==='preview'){previewCount++;await new Promise(r=>setTimeout(r,40));if(previewCount===1){res.statusCode=504;data={error:'模拟超时'};}else data={active:true};}break;
 case '/gcs/api/beacon':data={plan:lamps,target:{},station:{draft:{decoder:{window_s:.75,update_interval_ms:100}}}};break;
 case '/gcs/api/pool-test':data={applied:true,beacons:lamps.filter(x=>x.enabled),eyes:[]};break;
 case '/gcs/api/pool-sample':if(p.action==='start')phase='recording';if(p.action==='cancel')phase='complete';if(p.action==='export')archived=true;data=sample();break;
 default:data={ok:true};
 }res.setHeader('Content-Type','application/json');res.end(JSON.stringify(data));});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));const base=`http://127.0.0.1:${server.address().port}`;const browser=await chromium.launch({executablePath:process.env.DUMBO_TEST_BROWSER||'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',headless:true,args:['--no-sandbox']});const page=await browser.newPage();const errors=[],external=[],missing=[];page.on('response',r=>{if(r.status()===404)missing.push(r.url());});page.on('pageerror',e=>errors.push(String(e)));page.on('request',r=>{if(!r.url().startsWith(base))external.push(r.url());});page.on('dialog',d=>d.accept());try{
 await page.goto(base);await page.waitForSelector('text=运动与步态');await page.waitForSelector('text=101325 Pa');await page.click('.depth-zero');await page.click('.depth-config');await page.waitForTimeout(150);assert(calls.some(x=>x[1]==='/gcs/api/depth'&&x[2].action==='zero'));assert(calls.some(x=>x[1]==='/gcs/api/depth'&&x[2].density_kg_m3===1000));await page.click('#save');await page.waitForTimeout(100);assert(calls.some(x=>x[1]==='/gcs/api/parameters'&&x[2].action==='save_nvs'));
 await page.click('[data-page=servos]');await page.click('#read');await page.waitForSelector('text=快照');await page.click('#hold');await page.waitForTimeout(100);
 await page.locator('[data-slider=neutral]').evaluate(el=>{for(let i=0;i<50;i++){el.value=String(2000+i);el.dispatchEvent(new Event('input',{bubbles:true}));}el.dispatchEvent(new Event('change',{bubbles:true}));});await page.waitForTimeout(250);let previews=calls.filter(x=>x[1]==='/gcs/api/servos/live'&&x[2].action==='preview');assert(previews.length>=2&&previews.length<50);assert.equal(previews.at(-1)[2].parameters.neutral,2049);assert(!calls.some(x=>x[1]==='/gcs/api/servos/write'||x[2].action==='update'));
 const startSave=calls.length;
 await page.locator('details').filter({hasText:'其他内部参数'}).locator('summary').click();
 await page.locator('[data-other=gain]').fill('50');
 await page.click('#write');
 await page.waitForFunction(()=>document.querySelector('#toast').textContent==='写入与读回完成');
 const saveCalls=calls.slice(startSave).filter(([,url,p])=>url==='/gcs/api/servos/read'||url==='/gcs/api/servos/write'||url==='/gcs/api/servos/live'&&p.action==='stop');
 assert.deepStrictEqual(saveCalls.map(([,url])=>url),['/gcs/api/servos/live','/gcs/api/servos/read','/gcs/api/servos/write']);
 assert.deepStrictEqual(saveCalls[2][2],{servo:0,snapshot_id:'id0-3',parameters:{neutral:2049,gain:50}});
 assert.equal(await page.locator('[data-other=gain]').inputValue(),'50');
 await page.locator('[data-other=gain]').fill('51');
 servoParameters[0].gain=55;
 const writes=calls.filter(([,url])=>url==='/gcs/api/servos/write').length;
 await page.click('#write');
 await page.waitForFunction(()=>document.querySelector('#toast').textContent.includes('已在舵机上更改'));
 assert.equal(calls.filter(([,url])=>url==='/gcs/api/servos/write').length,writes);
 assert.equal(await page.locator('[data-other=gain]').inputValue(),'51');
 await page.click('[data-channel="1"]');await page.click('#read');await page.waitForTimeout(80);await page.click('[data-channel="0"]');assert((await page.locator('#read-status').innerText()).includes('id0'));
 await page.click('[data-page=optical]');await page.waitForSelector('text=联动采样前置条件已确认');await page.click('#release');await page.waitForTimeout(100);assert(!calls.some(x=>x[2].action==='release'));await page.click('#sample-start');await page.waitForTimeout(100);assert(calls.some(x=>x[2].action==='start'&&x[1]==='/gcs/api/pool-sample'));await page.click('#cancel');await page.click('#export');await page.click('#release');await page.waitForTimeout(100);assert(calls.some(x=>x[2].action==='release'));
 await page.click('[data-page=logs]');await page.waitForSelector('text=OTA 双槽状态');assert.equal(await page.locator('iframe').count(),0);assert.deepEqual(errors,[]);assert.deepEqual(external,[]);assert.deepEqual(missing,[]);const store=await import('data:text/javascript;base64,'+fs.readFileSync(path.join(web,'store.js')).toString('base64'));assert(store.sampleReasons({motion:{pwm_enabled:true}},{available:false},{applied:false}).some(x=>x.includes('PWM')));assert(!store.sampleArchived({state:'complete',job:{state:'done',raw_verified:true,device_id:'different'},device_id:'abc'}));assert.deepEqual(store.symmetricPwm(1000,2001),{center:1501,span:500});assert(calls.some(x=>x[1]==='/gcs/api/view'&&x[2].page==='optical'));console.log('四页 mock 测试通过：预览合并/超时、保持后保存与冲突检测、通道快照、采样释放、深度、订阅、无外网');
 }finally{await browser.close();server.closeAllConnections();await new Promise(r=>server.close(r));}})().catch(e=>{console.error(e);process.exitCode=1;server.closeAllConnections();server.close();});
