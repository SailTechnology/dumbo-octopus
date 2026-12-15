const {chromium}=require('playwright');
const http=require('http'),fs=require('fs'),path=require('path'),assert=require('assert');

const web=path.join(__dirname,'web');
const baseParams={min_angle:1102,neutral:2103,max_angle:3102,min_pulse_us:500,max_pulse_us:2500,
  deadband:13,stall_time_ms:3000,stall_power:1,gain:4,damping:0,soft_start:1,max_power:150,inversion:1};
let deviceParams={...baseParams};
let bridgeSnapshot='snapshot-before-hold';
let readCount=0,lastReadSnapshot=null;
const calls=[],writes=[];

const initialReadback={valid:true,device_id:'abc',servo:1,snapshot_id:bridgeSnapshot,parameters:{...deviceParams}};
const state={source:'live',link:{connected:true,device_id:'abc',url:'http://board',age_ms:10},
  motion:{pwm_enabled:false,active:false,boot_id:1},channels:Array.from({length:5},()=>({current_a:.01})),
  telemetry:{rpy:[0,0,0]},power:{},servo_live:{active:false}};

function sendJson(res,status,data){
  res.statusCode=status;
  res.setHeader('Content-Type','application/json');
  res.end(JSON.stringify(data));
}

const server=http.createServer(async(req,res)=>{
  let body='';
  for await(const chunk of req)body+=chunk;
  let payload={};
  try{payload=JSON.parse(body||'{}');}catch{}
  const url=new URL(req.url,'http://localhost');
  calls.push([req.method,url.pathname,payload]);
  if(url.pathname==='/'){
    res.setHeader('Content-Type','text/html');
    return res.end(fs.readFileSync(path.join(web,'index.html')));
  }
  if(url.pathname.startsWith('/assets/')){
    const file=path.join(web,url.pathname.slice(8));
    if(!file.startsWith(web)||!fs.existsSync(file)){res.statusCode=404;return res.end('missing');}
    res.setHeader('Content-Type',file.endsWith('.js')?'text/javascript':file.endsWith('.css')?'text/css':'application/octet-stream');
    return fs.createReadStream(file).pipe(res);
  }
  if(url.pathname==='/gcs/api/stream'){
    res.writeHead(200,{'Content-Type':'text/event-stream','Cache-Control':'no-cache'});
    res.write('data: '+JSON.stringify(state)+'\n\n');
    return;
  }
  if(url.pathname==='/gcs/api/state')return sendJson(res,200,state);
  if(url.pathname==='/gcs/api/workspace')return sendJson(res,200,{
    servos:{channels:Array.from({length:5},(_,i)=>({label:'舵机'+i,role:''}))},
    readbacks:{'1':initialReadback},fields:{neutral:['中位'],min_angle:['最小位置'],max_angle:['最大位置']},records:[]});
  if(url.pathname==='/gcs/api/servos/backups')return sendJson(res,200,{backups:[]});
  if(url.pathname==='/gcs/api/servos/live'){
    if(payload.action==='start'){bridgeSnapshot='snapshot-after-live-start';return sendJson(res,200,{id:'session',servo:payload.servo,parameters:{...deviceParams}});}
    if(payload.action==='stop'){bridgeSnapshot='snapshot-after-live-stop';return sendJson(res,200,{active:false,stop_confirmed:true});}
    return sendJson(res,200,{active:true});
  }
  if(url.pathname==='/gcs/api/servos/read'){
    readCount+=1;lastReadSnapshot='snapshot-fresh-read-'+readCount;bridgeSnapshot=lastReadSnapshot;
    return sendJson(res,200,{valid:true,device_id:'abc',servo:payload.servo,snapshot_id:bridgeSnapshot,parameters:{...deviceParams}});
  }
  if(url.pathname==='/gcs/api/servos/write'){
    writes.push(payload);
    if(payload.snapshot_id!==bridgeSnapshot)return sendJson(res,409,{error:'请先读取当前舵机参数'});
    Object.assign(deviceParams,payload.parameters);
    bridgeSnapshot='snapshot-after-write';
    return sendJson(res,200,{accepted:true,verified:true,snapshot:{valid:true,device_id:'abc',servo:payload.servo,
      snapshot_id:bridgeSnapshot,parameters:{...deviceParams}}});
  }
  return sendJson(res,200,{ok:true});
});

async function executablePath(){
  const candidates=[
    process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE,
    process.platform==='win32'?'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe':null,
    process.platform==='darwin'?'/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge':null,
    process.platform==='linux'?'/usr/bin/microsoft-edge':null,
  ].filter(Boolean);
  return candidates.find(candidate=>fs.existsSync(candidate));
}

(async()=>{
  await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
  const base=`http://127.0.0.1:${server.address().port}`;
  const browserPath=await executablePath();
  const browser=await chromium.launch({headless:true,args:['--no-sandbox'],...(browserPath?{executablePath:browserPath}:{})});
  const page=await browser.newPage();
  const errors=[];
  page.on('pageerror',error=>errors.push(String(error)));
  page.on('dialog',dialog=>dialog.accept());
  try{
    await page.goto(base+'/#servos');
    await page.waitForSelector('[data-channel="1"]');
    await page.click('[data-channel="1"]');
    await page.click('#hold');
    await page.waitForFunction(()=>document.querySelector('#preview-status')?.textContent.includes('保持测试已开启'));
    await page.locator('[data-number="neutral"]').fill('2213');
    await page.waitForTimeout(120);
    assert(calls.some(call=>call[1]==='/gcs/api/servos/live'&&call[2].action==='preview'));

    await page.click('#write');
    await page.waitForFunction(()=>document.querySelector('#toast')?.textContent==='写入与读回完成');
    assert.equal(writes.length,1);
    assert.equal(writes[0].snapshot_id,lastReadSnapshot);
    assert.notEqual(writes[0].snapshot_id,initialReadback.snapshot_id);
    assert.deepEqual(writes[0].parameters,{neutral:2213});
    assert.equal(deviceParams.neutral,2213);
    const stopIndex=calls.findLastIndex(call=>call[1]==='/gcs/api/servos/live'&&call[2].action==='stop');
    const readIndex=calls.findLastIndex(call=>call[1]==='/gcs/api/servos/read');
    assert(stopIndex>=0&&readIndex>stopIndex,'写入前必须先停止实时保持并重新读取');

    deviceParams.neutral=2103;
    await page.locator('[data-number="neutral"]').fill('2250');
    await page.click('#write');
    await page.waitForFunction(()=>document.querySelector('#toast')?.textContent.includes('中位已在舵机上更改'));
    assert.equal(writes.length,1,'外部参数变化时不得提交覆盖写入');
    assert.deepEqual(errors,[]);
    console.log('PASS 舵机写入回归：实时保持后重读快照、写入目标值、外部变化阻止覆盖');
  }finally{
    await browser.close();
    server.closeAllConnections();
    await new Promise(resolve=>server.close(resolve));
  }
})().catch(error=>{console.error(error);process.exitCode=1;});
