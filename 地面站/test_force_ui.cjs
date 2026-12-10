const fs=require('node:fs'),path=require('node:path'),os=require('node:os'),crypto=require('node:crypto');
const {spawn}=require('node:child_process'),assert=require('node:assert/strict'),{chromium}=require('playwright'),net=require('node:net');
const {once}=require('node:events');
(async()=>{
  const tmp=fs.mkdtempSync(path.join(os.tmpdir(),'a55-ui-fixture-'));
  const kit=path.join(tmp,'kit'),s=path.join(kit,'runs','LAB_TEST'),batch=path.join(s,'批次');
  fs.mkdirSync(batch,{recursive:true});
  const put=(where,obj)=>fs.writeFileSync(where,JSON.stringify(obj));
  const file=path.join(tmp,'厂商追加.csv');fs.writeFileSync(file,'T,X,Y,Z\n0,0,0,0\n');
  put(path.join(s,'测力配置.json'),{verified:true,time:'T',time_unit:'s',unit:'mN',axes:['X','Y','Z'],
    body_from_sensor:[[1,0,0],[0,1,0],[0,0,1]],reaction_sign:1,clip_abs_native:[1000,1000,1000],encoding:'utf-8',delimiter:','});
  const plan=JSON.parse(fs.readFileSync(path.resolve(__dirname,'../tools/a55_batch/plan_four_frequency.json')));
  let count=0;
  const groups=plan.sequence.slice(0,4).map(g=>{
    const length=Math.ceil(g.timing.stop_ack_earliest_s/.02)+1;
    const group={...g,count:length,offset:count};count+=length;
    return group;
  });
  const wave=Buffer.alloc(count*10);
  for(let i=0;i<count*5;i++)wave.writeUInt16LE(1500+Math.round(100*Math.sin(i/99)),i*2);
  fs.writeFileSync(path.join(batch,'wave.u16le'),wave);
  const digest=bytes=>crypto.createHash('sha256').update(bytes).digest('hex');
  const waveHash=digest(wave),tracks=[[[0,5],[20,10],[15,25]],[[0,10],[25,0],[30,20]]];
  const side=JSON.stringify({schema:'fin_side_xz_mm_v1',wave_sha256:waveHash,groups:groups.map(()=>tracks)});
  fs.writeFileSync(path.join(batch,'side_view.json'),side);
  const m={mode:'real',run_id:'1'.repeat(32),device_id:'UI_FIXTURE_ONLY',wave_sha256:waveHash,dt_ms:20,
    count,groups,config:{channel:[0,1,2,3]},side_view_sha256:digest(side)};
  put(path.join(batch,'manifest.json'),m);
  put(path.join(batch,'arm_intent.json'),{run_id:m.run_id,boot_id:7,at:new Date(Date.now()-49500).toISOString()});
  put(path.join(batch,'arm_ack.json'),{run_id:m.run_id,boot_id:7,device_id:m.device_id,wave_sha256:waveHash,protocol:'fin_batch_v1',
    manifest_sha256:crypto.createHash('sha256').update(JSON.stringify(m)).digest('hex'),state:'delay',delay_s:30,durable:true});
  const probe=net.createServer();
  const port=await new Promise((resolve,reject)=>probe.listen(0,'127.0.0.1',()=>{const p=probe.address().port;probe.close(()=>resolve(p));}).on('error',reject));
  const cp=spawn(process.env.PYTHON||'python3',['-u','app.py','--data',path.join(tmp,'gcs'),'--no-discovery','--no-browser','--port',String(port),'--page','force'],
    {cwd:__dirname,env:{...process.env,DUMBO_FORCE_KIT:kit,PYTHONDONTWRITEBYTECODE:'1'},stdio:['ignore','pipe','pipe']});
  let browser;
  try{
    const address=await new Promise((ok,bad)=>{
      const t=setTimeout(()=>bad(Error('server startup timeout')),12000);
      cp.stdout.on('data',b=>{const hit=b.toString().match(/http:\/\/127\.0\.0\.1:\d+/);if(hit){clearTimeout(t);ok(hit[0]);}});
      cp.once('exit',c=>{clearTimeout(t);bad(Error('server exit '+c));});
    });
    const edge='/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge';
    browser=await chromium.launch({headless:true,executablePath:process.env.CHROMIUM|| (fs.existsSync(edge)?edge:undefined)});
    const page=await browser.newPage({viewport:{width:1280,height:830}});
    const errors=[],posts=[];page.on('pageerror',e=>errors.push(e.message));
    page.on('request',r=>{if(r.method()==='POST')posts.push(new URL(r.url()).pathname);});
    await page.goto(address+'/#force',{waitUntil:'domcontentloaded'});
    await page.locator('#fm-session').selectOption('LAB_TEST');
    await page.fill('#fm-path',file);await page.getByRole('button',{name:'接入文件'}).click();
    try{await page.waitForFunction(()=>document.querySelector('#fm-signal')?.textContent==='等候厂家追加',null,{timeout:6000});}
    catch(e){throw Error('文件接入失败：'+await page.locator('.force-page').innerText()+' '+JSON.stringify(errors));}
    await page.waitForFunction(()=>document.querySelector('#fm-source').textContent==='仅按计划预计');
    assert.match(await page.locator('#fm-group').textContent(),/\/ 4 组/);
    await page.waitForFunction(()=>document.querySelector('#fm-trajectory-title').textContent.includes('侧视'));
    const sideInk=await page.locator('#fm-trajectory-canvas').evaluate(cv=>
      cv.getContext('2d').getImageData(0,0,cv.width,cv.height).data.some((a,i)=>i%4===3&&a>0));
    assert(sideInk);
    const points=Array.from({length:2000},(_,i)=>[(i+1)/100,9*Math.sin(i/100*6),-5*Math.cos(i/100*6),3*Math.sin(i/100*6+2)].join(','));
    fs.appendFileSync(file,points.join('\n')+'\n20.01,9.75,-1.25,2.5\n');
    await page.waitForFunction(()=>document.querySelector('#fm-v0').textContent==='9.75');
    assert.equal(await page.locator('#fm-v1').textContent(),'-1.25');
    assert.equal(await page.locator('#fm-done').textContent(),'—');
    const ink=await page.locator('.fm-plot canvas').evaluate(cv=>{
      const data=cv.getContext('2d').getImageData(0,0,cv.width,cv.height).data;let count=0;
      for(let i=0;i<data.length;i+=4)if(data[i+3]>100&&Math.max(...data.slice(i,i+3))-Math.min(...data.slice(i,i+3))>70)count++;return count;
    });assert(ink>200);
    const screenshots=process.env.A55_SCREENSHOTS;
    if(screenshots){fs.mkdirSync(screenshots,{recursive:true});await page.screenshot({path:path.join(screenshots,'监控桌面_模拟追加.png')});}
    await page.waitForFunction(()=>document.querySelector('#fm-signal').textContent==='力数据停更');
    assert.equal(await page.locator('#fm-v0').textContent(),'—');
    fs.appendFileSync(file,'20.02,1000,0,0\n');
    await page.waitForFunction(()=>document.querySelector('#fm-signal').textContent==='力采集异常');
    await page.getByRole('button',{name:'查看演示'}).click();
    await page.waitForFunction(()=>document.querySelector('#fm-signal').textContent==='合成演示');
    await page.setViewportSize({width:390,height:844});await page.waitForTimeout(300);
    assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    if(screenshots)await page.screenshot({path:path.join(screenshots,'监控手机_合成演示.png'),fullPage:true});
    await page.click('[data-page=logs]');await page.waitForSelector('text=OTA 双槽状态');
    assert(!posts.some(p=>['/gcs/api/motion','/gcs/api/stop','/api/fin-batch'].includes(p)));
    assert.deepEqual(errors,[]);console.log('PASS: actual HTTP/UI file append, signed XYZ, plan-only status, stale, overload, demo, navigation, responsive canvas');
  }finally{
    if(browser)await browser.close();
    if(cp.exitCode===null){const done=once(cp,'exit');cp.kill('SIGTERM');await done;}
    fs.rmSync(tmp,{recursive:true,force:true});
  }
})().catch(e=>{console.error(e);process.exitCode=1;});
