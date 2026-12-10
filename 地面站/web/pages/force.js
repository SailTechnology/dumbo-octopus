import {api, esc} from '../api.js';

const url='/gcs/api/force-monitor/';
const colors=['#08756d','#3a5dad','#b85123'];
const trajectoryColors=['#08756d','#3a5dad','#b85123','#8b4f79'];
const signals={none:'未接入力源',waiting:'等候厂家追加',live:'实时力',stale:'力数据停更',error:'力采集异常',demo:'合成演示'};
const states={empty:'未上传',loading:'上传中',ready:'已就绪',delay:'倒计时',starting:'正在启动',running:'动作执行中',gap:'停 PWM 间隔',complete:'已完成',failed:'已中止',archived:'已归档'};
const sources={none:'尚未确认',demo:'合成演示',estimated:'仅按计划预计',marker:'同钟光标旁证',board:'板端实报',collected:'回收日志',unknown:'身份未确认'};

function draw(canvas,points,span){
  const w=Math.max(240,canvas.clientWidth),h=canvas.clientHeight,dpr=Math.min(devicePixelRatio||1,2);
  canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);
  const c=canvas.getContext('2d');c.scale(dpr,dpr);
  const left=53,right=w-13,top=24,bot=h-30;
  const end=points.length?points[points.length-1][0]:span;
  const start=end-span;
  const peak=Math.max(.1,...points.flatMap(r=>r.slice(1,4).filter(Number.isFinite).map(Math.abs)));
  const order=10**Math.floor(Math.log10(peak)),limit=Math.ceil(peak/order*2)*order/2;
  const X=t=>left+(t-start)*(right-left)/span,Y=v=>top+(limit-v)*(bot-top)/(2*limit);
  c.font='11px system-ui';c.fillStyle='#4d6369';c.fillText('mN',8,14);
  for(let n=-2;n<=2;n++){
    const v=n*limit/2,y=Y(v);c.strokeStyle=n?'#e3e9ea':'#a9b8b9';c.lineWidth=1;
    c.beginPath();c.moveTo(left,y);c.lineTo(right,y);c.stroke();
    c.textAlign='right';c.fillText(Number(v.toPrecision(4)).toString(),left-6,y+4);
  }
  for(let i=0;i<=4;i++){
    const t=start+span*i/4;c.textAlign=i===4?'right':i===0?'left':'center';
    c.fillText(end===span&&!points.length?String(t)+' s':(t-end).toFixed(1)+' s',X(t),h-8);
  }
  if(!points.length)return;
  c.save();c.beginPath();c.rect(left,top,right-left,bot-top);c.clip();
  for(let ch=0;ch<3;ch++){
    c.lineWidth=1.8;c.strokeStyle=colors[ch];c.beginPath();
    let pen=false;
    points.forEach(r=>{
      if(!Number.isFinite(r[ch+1])){pen=false;return;}
      if(!pen||r[4])c.moveTo(X(r[0]),Y(r[ch+1]));else c.lineTo(X(r[0]),Y(r[ch+1]));
      pen=true;
    });
    c.stroke();
  }
  c.restore();
}

function drawTrajectory(canvas,trajectory){
  const w=Math.max(240,canvas.clientWidth),h=canvas.clientHeight||190,dpr=Math.min(devicePixelRatio||1,2);
  canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);
  const c=canvas.getContext('2d');c.scale(dpr,dpr);c.clearRect(0,0,w,h);
  if(trajectory?.side){
    const tracks=trajectory.side,points=tracks.flat(),xs=points.map(p=>p[0]),zs=points.map(p=>p[1]);
    const xmin=Math.min(0,...xs),xmax=Math.max(0,...xs),zmin=Math.min(0,...zs),zmax=Math.max(0,...zs);
    const scale=Math.min((w-64)/Math.max(1,xmax-xmin),(h-50)/Math.max(1,zmax-zmin));
    const x=v=>w/2+(v-(xmin+xmax)/2)*scale;
    const z=v=>h/2-(v-(zmin+zmax)/2)*scale;
    c.strokeStyle='#a9b8b9';c.beginPath();c.moveTo(26,z(0));c.lineTo(w-26,z(0));
    c.moveTo(x(0),18);c.lineTo(x(0),h-18);c.stroke();
    c.fillStyle='#52656b';c.font='11px system-ui';c.fillText('Z ↑ (mm)',x(0)+4,12);c.fillText('X 前 (mm)',w-60,h-4);
    tracks.forEach((points,i)=>{
      c.strokeStyle=trajectoryColors[2*i];c.lineWidth=1.8;c.beginPath();
      points.forEach(([a,b],j)=>j?c.lineTo(x(a),z(b)):c.moveTo(x(a),z(b)));c.stroke();
    });
    return;
  }
  const rows=trajectory?.points||[];
  if(rows.length<2)return;
  const left=48,right=w-10,top=18,bot=h-26;
  const vals=rows.flatMap(r=>r.slice(1,5).filter(Number.isFinite));
  if(!vals.length)return;
  const lo=Math.min(...vals),hi=Math.max(...vals),pad=Math.max(10,(hi-lo)*.12);
  const ymin=lo-pad,ymax=hi+pad,span=Math.max(1,rows[rows.length-1][0]);
  const X=t=>left+t/span*(right-left),Y=v=>top+(ymax-v)/(ymax-ymin)*(bot-top);
  c.font='11px system-ui';c.fillStyle='#52656b';c.textAlign='right';
  for(let i=0;i<=4;i++){
    const v=ymin+(ymax-ymin)*i/4,y=Y(v);c.strokeStyle=i===2?'#a9b8b9':'#e3e9ea';
    c.beginPath();c.moveTo(left,y);c.lineTo(right,y);c.stroke();c.fillText(Math.round(v),left-6,y+4);
  }
  c.textAlign='left';c.fillText('μs',8,13);c.textAlign='right';c.fillText(span.toFixed(2)+' s',right,h-7);
  c.save();c.beginPath();c.rect(left,top,right-left,bot-top);c.clip();
  for(let ch=0;ch<4;ch++){
    c.strokeStyle=trajectoryColors[ch];c.lineWidth=1.7;c.beginPath();
    rows.forEach((r,i)=>{const x=X(r[0]),y=Y(r[ch+1]);i?c.lineTo(x,y):c.moveTo(x,y);});c.stroke();
  }
  c.restore();
}

export async function mount(root){
  root.className='force-page';
  root.innerHTML=`<div class="fm-head"><div><h1>三维力监控</h1><span class="fm-sub" id="fm-profile">批次装夹信息未绑定</span></div>
    <div class="fm-tag" id="fm-signal" role="status">未接入力源</div></div>
    <form id="fm-input" class="fm-setup"><label>实验会话<select id="fm-session"></select></label>
    <label class="fm-file">厂家实时文件<input id="fm-path" placeholder="本机或已挂载共享盘的 CSV 路径" spellcheck="false"></label>
    <button class="primary" type="button" id="fm-usb">USB 采集</button>
    <button type="submit">接入文件</button><button type="button" id="fm-demo">查看演示</button>
    <button type="button" id="fm-stop-usb" disabled>停止采集</button>
    <button type="button" id="fm-collect" disabled>回收并整理</button>
    <button type="button" id="fm-close" disabled>断开监控</button></form><div id="fm-error" role="alert"></div>
    <div id="fm-export" role="status"></div>
    <div class="fm-body"><section class="fm-chart"><div class="fm-title"><h2>三轴力曲线</h2><label>时间窗
    <select id="fm-window"><option value="10">10 s</option><option value="30" selected>30 s</option><option value="60">60 s</option></select></label></div>
    <div class="fm-values">${['Fx','Fy','Fz'].map((a,i)=>`<div style="--axis:${colors[i]}"><span>${a}</span> <strong id="fm-v${i}">—</strong> <small>mN</small></div>`).join('')}</div>
    <div class="fm-plot"><canvas aria-label="三轴力随时间变化，单位毫牛" role="img"></canvas><span id="fm-overlay">等待力数据</span></div>
    <div class="fm-foot"><span id="fm-file-label">机体系，未扣湿零</span><span id="fm-samples">0 个新样本</span></div></section>
    <section class="fm-trajectory"><div class="fm-title"><h2 id="fm-trajectory-title">当前组四轴 PWM 指令</h2><span id="fm-trajectory-label">等待匹配批次</span></div>
    <canvas id="fm-trajectory-canvas" aria-label="当前组轨迹" role="img"></canvas>
    <div class="fm-trajectory-legend" id="fm-trajectory-legend"></div></section>
    <section class="fm-step"><h2>批次进度</h2><span id="fm-source" class="fm-tag">尚未确认</span>
    <div id="fm-group">— <small>/ — 组</small></div><strong id="fm-phase">等待批次</strong>
    <div id="fm-label"></div><progress id="fm-meter" max="1" value="0" aria-label="批次组次"></progress>
    <dl><dt>已确认完成</dt><dd id="fm-done">—</dd><dt>阶段剩余（预计）</dt><dd id="fm-left">—</dd>
    <dt>运行编号</dt><dd id="fm-run">—</dd><dt>最后板端状态</dt><dd id="fm-last">—</dd>
    <dt>时间锚点</dt><dd id="fm-clock">—</dd><dt>测力同步光标</dt><dd id="fm-optical">—</dd></dl>
    </section></div>`;
  const $=s=>root.querySelector(s),canvas=$('.fm-plot canvas'),trajectoryCanvas=$('#fm-trajectory-canvas'),error=$('#fm-error');
  let token=null,dead=false,serial=0,timer,boardTimer,last=null,unavailable=false,collecting=false;
  const secs=()=>Number($('#fm-window').value);
  const paint=()=>{
    const s=last||{points:[],count:0,gaps:0,signal:'none',progress:{}},p=s.progress||{};
    const signal=unavailable?'服务失联':s.mode==='usb'&&s.signal==='live'?(s.warning?'实时采集 · 通道异常':'实时采集'):(signals[s.signal]||'未知');
    $('#fm-signal').textContent=signal;
    $('#fm-signal').dataset.state=unavailable?'error':s.signal;
    const fresh=!unavailable&&['live','demo'].includes(s.signal);
    for(let i=0;i<3;i++){
      $('#fm-v'+i).textContent=fresh&&Number.isFinite(s.latest?.[i+1])?Number(s.latest[i+1]).toFixed(2):'—';
      $('#fm-v'+i).previousElementSibling.textContent=s.axes?.[i]||['Fx','Fy','Fz'][i];
    }
    $('#fm-stop-usb').disabled=unavailable||s.mode!=='usb'||!s.running;
    $('#fm-collect').disabled=unavailable||collecting||!['complete','failed','archived'].includes(p.state);
    $('#fm-overlay').textContent=unavailable?'服务失联':s.signal==='demo'?'演示数据，非实测':s.signal==='live'?'':s.signal==='stale'?'停更，保留最近曲线':s.error||signal;
    $('#fm-overlay').hidden=!$('#fm-overlay').textContent;
    $('#fm-file-label').textContent=s.note||((s.file?s.file+' · ':'')+'机体系，未扣湿零');
    $('#fm-file-label').title=s.file||'';
    $('#fm-samples').textContent=`${s.count} 个新样本 · `+(s.gaps===null?s.loss_note:`缺口 ${s.gaps}`)+(s.age!=null?` · 更新于 ${s.age.toFixed(1)} s 前`:'');
    const source=unavailable?'unknown':p.source;
    $('#fm-source').textContent=sources[source]||'尚未确认';
    $('#fm-source').dataset.state=source;
    const setup=p.setup||{};
    const wrist=setup.wrist_state==='entire_wrist_removed'?'整腕拆除':setup.wrist_state;
    const profile=[setup.fin_id,setup.fin_variant,wrist,setup.support].filter(Boolean).join(' · ');
    $('#fm-profile').textContent=(p.hardware_ready===true?'装夹已核':'装夹未核')+' · '+(profile||'批次装夹信息未绑定');
    const group=unavailable?null:p.group;
    const total=Number.isInteger(p.total)?p.total:null;
    $('#fm-group').innerHTML=`${Number.isInteger(group)?group:'—'} <small>/ ${total??'—'} 组</small>`;
    $('#fm-phase').textContent=unavailable?'状态未知':(p.phase||states[p.state]||p.state||'等待批次');
    $('#fm-label').textContent=!unavailable?[p.condition,p.label,p.reason].filter(Boolean).join(' · '):'';
    $('#fm-meter').max=Math.max(1,total||1);
    $('#fm-meter').value=unavailable?0:Math.min(total||0,group||p.done||0);
    $('#fm-done').textContent=!unavailable&&p.done!=null&&total!=null?p.done+' / '+total:'—';
    $('#fm-left').textContent=!unavailable&&Number.isFinite(p.remaining)?p.remaining.toFixed(1)+' s':'—';
    $('#fm-run').textContent=p.run_id||'—';
    $('#fm-clock').textContent=!unavailable&&Number.isFinite(p.clock_uncertainty_s)?
      `ARM ±${(p.clock_uncertainty_s*1000).toFixed(1)} ms`:p.source==='board'?'板端实时':'—';
    const lastBoard=p.last?.state||(['board','collected'].includes(p.source)?p.state:null);
    $('#fm-last').textContent=lastBoard?(states[lastBoard]||lastBoard)+(Number.isFinite(p.age)?`（${p.age.toFixed(1)} s 前）`:''):'—';
    $('#fm-optical').textContent=!unavailable&&s.optical?((s.optical.done>0?`第 ${s.optical.done} 组停机沿 · `:'')+s.optical.note):'—';
    draw(canvas,s.points,secs());
    const trajectory=s.trajectory;
    $('#fm-trajectory-title').textContent=trajectory?.side?'当前组鳍尖侧视 · XZ':'当前组四轴 PWM 指令';
    const legend=trajectory?.side?['左鳍','右鳍']:['A1','B1','A2','B2'];
    $('#fm-trajectory-legend').innerHTML=legend.map((name,i)=>`<span style="--axis:${trajectoryColors[trajectory?.side?2*i:i]}">${name}</span>`).join('')+
      (trajectory?.side?'<small>CAD 指令轨迹 · 倒置安装</small>':'<small>侧视几何未载入</small>');
    $('#fm-trajectory-label').textContent=trajectory?.error?'波形校验失败：'+trajectory.error:
      trajectory?`第 ${trajectory.group} 组 · ${trajectory.condition||''} · ${trajectory.label||''}`:'暂无已确认组轨迹';
    drawTrajectory(trajectoryCanvas,trajectory);
  };
  const end=()=>{
    const prev=token;token=null;serial++;clearTimeout(timer);clearTimeout(boardTimer);
    if(prev)void api(url+'close',{watch:prev}).catch(()=>{});
    last=null;unavailable=false;$('#fm-close').disabled=true;
  };
  async function open(mode){
    end();const id=serial;error.textContent='';$('#fm-export').textContent='';paint();
    try{
      const result=await api(url+'open',{mode,session:$('#fm-session').value,path:$('#fm-path').value.trim()});
      if(dead||id!==serial){void api(url+'close',{watch:result.watch}).catch(()=>{});return;}
      token=result.watch;$('#fm-close').disabled=false;
      const key=token;
      const update=async()=>{
        try{
          const s=await api(url+`samples?watch=${key}&seconds=${secs()}`);
          if(dead||id!==serial)return;
          last=s;unavailable=false;error.textContent=[s.error,s.warning].filter(Boolean).join('；');paint();
        }catch(e){if(dead||id!==serial)return;unavailable=true;error.textContent=e.message;paint();}
        if(!dead&&id===serial)timer=setTimeout(update,250);
      };
      const board=async()=>{
        try{await api(url+'board?watch='+key);}catch{}
        if(!dead&&id===serial)boardTimer=setTimeout(board,2000);
      };
      void update();if(mode!=='demo')void board();
    }catch(e){if(!dead&&id===serial)error.textContent=e.message;}
  }
  $('#fm-input').onsubmit=e=>{e.preventDefault();void open('live');};
  $('#fm-usb').onclick=()=>void open('usb');
  $('#fm-stop-usb').onclick=async()=>{
    if(!token)return;
    $('#fm-stop-usb').disabled=true;
    try{const result=await api(url+'stop-usb',{watch:token});error.textContent=`已停止并保存 ${result.samples} 组样本`;}
    catch(e){error.textContent=e.message;}
  };
  $('#fm-collect').onclick=async()=>{
    if(!token||collecting)return;
    const id=serial,status=$('#fm-export');
    collecting=true;status.textContent='正在回收板端日志并校验文件';paint();
    try{
      const result=await api(url+'collect',{watch:token});
      if(!dead&&id===serial)status.textContent=`已整理 · IMU ${result.imu_rows} 条 · ${result.path}`;
    }catch(e){if(!dead&&id===serial)status.textContent=e.message;}
    finally{collecting=false;if(!dead)paint();}
  };
  $('#fm-demo').onclick=()=>void open('demo');
  $('#fm-close').onclick=()=>{end();error.textContent='';paint();};
  $('#fm-window').onchange=paint;
  const ro=new ResizeObserver(paint);ro.observe(canvas);
  root._dispose=()=>{dead=true;end();ro.disconnect();};
  paint();
  try{
    const {sessions}=await api(url+'sessions');
    if(!dead)$('#fm-session').innerHTML=sessions.length?sessions.map(n=>`<option>${esc(n)}</option>`).join(''):'<option value="">暂无实验会话</option>';
    const device=await api(url+'device');
    if(!dead&&device.active&&serial===0){$('#fm-session').value=device.session;void open('usb');}
  }catch(e){if(!dead)error.textContent=e.message;}
}
