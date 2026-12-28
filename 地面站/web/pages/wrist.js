import {notify,esc} from '../api.js';
import {simulator,validate,fields,defaults,columns,modes,curves,bench,grip,step} from '../wrist-sim.js';
import {colors,plot,timeAt} from '../components/wrist-trace.js';
import icon from '../lucide/createElement.js';
import resetIcon from '../lucide/icons/rotate-ccw.js';
import importIcon from '../lucide/icons/file-up.js';
import exportIcon from '../lucide/icons/file-down.js';
import csvIcon from '../lucide/icons/sheet.js';

const scenario=['offset','load','mass','finGain','wristGain','recoil'];
const presets={
  normal:['空载偏深',{}], small:['小偏差',{offset:4}], shallow:['偏浅',{offset:-12}],
  startup:['起拍临界',{offset:13}], deeper:['大偏差',{offset:22}],
  weak:['腕力减半',{wristGain:.5}], strong:['回程阻力增大',{recoil:4}],
  heavy:['持续偏重',{load:110,finGain:.8}],
};
const phases=['待命','收鳍避让','收缩','收端停留','释放','观察','锁定','故障'];
const fixed=(n,d=2)=>n==null?'未稳定':n.toFixed(d);
const time=n=>n==null?'未稳定':fixed(n,3)+' s';
const options=(map,value)=>Object.entries(map).map(([k,v])=>
  `<option value="${k}" ${k===value?'selected':''}>${Array.isArray(v)?v[0]:v}</option>`).join('');
const action=(id,title)=>`<button id="wt-${id}" title="${title}" aria-label="${title}"></button>`;

function panel(p) {
  function group(title,keys,fold=false) {
    const items=keys.map(k=>{
      const [label,min,max,step]=fields[k];
      return `<label>${label}<input type="number" name="${k}" value="${p[k]}" min="${min}" max="${max}" step="${step}" required></label>`;
    }).join('');
    const body=`<div class="wt-grid">${items}</div>`;
    if (!title) return body;
    return fold?`<details><summary>${title}</summary>${body}</details>`:`<h3>${title}</h3>${body}`;
  }
  if (p.mode==='bench') return group('原台架周期',['hz','release','holdA','holdB','a','b'])+
    `<label>运动曲线<select name="curve">${options(curves,p.curve)}</select></label>
    <button type="button" class="primary" id="wt-transfer">将收放时长用于定深</button>
    <p class="small">历史端点仅供波形对照，未绑定 V1 通道。定深为线性限速，展端间隔独立。</p>`;
  if (p.mode==='grip') return group('抓取时序',['gripDelay','gripClose','liftDelay'])+
    '<p class="small">t50 为指令行程的一半。闭合后保持，禁用自动助推与释放。</p>';
  const available=Object.fromEntries(Object.entries(presets).filter(([,entry])=>
    p.mode==='depth' || (entry[1].wristGain===undefined && entry[1].recoil===undefined)));
  const name=Object.keys(available).find(k=>scenario.slice(0,p.mode==='fin'?4:6)
    .every(s=>p[s]===(available[k][1][s]??defaults[s])));
  return `<div class="wt-line"><h3>仿真工况</h3>
      <select id="wt-preset" aria-label="仿真工况"><option value="" disabled>自定义</option>${options(available,name)}</select></div>`+
    group('',scenario.slice(0,2))+
    (p.mode==='depth'?group('介入条件',['enter','reset','confirm','brake'])+
      group('线性收放',['close','open','hold','interval','limit'])+
      '<output id="wt-rate"></output>':'')+
    group('鳍定深 PID',['kp','ki','kd'],true)+
    group('垂向模型假设',scenario.slice(2,p.mode==='fin'?4:6),true);
}

function save(name,content,type) {
  const a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob([content],{type}));
  a.download='r66-v1-preview-'+name;
  a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}

function depthView(p,run) {
  const assist=p.mode==='depth', ref=run(p,false), result=assist?run(p):ref;
  const {n,rows,first,strokes,settled,mae,impulse}=result;
  const sample=(r,k,scale=1)=>Float32Array.from({length:n},(_,i)=>r.rows[columns.length*i+k]*scale);
  const series=[{label:'纯鳍',values:sample(ref,0),color:colors.fin,dashed:assist}];
  if (assist) series.push({label:'鳍腕协同',values:sample(result,0),color:colors.depth});
  const plots=[{title:'深差 / cm',seconds:20,series,band:true,marks:assist?[{y:p.enter}]:[],
    note:assist?'触发 +'+p.enter+' cm  ·  稳定带 ±2 cm':'稳定带 ±2 cm'}];
  if (assist) plots.push({title:'腕部行程 / %',unit:'%',seconds:20,series:[
    {label:'指令',values:sample(result,2,100),color:colors.fin,dashed:true},
    {label:'虚拟反馈',values:sample(result,3,100),color:colors.wrist}]});
  else plots.push({title:'双鳍拍频 / Hz',seconds:20,series:[
    {label:'拍频',values:sample(ref,4),color:colors.fin}]});
  const delta=ref.settled!=null && settled!=null ? ref.settled-settled : null;
  const metrics=[['稳定时间',time(settled)],['平均绝对深差',fixed(mae)+' cm'],
    ['腕部动作',strokes+' 次'],['首次收缩',first==null?'未触发':time(first)]];
  const label=['稳定时间','平均绝对深差 / cm','超调 / cm','末差 / cm','腕冲量 / mN·s'];
  const values=r=>[time(r.settled),fixed(r.mae),fixed(r.overshoot),fixed(r.end),fixed(r.impulse,1)];
  const comparison=[['纯鳍',...values(ref)]];
  if (assist) comparison.push(['鳍腕协同',...values(result)]);
  const table=items=>items.map((row,i)=>'<tr>'+row.map((v,j)=>
    i&&j?'<td>'+v+'</td>':'<th>'+v+'</th>').join('')+'</tr>').join('');
  const diff=!assist?'腕部禁用':!strokes?'腕部未介入':delta==null?'至少一组未稳定':
    delta===0?'两组同时稳定':(delta>0?'比纯鳍快 ':'比纯鳍慢 ')+time(Math.abs(delta));
  return {plots,metrics,detail:`<div class="wt-line"><h3>同工况对照</h3>
    <strong class="${delta<0?'bad':delta>0?'good':''}">${diff}</strong></div>
    <table class="wt-wide">${table([['模式',...label],...comparison])}</table>
    <table class="wt-narrow">${table(['模式',...label].map((v,i)=>[v,...comparison.map(row=>row[i])]))}</table>
    <p class="small">目标 45 cm，正值偏深。稳定时间：进入 ±2 cm 后保持至 20 s，至少持续 1 s。垂向单轴模型，腕力与回程阻力未实测。</p>`,
    read(t) {
      const j=columns.length*Math.round(t/step);
      return `${fixed(t,3)} s　深差 ${fixed(rows[j])} cm　纯鳍 ${fixed(ref.rows[j])} cm　${fixed(rows[j+4])} Hz`+
        (assist?`　${phases[rows[j+5]]} ${fixed(100*rows[j+3],1)}%　腕力 ${fixed(rows[j+9],1)} mN`:'');
    },
    csv() {
      const lines=[['s',...columns,'fin_only_error_cm','fin_only_hz'].join(',')];
      for (let i=0;i<n;i++){
        const j=i*columns.length;
        lines.push([fixed(i*step,3),...rows.subarray(j,j+columns.length),ref.rows[j],ref.rows[j+4]].join(','));
      }
      return lines.join('\n');
    }};
}

function preview(p) {
  const isGrip=p.mode==='grip', wave=isGrip?grip(p):bench(p);
  const total=isGrip?wave.until:2*wave.period, seconds=total/1000;
  const values=Float32Array.from({length:2001},(_,i)=>wave.value(i*total/2000));
  const plots=[{title:'闭合行程 / %',seconds,unit:'%',series:[
    {label:isGrip?'闭合保持':'整组腕',values:values.map(v=>v*100),color:colors.wrist}],
    marks:isGrip?[{t:wave.t50/1000},{t:wave.lift/1000,color:colors.depth}]:[],
    note:isGrip?'棕色：t50  ·  绿色：起升':'连续两周期'}];
  const pulse=v=>p.a+(p.b-p.a)*v;
  if (!isGrip) plots.push({title:'历史端点 / μs',seconds,unit:'μs',series:[
    {label:'波形预览',values:values.map(pulse),color:colors.depth}]});
  const ms=v=>fixed(v,1)+' ms';
  return {plots,metrics:isGrip?[['收缩开始',ms(p.gripDelay)],['t50',ms(wave.t50)],['完全闭合',ms(wave.end)],['起升',ms(wave.lift)]]:
    [['周期',ms(wave.period)],['收缩',ms(wave.close)],['释放',ms(wave.open)],['收放速比',fixed(wave.open/wave.close)]],
    detail:isGrip?'<h3>闭合保持 · 鳍起升</h3><p>仅预演指令时序，未模拟接触力、持球或离底过程。</p>':
      '<h3>Mac 台架 · eaa098c</h3><p>展端停留 → 收缩 → 收端停留 → 释放。历史脉宽不参与 V1 定深仿真。</p>',
    read(t) {
      const v=wave.value(t*1000);
      return ms(t*1000)+'　闭合 '+fixed(v*100,1)+'%　'+
        (isGrip?(t*1000>=wave.lift?'已到起升时刻':'等待起升'):fixed(pulse(v),1)+' μs');
    },
    csv:()=>[isGrip?'ms,closure,lift':'ms,closure,preview_us',
      ...Array.from(values,(v,i)=>[i*total/2000,v,isGrip?+(i*total/2000>=wave.lift):pulse(v)].join(','))].join('\n')};
}

export async function mount(root) {
  root.className='wt';
  const $=selector=>root.querySelector(selector);
  let disposed=false, run, view, cursor=null, p=defaults, pending;
  const observer=new ResizeObserver(()=>draw());
  root._dispose=()=>{disposed=true;observer.disconnect();clearTimeout(pending);};
  root.innerHTML=`<div class="wt-line wt-head"><h1>鳍腕调参</h1><span>V1 旧板 · R66　离线仿真，不下发</span>
    <div class="wt-file">${action('reset','恢复本页默认值')}${action('import','导入腕部仿真参数 JSON')}
    ${action('export','导出腕部仿真参数 JSON')}${action('csv','导出当前轨迹 CSV')}
    <input id="wt-file" type="file" accept=".json,application/json" hidden></div></div>
    <div class="wt-modes" role="group" aria-label="腕部模式">
    ${Object.entries(modes).map(([k,v])=>`<button data-mode="${k}">${v}</button>`).join('')}</div>
    <div class="wt-work"><form id="wt-form" novalidate></form>
    <section id="wt-result" aria-label="仿真结果">加载 V1 控制器…</section></div>`;
  const result=$('#wt-result'),form=$('#wt-form');
  for (const [id,shape] of Object.entries({reset:resetIcon,import:importIcon,export:exportIcon,csv:csvIcon}))
    $('#wt-'+id).append(icon(shape));
  function valid(b) { $('#wt-export').disabled=$('#wt-csv').disabled=!b; }
  valid(false);
  try {
    const cached=localStorage.getItem(defaults.schema);
    if (cached) p=validate(JSON.parse(cached));
  } catch {notify('本地参数无效，已使用仿真默认值',true);}
  try {
    const response=await fetch('/assets/r66-wrist.wasm',{cache:'no-store'});
    if (!response.ok) throw Error('缺少仿真文件');
    run=simulator(await response.arrayBuffer());
  } catch(e) {
    result.textContent='V1 控制器加载失败：'+e.message;
    return;
  }
  if (disposed) return;
  function draw() {
    if (!view || disposed) return;
    result.querySelectorAll('canvas').forEach((canvas,i)=>plot(canvas,view.plots[i],cursor));
    $('#wt-point').textContent=cursor==null?'':view.read(cursor);
  }
  function compute(q) {
    clearTimeout(pending);
    valid(false);
    try {
      validate(q);
      view=['fin','depth'].includes(q.mode)?depthView(q,run):preview(q);
      p=q;
    } catch(e) {
      view=null;
      result.innerHTML='<p class="bad" role="alert">'+esc(e.message)+'</p>';
      if ($('#wt-rate')) $('#wt-rate').textContent='';
      return;
    }
    cursor=null;
    result.innerHTML=`<div class="wt-metrics">${view.metrics.map(([k,v])=>
      `<div><span>${k}</span><strong>${v}</strong></div>`).join('')}</div>
      ${view.plots.map(({title,series,note})=>`<div class="wt-line wt-key"><h3>${title}</h3>
       ${series.map(s=>`<span style="color:${s.color}" class="${s.dashed?'dashed':''}">${s.label}</span>`).join('')}
       ${note?`<small>${note}</small>`:''}</div><canvas aria-label="${title}"></canvas>`).join('')}
      <output id="wt-point"></output>${view.detail}`;
    result.querySelectorAll('canvas').forEach(canvas=>{
      canvas.onpointermove=canvas.onpointerdown=e=>{cursor=timeAt(e,view.plots[0].seconds);draw();};
      canvas.onpointerleave=()=>{cursor=null;draw();};
    });
    draw();
    if ($('#wt-rate')) $('#wt-rate').textContent=`收 ${fixed(1000/p.close)} · 放 ${fixed(1000/p.open)} 行程/s`;
    valid(true);
    try { localStorage.setItem(defaults.schema,JSON.stringify(p)); }
    catch { notify('浏览器未能保存草稿',true); }
  }
  function show(q) {
    root.querySelectorAll('[data-mode]').forEach(b=>{
      const on=b.dataset.mode===q.mode;
      b.classList.toggle('active',on);
      b.setAttribute('aria-pressed',String(on));
    });
    form.innerHTML=panel(q);
    compute(q);
  }
  function changed() {
    const q={...p};
    for (const input of form.querySelectorAll('[name]'))
      q[input.name]=input.type==='number'?input.valueAsNumber:input.value;
    compute(q);
  }
  root.querySelectorAll('[data-mode]').forEach(b=>b.onclick=()=>show({...p,mode:b.dataset.mode}));
  form.onsubmit=e=>{e.preventDefault();changed();};
  form.oninput=e=>{
    if (!e.target.name) return;
    if (scenario.includes(e.target.name)) $('#wt-preset').value='';
    clearTimeout(pending);
    valid(false);
    pending=setTimeout(changed,120);
  };
  form.onchange=e=>{
    if (e.target.id==='wt-preset') {
      const values=presets[e.target.value][1];
      for (const k of scenario) if (form.elements[k]) form.elements[k].value=values[k]??defaults[k];
    }
    changed();
  };
  form.onclick=e=>{
    if (e.target.id!=='wt-transfer' || !view) return;
    try {
      const wave=bench(p);
      show(validate({...p,mode:'depth',close:Math.round(wave.close),open:Math.round(wave.open),hold:p.holdB}));
    } catch(error) {notify(error.message,true);}
  };
  $('#wt-reset').onclick=()=>{
    const q={...p};
    for (const input of form.querySelectorAll('[name]')) q[input.name]=defaults[input.name];
    show(q);
  };
  $('#wt-import').onclick=()=>$('#wt-file').click();
  $('#wt-file').onchange=async e=>{
    const file=e.target.files[0];
    e.target.value='';
    if (!file) return;
    try {
      if (file.size>16384) throw Error('文件超过 16 KB');
      const q=validate(JSON.parse(await file.text()));
      if (!disposed) show(q);
    } catch(error) { notify('无法导入：'+error.message,true); }
  };
  $('#wt-export').onclick=()=>save('draft.json',JSON.stringify(p,null,2),'application/json');
  $('#wt-csv').onclick=()=>save(p.mode+'.csv',view.csv(),'text/csv');
  observer.observe(result);
  show(p);
}
