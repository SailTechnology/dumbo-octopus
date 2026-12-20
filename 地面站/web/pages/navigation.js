import {api, bind, notify} from '../api.js';
import {store, subscribe} from '../store.js';
import {TraceHistory} from './navigation-history.js';

// 页面切换保留本会话轨迹；不会保存在浏览器关闭之后。
const history = {session:null, xy:new TraceHistory('x','y'), z:new TraceHistory('t','z')};
let disposeCurrent = null;
const number = x => typeof x === 'number' && Number.isFinite(x);
const fmt = (x, n=2) => number(x) ? x.toFixed(n) : '—';
const reasonText = x => Array.isArray(x) ? x.join('；') : (x == null || x === '' ? '—' : String(x));

function graph(points, xkey, ykey, xLabel, yLabel, bounds, equalScale=false) {
  if (!points.length || !bounds) return '<text x="40" y="90" fill="#6b7280">等待有效数据</text>';
  const {xmin,xmax,ymin,ymax}=bounds;
  const sx=490/(xmax-xmin), sy=165/(ymax-ymin);
  const xscale=equalScale?Math.min(sx,sy):sx, yscale=equalScale?Math.min(sx,sy):sy;
  const width=(xmax-xmin)*xscale, height=(ymax-ymin)*yscale;
  const px=v=>55+(v-xmin)*xscale, py=v=>200-(v-ymin)*yscale;
  let paths='', segment=[], color='';
  const flush=()=>{
    if(segment.length===1){const [x,y]=segment[0].split(',');paths+=`<circle cx="${x}" cy="${y}" r="2" fill="${color}"/>`;}
    else if(segment.length) paths+=`<polyline fill="none" stroke="${color}" stroke-width="2" points="${segment.join(' ')}"/>`;
    segment=[];
  };
  for(const p of points){if(p.breakBefore || (color && color!==p.color))flush();color=p.color;segment.push(`${px(p[xkey]).toFixed(1)},${py(p[ykey]).toFixed(1)}`);}
  flush();
  return `<path d="M55 ${200-height}V200H${55+width}" fill="none" stroke="#9ca3af"/>${paths}<text x="55" y="218" fill="#374151">${fmt(xmin,1)}　${xLabel}　${fmt(xmax,1)}</text><text x="4" y="15" fill="#374151">${yLabel} ${fmt(ymax,1)}</text><text x="4" y="198" fill="#374151">${fmt(ymin,1)}</text>`;
}

export async function mount(root) {
  if(disposeCurrent) disposeCurrent();
  root.innerHTML=`<h1>实时定位观察</h1>
  <section class="card"><div class="actions"><button id="nav-start" class="primary">开始旁路定位</button><button id="nav-stop">停止旁路定位</button><label><input id="nav-experimental" type="checkbox"> 尝试估计本次启动航向（实验）</label></div><p class="small">仅显示与记录定位结果。新开机没有历史航向基准时，需勾选实验选项后开始；灰色候选尚不可作为控制依据。</p><p id="nav-status" aria-live="polite">正在读取状态</p></section>
  <section class="card"><h2>当前位置</h2><p id="nav-position">等待数据</p><p class="small">单位 cm；Z 以池底为零向上，代表顶部压力口代理点。</p><p id="nav-detail"></p><p id="nav-log"></p></section>
  <div class="grid"><section class="card"><h2>本会话水平轨迹</h2><svg id="nav-xy" viewBox="0 0 560 230" role="img" aria-label="水平轨迹" style="width:100%;height:auto"></svg></section><section class="card"><h2>本会话高度曲线</h2><svg id="nav-z" viewBox="0 0 560 230" role="img" aria-label="高度曲线" style="width:100%;height:auto"></svg></section></div><p class="small">蓝色：合格跟踪；灰色：实验候选。断流及资格切换处断开。长记录抽稀展示，每图最多 6000 点，保留会话首尾；完整原始输出见日志目录。</p>`;
  let active=true, timer=null, busy=false, polling=false, revision=0, lastFetch=null, snap=null, fetchError='';
  let xyRevision=-1, zRevision=-1;
  const el=id=>root.querySelector('#'+id);
  function draw(){
    if(!active)return;
    const e=snap?.estimate, elapsed=lastFetch===null ? 0 : Math.max(0,(performance.now()-lastFetch)/1000);
    const stale=lastFetch===null || elapsed>1 || (number(e?.host_output_age_s) && e.host_output_age_s+elapsed>.5) || (number(e?.position_age_upper_s) && e.position_age_upper_s+elapsed>.5) || (number(e?.health?.state_age_s) && e.health.state_age_s+elapsed>.5);
    const xyz=e?.position_cm, valid=!!snap?.active && !stale && e?.position_valid===true && Array.isArray(xyz) && xyz.length===3 && xyz.every(number) && number(e.position_time_s);
    const supportFresh=['optical','imu','pressure'].every(k=>number(e?.health?.[k+'_age_s']) && e.health[k+'_age_s']+elapsed<=.5);
    const qualified=valid && supportFresh && snap.status==='TRACKING' && e.health?.status==='TRACKING' && e.usable_for_display===true && e.display_mode==='qualified_support';
    const candidate=valid && ['experimental_candidate','qualified_support'].includes(e.display_mode) && !qualified;
    const show=qualified || candidate;
    const sid=snap?.session_id ?? e?.session_id ?? null;
    if(sid!==null && sid!==history.session){history.session=sid;history.xy.clear();history.z.clear();}
    const color=qualified?'#2563eb':'#6b7280', kind=qualified?'qualified':'candidate';
    history.xy.observe(show && sid!==null ? {x:xyz[0],y:xyz[1],t:e.position_time_s,color,kind} : null);
    // 没有水平位置时，仅在压力样本本身新鲜且状态未失效时显示独立高度。
    const heightOk=!!snap?.active && !stale && !['INVALID','STOPPED'].includes(snap.status) && number(e?.height_cm) && number(e?.pressure_sample_s) && number(e?.health?.pressure_age_s) && e.health.pressure_age_s+elapsed<=.16;
    const zTime=show ? e.position_time_s : (heightOk ? e.pressure_sample_s : null);
    const zValue=show ? xyz[2] : (heightOk ? e.height_cm : null);
    history.z.observe(sid!==null && number(zTime) && number(zValue) ? {t:zTime,z:zValue,color,kind:show?kind:'pressure'} : null);
    const state=fetchError ? '连接中断' : (stale && snap?.active ? '数据过期' : (snap?.status || '等待状态'));
    const reason=fetchError || (stale && snap?.active ? '未收到新鲜定位快照' : reasonText(snap?.reason));
    el('nav-status').textContent=`状态：${state} · ${reason}${candidate?' · 灰色实验候选':''}`;
    el('nav-position').textContent=show?`${qualified?'合格跟踪':'实验候选（不可用于控制）'}：X ${fmt(xyz[0])}　Y ${fmt(xyz[1])}　Z ${fmt(xyz[2])} cm`:(heightOk?`当前位置：X —　Y —　顶部 Z ${fmt(e.height_cm)} cm（压力独立高度）`:'当前位置：—');
    const diagnostics=!!snap?.active && !stale && !!e;
    const queue=diagnostics?e.host_queue_age_s:null, capture=diagnostics?e.host_capture_age_s:null;
    el('nav-detail').textContent=`位置时间 ${fmt(diagnostics?e.position_time_s:null,3)} s · 位置龄期上界 ${fmt(diagnostics && number(e.position_age_upper_s)?e.position_age_upper_s+elapsed:null,3)} s · 光窗中心龄期 ${fmt(diagnostics && number(e.optical_observation_age_s)?e.optical_observation_age_s+elapsed:null,3)} s · 校正释放龄期 ${fmt(diagnostics && number(e.health?.optical_age_s)?e.health.optical_age_s+elapsed:null,3)} s · 计算 ${fmt(diagnostics?e.processing_ms:null,1)} ms · 排队 ${fmt(queue,3)} s · 采集龄期 ${fmt(capture,3)} s · 灯数 ${fmt(diagnostics?e.last_lamp_count:null,0)}`;
    el('nav-log').textContent=`日志目录：${snap?.log_directory || '—'}`;
    if(xyRevision!==history.xy.revision){el('nav-xy').innerHTML=graph(history.xy.points,'x','y','X / cm','Y / cm',history.xy.bounds,true);xyRevision=history.xy.revision;}
    if(zRevision!==history.z.revision){el('nav-z').innerHTML=graph(history.z.points,'t','z','时间 / s','Z / cm',history.z.bounds);zRevision=history.z.revision;}
    el('nav-start').disabled=busy || snap?.active===true || snap?.stopping===true;
    el('nav-stop').disabled=busy || snap?.active!==true;
  }
  function accept(s,transit=0){if(!active || !s || typeof s!=='object')return;const received=performance.now();if(lastFetch===null || received-lastFetch>1000){history.xy.observe(null);history.z.observe(null);}snap=JSON.parse(JSON.stringify(s));const e=snap.estimate;if(e){for(const k of ['position_age_upper_s','position_age_lower_s','optical_observation_age_s','host_output_age_s'])if(number(e[k]))e[k]+=transit;for(const k of ['optical','imu','pressure','state'])if(number(e.health?.[k+'_age_s']))e.health[k+'_age_s']+=transit;}lastFetch=received;fetchError='';draw();}
  async function refresh(){if(polling || busy)return;polling=true;const started=revision,requested=performance.now();try{const data=await api('/gcs/api/navigation');if(started===revision)accept(data,Math.max(0,(performance.now()-requested)/1000));}catch(error){if(!active || started!==revision)return;fetchError=error.message;lastFetch=null;history.xy.observe(null);history.z.observe(null);draw();}finally{polling=false;}}
  async function command(action){revision++;busy=true;draw();try{const result=await api('/gcs/api/navigation',{action,experimental_startup:el('nav-experimental').checked});accept(result);notify(action==='start'?'已请求开始旁路定位':'已停止旁路定位');}finally{busy=false;draw();}}
  bind(root,'nav-start',()=>command('start'));bind(root,'nav-stop',()=>command('stop'));
  const unsub=subscribe(()=>{if(lastFetch===null && !fetchError && store.state?.realtime_navigation)accept(store.state.realtime_navigation);});
  timer=setInterval(()=>{draw();void refresh();},100);
  root._dispose=disposeCurrent=()=>{active=false;clearInterval(timer);unsub();history.xy.observe(null);history.z.observe(null);if(disposeCurrent===root._dispose)disposeCurrent=null;};
  await refresh();
}
export function unmount(){if(disposeCurrent)disposeCurrent();}

