import {api,bind,esc,notify,pretty} from '../api.js';
import {store,subscribe,symmetricPwm,fresh} from '../store.js';
import '../unified-motion.js';
import '../motion-math.js';
import {mountDepth} from '../components/depth.js';
import {mountYaw} from '../components/yaw.js';
import {mountWater,waterAmplitude} from '../components/water.js';
import {probeWindows} from '../yaw-registration.js';

function drawHorizon(canvas, state) {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const telemetry = state.telemetry || {};
  const rpy = telemetry.rpy;
  const age = telemetry.imu_age_ms;
  const elapsed = Math.max(0, Date.now() - store.updated);
  const valid = fresh() && telemetry.imu_valid === true &&
    Number.isFinite(age) && age + elapsed < 1000 &&
    Array.isArray(rpy) && Number.isFinite(rpy[0]) && Number.isFinite(rpy[1]);
  const { width, height } = canvas;
  ctx.clearRect(0, 0, width, height);
  canvas.dataset.poseState = valid ? 'valid' : 'unavailable';
  if (!valid) {
    ctx.fillStyle = '#e5ecee';
    ctx.fillRect(0, 0, width, height);
    ctx.fillStyle = '#425c66';
    ctx.font = '16px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('姿态不可用：等待新鲜有效 IMU 数据', width / 2, height / 2);
    return;
  }
  // 机头上仰时地平线下移；右滚时地平线相对机体反向倾斜。
  const pitchOffset = Math.max(-height, Math.min(height, rpy[1] * height / 45));
  const span = Math.hypot(width, height) * 2;
  ctx.save();
  ctx.translate(width / 2, height / 2);
  ctx.rotate(-rpy[0] * Math.PI / 180);
  ctx.translate(0, pitchOffset);
  ctx.fillStyle = '#bde4eb';
  ctx.fillRect(-span, -span, span * 2, span);
  ctx.fillStyle = '#d0c9ad';
  ctx.fillRect(-span, 0, span * 2, span);
  ctx.strokeStyle = '#355a62';
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(-span, 0); ctx.lineTo(span, 0); ctx.stroke();
  ctx.restore();
  ctx.strokeStyle = '#173c48';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(width / 2 - 28, height / 2); ctx.lineTo(width / 2 - 8, height / 2);
  ctx.moveTo(width / 2 + 8, height / 2); ctx.lineTo(width / 2 + 28, height / 2);
  ctx.moveTo(width / 2, height / 2 - 4); ctx.lineTo(width / 2, height / 2 + 4);
  ctx.stroke();
}
export async function mount(root){
 root.innerHTML=`<h1>运动与步态</h1><div class="grid"><div><div id="depth"></div><section class="card"><h2>实时姿态与输出</h2><div id="attitude" class="metric">等待遥测</div><canvas id="horizon" width="460" height="150"></canvas><div class="actions"><a href="#mapping" class="button" target="_blank" rel="noopener">R66 三维对照 ↗</a></div><details><summary>旧版静态总装</summary><button id="model-open">加载本地三维模型</button><canvas id="model" width="460" height="320"></canvas><p id="model-status">按需加载，不影响实时监测。</p></details><p id="gyro"></p><div class="scroll"><table><thead><tr><th>通道</th><th>角色</th><th>PWM μs</th><th>指令角</th><th>电流 A</th></tr></thead><tbody id="outputs"></tbody></table></div><canvas id="trend" width="460" height="100"></canvas><p class="small">曲线为最近 30 秒接收的遥测，角度为指令或观测值，不代表舵机角度反馈。</p></section></div><div><section class="card"><h2>双鳍步态控制</h2><div class="actions"><button id="start" class="primary">▶ 启动实机运动</button><button id="apply">实时应用参数</button><button id="save">应用并保存到主板 NVS</button><button id="read">读取主板</button></div><p id="parameter-status" class="notice">正在读取参数草稿…</p><div class="actions"><select id="profile"><option value="">选择方案</option></select><input id="profile-name" placeholder="方案名称"><button id="profile-save">保存方案</button><button id="export">导出 JSON</button><label>导入 JSON<input type="file" id="import" accept="application/json"></label></div><div class="actions"><button id="freq-minus">拍频 −0.05 Hz</button><input id="freq-range" aria-label="拍频滑块" type="range" min="0.05" max="5" step="0.05" value="0.5"><button id="freq-plus">拍频 +0.05 Hz</button></div><p><a href="#installation">通道、中位、方向与行程在永久安装参数表中设置</a>；动作方案只修改本次动作。</p><div id="parameters"></div><div class="actions"><label>轴序号 0～3<input type="number" id="axis" min="0" max="3" value="0"></label><button id="alignment">从舵机内部读回换算</button></div><p id="alignment-status"></p></section></div></div>`;
 root.querySelector('#parameter-status').insertAdjacentHTML('afterend','<section class="card"><h2>板载池试序列</h2><div class="actions"><button id="pool-trial-4">① 深度方向校验 5 cm</button><button id="pool-trial-1">② 定深 120 s</button><button id="pool-trial-2">③ 上下移动 30 cm</button><button id="pool-trial-3">④ 直线前进 2 档</button></div><p id="pool-trial-status" class="notice">启动后指示灯变色，20 s 内把机器人放入水中；到时以当前深度作为定深参考，以当前 IMU 航向作为锁定目标并开始运动。前进组中档推力需求 0.12 N 30 s，高档推力需求 0.27 N 30 s；实际拍频和 A/B 行程由统一分配器决定。</p><div class="actions"><label>中档推力 / N<input id="trial-force-1" type="number" min="0" max="10" step="0.01" value="0.12"></label><label>高档推力 / N<input id="trial-force-2" type="number" min="0" max="10" step="0.01" value="0.27"></label></div></section>');
 root.querySelector('#pool-trial-status').insertAdjacentHTML('beforebegin',
   '<label class="pool-recheck"><input type="checkbox" id="pool-recheck" autocomplete="off">仅本次定深或双档前进：失航后主动复核 12 拍</label>');
 const recheck=root.querySelector('#pool-recheck');
 const disposeDepth=mountDepth(root.querySelector('#depth'));
root.querySelector('#depth').insertAdjacentHTML('afterend',`<section class="card"><h2>统一控制遥测</h2><p id="depth-hold-status" class="notice">等待深度传感器</p><div class="metrics"><div class="metric"><span>目标深度</span><strong id="depth-target">—</strong></div><div class="metric"><span>当前深度</span><strong id="depth-current">—</strong></div><div class="metric"><span>误差 / 垂向速率</span><strong id="depth-error-rate">—</strong></div><div class="metric"><span>目标 / 预测垂向力</span><strong id="vertical-force">—</strong></div><div class="metric"><span>实际拍频</span><strong id="unified-frequency">—</strong></div><div class="metric"><span>A / B 行程</span><strong id="unified-amplitudes">—</strong></div><div class="metric"><span>前向推力 / 残差</span><strong id="forward-allocation">—</strong></div><div class="metric"><span>航向保持</span><strong id="heading-lock">—</strong></div></div><p class="small">常规控制优先深度、航向和前向。辨识期间不回正航向或姿态。</p></section>`);
 root.querySelector('#freq-minus').textContent='频率上界 −0.05 Hz';
 root.querySelector('#freq-plus').textContent='频率上界 +0.05 Hz';
 root.querySelector('#freq-range').setAttribute('aria-label','统一分配频率上界');
 let view=null,history=[],dirty=false,model=null,readIdentity=null,reading=false;
 const capture=()=>{if(!view)throw Error('尚未读取参数草稿');
const c=structuredClone(view.draft);
root.querySelectorAll('[data-key]').forEach(el=>{let v=el.type==='checkbox'?el.checked:Number(el.value);
if(el.type!=='checkbox'&&(el.value===''||!Number.isFinite(v)))throw Error('参数 '+el.dataset.key+' 需要有效数值');
if(el.dataset.index==='')c[el.dataset.key]=v;
else c[el.dataset.key][Number(el.dataset.index)]=v;
});
c.unified_yaw_recheck=false;
return c;
};
 const binding=()=>({draft_revision:view.draft_revision,device_id:view.board?.device_id,boot_id:view.board?.boot_id,parameter_revision:view.board?.parameter_revision});
 function render(config=view.draft){const schema=view.schema?.parameters||[];
recheck.checked=false;
const ioKeys=['channel','direction','center_us','trim_us','min_us','max_us','pwm_half_span_us','flap_total_deg'];
const unified=Number(config.controller_id)===3;
const essential=['stabilize','autonomous','depth_hold','controller_id'];
const unifiedGroup=p=>essential.includes(p.key)||['统一控制','模型先验','步态辨识'].includes(p.group);
const ioGroup=p=>ioKeys.includes(p.key)||p.group==='输出映射';
const core=['frequency_hz','amplitude_us','twist_us','bias_us','yaw_rate_dps','waveform_id','stroke_fraction'];
const groups=unified?[['统一控制与模型先验',unifiedGroup],['输出映射与有效行程',ioGroup],['旧步态参数（统一模式不读取）',p=>!unifiedGroup(p)&&!ioGroup(p)]]:
  [['核心步态',p=>core.includes(p.key)],['姿态自稳与闭环',p=>!core.includes(p.key)&&!ioKeys.includes(p.key)],['通道映射与中位',p=>ioKeys.includes(p.key)]];
root.querySelector('#parameters').innerHTML=groups.map(([name,filter],g)=>`<details ${g===0?'open':''}><summary>${name}</summary><div class="scroll"><table><tbody>${schema.filter(p=>!p.hidden&&!(view.installation_fields||[]).includes(p.key)&&filter(p)).flatMap(p=>(Array.isArray(config[p.key])?config[p.key].map((_,i)=>i):[null]).map(i=>{let v=i===null?config[p.key]:config[p.key][i],attr=`data-key="${esc(p.key)}" data-index="${i??''}"`;
return `<tr><td>${esc(p.label)} ${i===null?'':i} <small>${esc(p.unit||'')}</small></td><td>${p.type==='bool'?`<input type="checkbox" ${attr} ${v?'checked':''}>`:p.choices?`<select ${attr}>${Object.entries(p.choices).map(([k,n])=>`<option value="${esc(k)}" ${Number(k)===v?'selected':''}>${esc(n)}</option>`).join('')}</select>`:`<input type="number" step="any" ${attr} value="${esc(v)}">`}</td></tr>`;
})).join('')}</tbody></table></div></details>`).join('');
root.querySelectorAll('[data-key]').forEach(e=>e.oninput=()=>{dirty=true;
root.querySelector('#parameter-status').textContent='有待应用修改';
});
root.querySelector('#profile').innerHTML='<option value="">选择方案</option>'+Object.keys(view.profiles||{}).map(x=>`<option>${esc(x)}</option>`).join('');
}
 const readTrial=async()=>{
   const r=await api('/gcs/api/parameters',{action:'read'});
   if(!root.isConnected || !view)throw Error('页面已切换或未就绪');
   view={...view,board:r.board};
   return r.board;
 };
 const updateWater=mountWater(root,()=>view?.board,readTrial);
 const updateYaw=mountYaw(root,capture,config=>{
   render(config);dirty=true;
   root.querySelector('#parameter-status').textContent=config.unified_identification_mode?
     '固定辨识草稿 · 无航向与深度反馈 · 未发送':
     '单通道定深锁航草稿 · 失航保护'+(config.unified_yaw_recovery?'开启':'关闭')+' · 未发送';
 },()=>view?.board,readTrial,()=>{recheck.checked=false;});
 async function request(action,extra={}){view=await api('/gcs/api/parameters',{action,...binding(),...extra});
return view;
}
 async function read(){if(!view)view=await api('/gcs/api/parameters');
view=await request('read');
root.querySelector('#parameter-status').textContent='已读取主板；草稿保持独立';
render();
}
 bind(root,'model-open',async()=>{await import('/assets/fov-geometry.js');
await import('/assets/cad-viewer.js');
model=window.mountCad('model',{});
root.querySelector('#model-status').textContent=model?'三维模型已启动':'模型未能启动';
});
  function setFrequency(n){const input=root.querySelector('[data-key=unified_frequency_max_hz]')||root.querySelector('[data-key=frequency_hz]');
 if(!input)throw Error('尚未加载频率上界参数');
input.value=String(Math.max(0.05,Math.min(5,Math.round(n*100)/100)));
root.querySelector('#freq-range').value=input.value;
input.dispatchEvent(new Event('input',{bubbles:true}));
 } bind(root,'freq-minus',async()=>setFrequency(Number((root.querySelector('[data-key=unified_frequency_max_hz]')||root.querySelector('[data-key=frequency_hz]'))?.value)-0.05));
 bind(root,'freq-plus',async()=>setFrequency(Number((root.querySelector('[data-key=unified_frequency_max_hz]')||root.querySelector('[data-key=frequency_hz]'))?.value)+0.05));
root.querySelector('#freq-range').oninput=e=>{try{setFrequency(Number(e.target.value));
}catch(err){notify(err.message,true);
}};
bind(root,'read',read);
bind(root,'apply',async()=>{const config=capture();
await request('apply',{config});
render();
dirty=false;
notify('已应用并读回');
});
bind(root,'save',async()=>{const config=capture();
await request('save_nvs',{config});
if(view.board?.parameters_saved!==true)throw Error('主板 NVS 保存尚未通过独立读回确认');
render();
dirty=false;
notify('已应用并确认保存到主板');
});
bind(root,'start',async()=>{const config=capture();
recheck.checked=false;
if(config.unified_identification_mode && !confirm(config.unified_bench_frame&&config.unified_identification_mode===1?
 '确认已完成带载方向、机械间隙与保护检查？固定辨识 6 秒，无定深和航向反馈。':'辨识无航向或姿态反馈，需手动停止。确认启动？'))return;
await api('/gcs/api/motion',{action:'start',boot_id:view.board?.boot_id,config});
notify('运动启动请求已完成');
});
 const startPoolTrial=async trial_id=>{
 const selected=recheck.checked;
 recheck.checked=false;
 const config=capture();config.stabilize=true;config.autonomous=true;config.depth_hold=true;config.controller_id=3;config.forward_force_n=0;config.yaw_rate_dps=0;
 const body={action:'pool_trial_start',boot_id:view.board?.boot_id,trial_id,config};
  if(trial_id===3)body.forward_force_demands_n=[1,2].map(i=>Number(root.querySelector(`#trial-force-${i}`).value));
 if(selected){
   if(![1,3].includes(trial_id))throw Error('主动复核仅适用于定深或双档前进，未启动');
   if(view.board?.yaw_controller_id!=='heading-recheck-20261218'||view.board?.config?.unified_yaw_recheck!==false)
     throw Error('请先读取支持主动复核的空闲主板，未启动');
   if(!config.unified_yaw_recovery||!(Math.abs(config.unified_yaw_response_dps)>=6)||!(config.unified_depth_kp>0))
     throw Error('需要开启失航保护、正定深增益及至少 6°/s 的单通道响应，未启动');
   if(!confirm(`确认本次${trial_id===1?'定深':'双档前进'}池试启用主动复核？失航后暂停推进，稳定后额外施加 12 拍正负偏航指令，可能转动。复核失败将保持停推，舵机仍然拍动。`))return;
   config.unified_yaw_recheck=true;
   body.confirm_yaw_recheck=true;
 }
 await api('/gcs/api/motion',body);notify('池试已布置；20 s 后按放入时深度开始');
};
for(const id of [1,2,3,4])bind(root,`pool-trial-${id}`,async()=>startPoolTrial(id));
 bind(root,'profile-save',async()=>{await request('profile',{name:root.querySelector('#profile-name').value,config:capture()});
render();
notify('方案已保存');
});
root.querySelector('#profile').onchange=e=>{const p=view.profiles[e.target.value];
if(p){render({...p.config,...Object.fromEntries((view.installation_fields||[]).map(k=>[k,view.draft[k]]))});
dirty=true;
}};
 bind(root,'export',async()=>{const a=document.createElement('a');
a.href=URL.createObjectURL(new Blob([JSON.stringify({kind:'dumbo_parameters',schema_version:1,config:capture()},null,2)],{type:'application/json'}));
a.download='dumbo-parameters.json';
a.click();
setTimeout(()=>URL.revokeObjectURL(a.href),1000);
});
root.querySelector('#import').onchange=async e=>{try{const v=JSON.parse(await e.target.files[0].text());
if(v.kind!=='dumbo_parameters'||!v.config||Object.keys(v.config).sort().join()!=Object.keys(view.draft).sort().join())throw Error('方案字段不匹配');
render({...v.config,...Object.fromEntries((view.installation_fields||[]).map(k=>[k,view.draft[k]]))});
dirty=true;
notify('已导入草稿，尚未应用');
}catch(err){notify(err.message,true);
}};
 root.querySelector('#alignment').textContent='前往安装参数表';
 root.querySelector('#alignment').onclick=()=>{location.hash='installation';};
 let timer;
 const cancelPending=()=>{
   clearTimeout(timer);recheck.checked=false;
   root.dispatchEvent(new Event('cancel-motion'));
 };
 window.addEventListener('trial-stop',cancelPending);
 const wristSelected=()=>!!root.querySelector('#water-wrist').value;
 root.querySelector('#water-wrist').addEventListener('change',()=>clearTimeout(timer));
root.addEventListener('input',e=>{if(['frequency_hz','unified_frequency_max_hz'].includes(e.target.dataset.key)&&store.state.motion?.active&&!wristSelected()){clearTimeout(timer);
const {boot_id,session_id}=store.state.motion;
timer=setTimeout(async()=>{try{const m=store.state.motion;
if(!root.isConnected||wristSelected()||!m?.active||m.boot_id!==boot_id||m.session_id!==session_id)return;
await api('/gcs/api/motion',{action:'set_frequency',boot_id:m.boot_id,session_id:m.session_id,frequency_hz:Number(e.target.value)});
}catch(err){notify(err.message,true);
}},150);
}});
 const update=s=>{if(!root.isConnected)return;
const identity=s.link?.connected&&s.link?.device_id&&s.motion?.boot_id!=null?`${s.link.device_id}:${s.motion.boot_id}`:null;
if(readIdentity!==identity)recheck.checked=false;
if(view&&identity&&identity!==readIdentity&&!reading){reading=true;
readIdentity=identity;
api('/gcs/api/parameters',{action:'read'}).then(r=>{if(root.isConnected&&identity===readIdentity){view={...view,board:r.board,draft_revision:r.draft_revision};
root.querySelector('#parameter-status').textContent=dirty?'主板已读取；保留当前未应用修改':'主板参数身份和修订已读取';
}}).catch(e=>{if(root.isConnected){readIdentity=null;
root.querySelector('#parameter-status').textContent='读取主板参数失败：'+e.message;
}}).finally(()=>reading=false);
}if(!identity)readIdentity=null;
const t=s.telemetry||{},r=t.rpy||s.motion?.display_body_rpy_deg||[],m=s.motion||{};
updateYaw(m);
updateWater(m);
const depthValid=m.depth_sensor_valid===true&&Number.isFinite(m.depth_sensor_m);
const trialState=m.pool_trial_state||'idle',trialStage=m.pool_trial_stage||'none';
const holdSeconds=Number(m.pool_trial_default_hold_s);
root.querySelector('#pool-trial-1').textContent=Number.isFinite(holdSeconds)&&holdSeconds>0
 ? `② 定深 ${holdSeconds} s` : '② 定深（主板时长）';
root.querySelector('#pool-trial-status').textContent=trialState==='idle'
 ? '待机。池试参数使用当前运动草稿。'
 : `试验 ${m.pool_trial_id} · ${trialState} / ${trialStage} · ${m.pool_trial_reason||''}${trialState==='waiting_placement'?` · 剩余 ${Math.max(0,Math.ceil(Number(m.pool_trial_wait_remaining_ms||0)/1000))} s`:''} · 参考 ${Number(m.pool_trial_reference_m||0).toFixed(3)} m · 目标 ${Number(m.pool_trial_target_m||0).toFixed(3)} m · ${m.pool_trial_depth_control_enabled?'深度修正已启用':'深度修正为零，仅记录深度'}`;
const probeWindow=probeWindows[m.pool_trial_id];
const probe=probeWindow && (m.probe_progress||m.yaw_probe);
if(probe){
  const progress={waiting_placement:'等待放置 · '+Math.ceil(m.pool_trial_wait_remaining_ms/1000)+' s',
    running:probe.step+' / '+probeWindow.cycles+' 拍',centering:'回中，PWM 尚未关闭',
    complete:'试验结束',failed:'试验失败',cancelled:'已取消'}[trialState];
  root.querySelector('#pool-trial-status').textContent=m.fresh?
    '池试 '+m.pool_trial_id+' · '+probeWindow.label+(m.pool_trial_id===7?'':' · '+probe.axis)+' · '+
    progress+(m.pwm_enabled===false?' · PWM 已停止':''):
    '辨识进度已过期，停机状态未知';
}
const holdActive=m.depth_hold_active===true;
root.querySelector('#depth-hold-status').textContent=holdActive
  ? (Number(view?.board?.config?.controller_id)===3?'统一闭环运行：深度 / 航向 / 前向优先，姿态软阻尼':'深度闭环运行')
  : depthValid?'深度传感器有效；启动后捕获当前深度':'深度传感器未归零、无效或数据过期';
root.querySelector('#depth-target').textContent=Number.isFinite(m.depth_target_m)?`${m.depth_target_m.toFixed(3)} m`:'—';
const rawDepth=Number.isFinite(m.depth_raw_m)?m.depth_raw_m:null;
root.querySelector('#depth-current').textContent=depthValid?`${(Number.isFinite(m.depth_m)?m.depth_m:m.depth_sensor_m).toFixed(3)} m${m.depth_rejected&&rawDepth!==null?`（隔离原始 ${rawDepth.toFixed(3)}）`:''}`:'—';
root.querySelector('#depth-error-rate').textContent=Number.isFinite(m.depth_error_m)&&Number.isFinite(m.depth_rate_mps)?`${m.depth_error_m.toFixed(3)} m / ${m.depth_rate_mps.toFixed(3)} m/s`:'—';
const targetWrench=m.target_wrench||[],predictedWrench=m.predicted_wrench||[],gait=m.gait_parameters||[],residual=m.allocation_residual||[];
root.querySelector('#vertical-force').textContent=Number.isFinite(targetWrench[2])&&Number.isFinite(predictedWrench[2])?`${targetWrench[2].toFixed(4)} / ${predictedWrench[2].toFixed(4)} N`:'—';
root.querySelector('#unified-frequency').textContent=Number.isFinite(m.current_frequency_hz)?`${m.current_frequency_hz.toFixed(3)} Hz`:'—';
root.querySelector('#unified-amplitudes').textContent=Number.isFinite(gait[8])&&Number.isFinite(gait[10])?`${gait[8].toFixed(1)}° / ${gait[10].toFixed(1)}°`:'—';
root.querySelector('#forward-allocation').textContent=Number.isFinite(targetWrench[4])&&Number.isFinite(residual[4])?`${targetWrench[4].toFixed(3)} N / ${residual[4].toFixed(3)} N`:'—';
root.querySelector('#heading-lock').textContent=m.heading_valid===true&&Number.isFinite(m.target_yaw_deg)?`目标 ${m.target_yaw_deg.toFixed(1)}° · 误差 ${Number(m.yaw_error_deg||0).toFixed(1)}°`:'等待有效 IMU 航向';
if((m.water_progress||m.water) && m.fresh && trialState!=='idle'){
  root.querySelector('#pool-trial-status').textContent=root.querySelector('#water-live').textContent;
  const pilot=[10,11,15,16].includes(m.pool_trial_id)&&
    (m.water?.map||m.water_controller||view?.board?.water_controller)==='r66-pilot9-adaptive-v1';
  if(trialState==='running'&&pilot){
    root.querySelector('#depth-hold-status').textContent='R66 · 自适应前级 · 九参数网络';
    if(![15,16].includes(m.pool_trial_id))root.querySelector('#heading-lock').textContent='仅观测，无回正';
  }else if(trialState==='running'&&m.pool_trial_id===16){
    root.querySelector('#depth-hold-status').textContent='R66 · 协同定深锁航';
    root.querySelector('#vertical-force').textContent=Number.isFinite(targetWrench[2])&&Number.isFinite(residual[2])?
      `${targetWrench[2].toFixed(4)} / ${(targetWrench[2]-residual[2]).toFixed(4)} N 等效`:'待模型回读';
  }else if(trialState==='running'){
    if(![13,15].includes(m.pool_trial_id))root.querySelector('#heading-lock').textContent='仅观测，无回正';
    root.querySelector('#depth-hold-status').textContent='R66 · 拍频定深'+(m.pool_trial_id===15?' · 展腕直启锁航':m.pool_trial_id===13?' · K 组合锁航':'');
    const wrist=(m.water_progress||m.water).wrist;
    const a=waterAmplitude(wrist,m.pool_trial_id);
    root.querySelector('#unified-amplitudes').textContent=a?a+'° / 40°':'腕态未知';
    root.querySelector('#forward-allocation').textContent=m.pool_trial_id===11?
      (wrist===1?'W = −0.20 至 −0.06':'W = −0.20'):'无前进指令';
  }
}else if(probe && m.fresh && trialState==='running'){
  root.querySelector('#heading-lock').textContent='仅观测，无回正';
  root.querySelector('#depth-hold-status').textContent='辨识中 · 仅拍频定深';
}
if(Number(m.allocation_flags)>0)root.querySelector('#depth-hold-status').textContent+=` · 分配原因位 0x${Number(m.allocation_flags).toString(16)}`;
if(m.roll_braking===true)root.querySelector('#depth-hold-status').textContent+=' · 横滚软制动';
if(m.depth_rejected===true)root.querySelector('#depth-hold-status').textContent+=' · 深度异常帧保持';
root.querySelector('#attitude').textContent=['Roll','Pitch','Yaw'].map((n,i)=>`${n} ${Number.isFinite(r[i])?r[i].toFixed(1)+'°':'—'}`).join('   ');
root.querySelector('#gyro').textContent=`角速度 ${Array.isArray(t.gyro)?t.gyro.map(v=>(v*180/Math.PI).toFixed(1)).join(' / '):'—'} °/s · IMU 温度 ${t.temperature_c??'—'} °C`;
const board = view?.board, config = board?.config, motion = s.motion || {};
const validConfig = fresh() && motion.fresh === true && board?.device_id === s.link?.device_id &&
  board?.boot_id === motion.boot_id && Number.isInteger(motion.parameter_revision) &&
  board?.parameter_revision === motion.parameter_revision && config &&
  Array.isArray(config.channel) && config.channel.length === 4 &&
  Array.isArray(config.center_us) && Array.isArray(config.direction) &&
  Array.isArray(config.pwm_half_span_us) && config.pwm_half_span_us.every(x=>Number.isFinite(x)&&x>0);
const pulses = motion.pulse_us || [];
const angles = validConfig ? window.MotionMath.angles(pulses, config) : null;
const order = validConfig ? config.channel.join(',') : '';
const labels = order === '1,0,4,3' ? ['A1 右 Roll','B1 右 Flap','A2 左 Roll','B2 左 Flap'] :
  order === '4,3,1,0' ? ['A1 左 Roll','B1 左 Flap','A2 右 Roll','B2 右 Flap'] : ['A1 Roll','B1 Flap','A2 Roll','B2 Flap'];
root.querySelector('#outputs').innerHTML = Array.from({length:5}, (_, i) => {
  const channel = s.channels?.[i] || {};
  const axis = validConfig ? config.channel.indexOf(i) : -1;
  const role = validConfig ? (axis >= 0 ? labels[axis] : '未分配') : '—';
  const pulse = pulses[i];
  const angle = angles && Number.isFinite(pulse) && pulse > 0 ? angles[axis >= 0 ? ['A1','B1','A2','B2'][axis] : 'W'] : null;
  return `<tr><td>S${i}</td><td>${esc(role)}</td><td>${esc(pulse ?? '—')}</td><td>${Number.isFinite(angle) ? angle.toFixed(1)+'°' : '—'}</td><td>${esc(channel.current_a ?? '—')}</td></tr>`;
}).join('');
history.push({time:Date.now(),r:r[0]});
history=history.filter(x=>x.time>Date.now()-30000);
const canvas=root.querySelector('#trend'),ctx=canvas.getContext('2d');
if(ctx){ctx.clearRect(0,0,canvas.width,canvas.height);
ctx.beginPath();
history.forEach((p,i)=>{if(Number.isFinite(p.r)){let x=canvas.width-(Date.now()-p.time)/30000*canvas.width,y=50-p.r/180*45;
i?ctx.lineTo(x,y):ctx.moveTo(x,y);
}});
ctx.strokeStyle='#07848b';
ctx.stroke();
}drawHorizon(root.querySelector('#horizon'), s);
};
const unsubscribe=subscribe(update);
const horizonTimer = setInterval(() => drawHorizon(root.querySelector('#horizon'), store.state), 500);
root._dispose=()=>{unsubscribe();
window.removeEventListener('trial-stop',cancelPending);
clearTimeout(timer);
clearInterval(horizonTimer);
disposeDepth();
model?.dispose();
};
update(store.state);
 try{view=await api('/gcs/api/parameters');
if(root.isConnected){render();
root.querySelector('#parameter-status').textContent='草稿就绪；正在等待主板身份';
update(store.state);
}}catch(e){root.querySelector('#parameter-status').textContent='参数读取失败：'+e.message;
}
}



