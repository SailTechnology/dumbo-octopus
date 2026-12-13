import {api,bind,esc,notify,pretty} from '../api.js';
import {store,subscribe,symmetricPwm,fresh} from '../store.js';
import '../motion-math.js';
import {mountDepth} from '../components/depth.js';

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
 root.innerHTML=`<h1>运动与步态</h1><div class="grid"><div><div id="depth"></div><section class="card"><h2>实时姿态与输出</h2><div id="attitude" class="metric">等待遥测</div><canvas id="horizon" width="460" height="150"></canvas><details><summary>本地三维模型</summary><button id="model-open">加载本地三维模型</button><canvas id="model" width="460" height="320"></canvas><p id="model-status">按需加载，不影响实时监测。</p></details><p id="gyro"></p><div class="scroll"><table><thead><tr><th>通道</th><th>角色</th><th>PWM μs</th><th>指令角</th><th>电流 A</th></tr></thead><tbody id="outputs"></tbody></table></div><canvas id="trend" width="460" height="100"></canvas><p class="small">曲线为最近 30 秒接收的遥测，角度为指令或观测值，不代表舵机角度反馈。</p></section></div><div><section class="card"><h2>双鳍步态控制</h2><div class="actions"><button id="start" class="primary">▶ 启动实机运动</button><button id="stop">■ 停止运动</button><button id="apply">实时应用参数</button><button id="save">应用并保存到主板 NVS</button><button id="read">读取主板</button></div><p id="parameter-status" class="notice">正在读取参数草稿…</p><div class="actions"><select id="profile"><option value="">选择方案</option></select><input id="profile-name" placeholder="方案名称"><button id="profile-save">保存方案</button><button id="export">导出 JSON</button><label>导入 JSON<input type="file" id="import" accept="application/json"></label></div><div class="actions"><button id="freq-minus">拍频 −0.05 Hz</button><input id="freq-range" aria-label="拍频滑块" type="range" min="0.05" max="5" step="0.05" value="0.5"><button id="freq-plus">拍频 +0.05 Hz</button></div><p><a href="#installation">通道、中位、方向与行程在永久安装参数表中设置</a>；动作方案只修改本次动作。</p><div id="parameters"></div><div class="actions"><label>轴序号 0～3<input type="number" id="axis" min="0" max="3" value="0"></label><button id="alignment">从舵机内部读回换算</button></div><p id="alignment-status"></p></section></div></div>`;
 root.querySelector('#parameter-status').insertAdjacentHTML('afterend','<section class="card"><h2>板载池试序列</h2><div class="actions"><button id="pool-trial-4">① 深度方向校验 5 cm</button><button id="pool-trial-1">② 定深 40 s</button><button id="pool-trial-2">③ 上下移动 30 cm</button><button id="pool-trial-3">④ 直线前进 2 档</button><button id="pool-trial-stop">停止池试</button></div><p id="pool-trial-status" class="notice">先做 5 cm 双向方向确认，再做定深、上下移动和直线前进。前进组中档 1.0 Hz 20 s，高档 1.5 Hz 20 s；高档是本轮测试上限，不代表已验证机械极限。</p><div class="actions"><label>中档 Hz<input id="trial-freq-1" type="number" min="0.1" max="2" step="0.05" value="1.0"></label><label>高档 Hz<input id="trial-freq-2" type="number" min="0.1" max="2" step="0.05" value="1.5"></label></div></section>');
 const disposeDepth=mountDepth(root.querySelector('#depth'));
 root.querySelector('#depth').insertAdjacentHTML('afterend',`<section class="card"><h2>深度保持遥测</h2><p id="depth-hold-status" class="notice">等待深度传感器</p><div class="metrics"><div class="metric"><span>目标深度</span><strong id="depth-target">—</strong></div><div class="metric"><span>当前深度</span><strong id="depth-current">—</strong></div><div class="metric"><span>误差 / 垂向速率</span><strong id="depth-error-rate">—</strong></div><div class="metric"><span>共同扑幅修正</span><strong id="depth-correction">—</strong></div></div><p class="small">正负方向和有效增益须在去腕版水池小幅辨识；前进以步态频率挡位控制，不代表前向速度闭环。</p></section>`);
 root.querySelector('#freq-minus').textContent='频率 −0.05 Hz';
 root.querySelector('#freq-plus').textContent='频率 +0.05 Hz';
 root.querySelector('#freq-range').setAttribute('aria-label','步态频率挡位');
 let view=null,history=[],dirty=false,model=null,readIdentity=null,reading=false;
 const capture=()=>{if(!view)throw Error('尚未读取参数草稿');
const c=structuredClone(view.draft);
root.querySelectorAll('[data-key]').forEach(el=>{let v=el.type==='checkbox'?el.checked:Number(el.value);
if(el.type!=='checkbox'&&(el.value===''||!Number.isFinite(v)))throw Error('参数 '+el.dataset.key+' 需要有效数值');
if(el.dataset.index==='')c[el.dataset.key]=v;
else c[el.dataset.key][Number(el.dataset.index)]=v;
});
return c;
};
 const binding=()=>({draft_revision:view.draft_revision,device_id:view.board?.device_id,boot_id:view.board?.boot_id,parameter_revision:view.board?.parameter_revision});
 function render(config=view.draft){const schema=view.schema?.parameters||[];
const core=['frequency_hz','amplitude_us','twist_us','bias_us','yaw_rate_dps','waveform_id','stroke_fraction'];
const groups=[['核心步态',p=>core.includes(p.key)],['姿态自稳与闭环',p=>!core.includes(p.key)&&!['channel','direction','center_us','trim_us','min_us','max_us','pwm_half_span_us','flap_total_deg'].includes(p.key)],['通道映射与中位',p=>['channel','direction','center_us','trim_us','min_us','max_us','pwm_half_span_us','flap_total_deg'].includes(p.key)]];
root.querySelector('#parameters').innerHTML=groups.map(([name,filter],g)=>`<details ${g===0?'open':''}><summary>${name}</summary><div class="scroll"><table><tbody>${schema.filter(p=>!p.hidden&&!(view.installation_fields||[]).includes(p.key)&&filter(p)).flatMap(p=>(Array.isArray(config[p.key])?config[p.key].map((_,i)=>i):[null]).map(i=>{let v=i===null?config[p.key]:config[p.key][i],attr=`data-key="${esc(p.key)}" data-index="${i??''}"`;
return `<tr><td>${esc(p.label)} ${i===null?'':i} <small>${esc(p.unit||'')}</small></td><td>${p.type==='bool'?`<input type="checkbox" ${attr} ${v?'checked':''}>`:p.choices?`<select ${attr}>${Object.entries(p.choices).map(([k,n])=>`<option value="${esc(k)}" ${Number(k)===v?'selected':''}>${esc(n)}</option>`).join('')}</select>`:`<input type="number" step="any" ${attr} value="${esc(v)}">`}</td></tr>`;
})).join('')}</tbody></table></div></details>`).join('');
root.querySelectorAll('[data-key]').forEach(e=>e.oninput=()=>{dirty=true;
root.querySelector('#parameter-status').textContent='有待应用修改';
});
root.querySelector('#profile').innerHTML='<option value="">选择方案</option>'+Object.keys(view.profiles||{}).map(x=>`<option>${esc(x)}</option>`).join('');
}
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
 function setFrequency(n){const input=root.querySelector('[data-key=frequency_hz]');
if(!input)throw Error('尚未加载拍频参数');
input.value=String(Math.max(0.05,Math.min(5,Math.round(n*100)/100)));
root.querySelector('#freq-range').value=input.value;
input.dispatchEvent(new Event('input',{bubbles:true}));
} bind(root,'freq-minus',async()=>setFrequency(Number(root.querySelector('[data-key=frequency_hz]')?.value)-0.05));
bind(root,'freq-plus',async()=>setFrequency(Number(root.querySelector('[data-key=frequency_hz]')?.value)+0.05));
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
await api('/gcs/api/motion',{action:'start',boot_id:view.board?.boot_id,config});
notify('运动启动请求已完成');
});
bind(root,'stop',async()=>{await api('/gcs/api/motion',{action:'stop'});
notify('停止请求已完成');
});
const startPoolTrial=async trial_id=>{const config=capture();config.stabilize=true;config.autonomous=true;config.depth_hold=true;
 if(trial_id===4&&Math.abs(config.depth_kp_us_per_m)<1e-3&&Math.abs(config.depth_ki_us_per_m_s)<1e-3&&Math.abs(config.depth_kd_us_per_mps)<1e-3){
  config.depth_kp_us_per_m=50;view.draft.depth_kp_us_per_m=50;
  const gain=root.querySelector('[data-key="depth_kp_us_per_m"]');if(gain)gain.value='50';dirty=true;
 }
 const body={action:'pool_trial_start',boot_id:view.board?.boot_id,trial_id,config};
 if(trial_id===3)body.forward_frequencies_hz=[1,2].map(i=>Number(root.querySelector(`#trial-freq-${i}`).value));
 await api('/gcs/api/motion',body);notify(trial_id===4&&Math.abs(capture().depth_kp_us_per_m-50)<1e-3?'深度方向校验已布置，临时使用 Kp=50 μs/m、±10 μs 修正限幅':'池试已在主板上布置，等待深度稳定');
};
for(const id of [1,2,3,4])bind(root,`pool-trial-${id}`,async()=>startPoolTrial(id));
bind(root,'pool-trial-stop',async()=>{await api('/gcs/api/motion',{action:'pool_trial_stop'});notify('池试停止命令已完成');});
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
root.addEventListener('input',e=>{if(e.target.dataset.key==='frequency_hz'&&store.state.motion?.active){clearTimeout(timer);
timer=setTimeout(async()=>{try{const m=store.state.motion;
await api('/gcs/api/motion',{action:'set_frequency',boot_id:m.boot_id,session_id:m.session_id,frequency_hz:Number(e.target.value)});
}catch(err){notify(err.message,true);
}},150);
}});
 const update=s=>{if(!root.isConnected)return;
const identity=s.link?.connected&&s.link?.device_id&&s.motion?.boot_id!=null?`${s.link.device_id}:${s.motion.boot_id}`:null;
if(view&&identity&&identity!==readIdentity&&!reading){reading=true;
readIdentity=identity;
api('/gcs/api/parameters',{action:'read'}).then(r=>{if(root.isConnected&&identity===readIdentity){view={...view,board:r.board,draft_revision:r.draft_revision};
root.querySelector('#parameter-status').textContent=dirty?'主板已读取；保留当前未应用修改':'主板参数身份和修订已读取';
}}).catch(e=>{if(root.isConnected){readIdentity=null;
root.querySelector('#parameter-status').textContent='读取主板参数失败：'+e.message;
}}).finally(()=>reading=false);
}if(!identity)readIdentity=null;
const t=s.telemetry||{},r=t.rpy||s.motion?.display_body_rpy_deg||[],m=s.motion||{};
const depthValid=m.depth_sensor_valid===true&&Number.isFinite(m.depth_sensor_m);
const trialState=m.pool_trial_state||'idle',trialStage=m.pool_trial_stage||'none';
root.querySelector('#pool-trial-status').textContent=trialState==='idle'
 ? '待机。池试参数使用当前运动草稿。'
 : `试验 ${m.pool_trial_id} · ${trialState} / ${trialStage} · ${m.pool_trial_reason||''} · 参考 ${Number(m.pool_trial_reference_m||0).toFixed(3)} m · 目标 ${Number(m.pool_trial_target_m||0).toFixed(3)} m · ${m.pool_trial_depth_control_enabled?'深度修正已启用':'深度修正为零，仅记录深度'}`;
const holdActive=m.depth_hold_active===true;
root.querySelector('#depth-hold-status').textContent=holdActive
  ? (Number(view?.board?.config?.depth_kp_us_per_m||0)===0&&Number(view?.board?.config?.depth_ki_us_per_m_s||0)===0&&Number(view?.board?.config?.depth_kd_us_per_mps||0)===0?'已捕获目标，当前为监视模式（增益为零）':'深度闭环运行')
  : depthValid?'深度传感器有效；启动后捕获当前深度':'深度传感器未归零、无效或数据过期';
root.querySelector('#depth-target').textContent=Number.isFinite(m.depth_target_m)?`${m.depth_target_m.toFixed(3)} m`:'—';
root.querySelector('#depth-current').textContent=depthValid?`${(Number.isFinite(m.depth_m)?m.depth_m:m.depth_sensor_m).toFixed(3)} m`:'—';
root.querySelector('#depth-error-rate').textContent=Number.isFinite(m.depth_error_m)&&Number.isFinite(m.depth_rate_mps)?`${m.depth_error_m.toFixed(3)} m / ${m.depth_rate_mps.toFixed(3)} m/s`:'—';
root.querySelector('#depth-correction').textContent=Number.isFinite(m.depth_correction_us)?`${m.depth_correction_us.toFixed(1)} μs`:'—';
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
root.querySelector('#outputs').innerHTML = Array.from({length:5}, (_, i) => {
  const channel = s.channels?.[i] || {};
  const axis = validConfig ? config.channel.indexOf(i) : -1;
  const role = validConfig ? (axis >= 0 ? ['左 Roll','左 Flap','右 Roll','右 Flap'][axis] : '未分配') : '—';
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



