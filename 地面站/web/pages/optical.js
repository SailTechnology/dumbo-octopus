import {api,bind,esc,notify} from '../api.js';
import {store,subscribe,sampleReasons,sampleArchived} from '../store.js';
import {mountDepth} from '../components/depth.js';
export async function mount(root){root.innerHTML=`<h1>水池光学采样</h1><section class="card"><div class="actions"><button id="sample-lights" class="primary" disabled>开灯并开始采样</button><button id="clear-empty" title="清空倒计时或零条采样的本轮记录" disabled>清空本轮</button><span id="lit-ready" aria-live="polite">正在核对信标和主板</span></div></section><div id="depth"></div><section class="card"><h2>R8 信标与十路控灯</h2><div class="actions"><label>R8 地址<input id="url" value="http://172.20.10.13"></label><button id="connect">连接 R8</button><label>墙距 / cm<input id="wall" type="number" value="0" min="0" step="0.1"></label><button id="layout">载入两长边六灯草案</button><button id="save">保存草稿</button><button id="run">应用配置并开灯</button><button id="off">■ 立即关灯</button></div><p id="beacon-status">等待读取信标</p><div class="scroll"><table><thead><tr><th>启用</th><th>灯号</th><th>频率 Hz</th><th>占空比 %</th><th>X / Y / Z m</th><th>辨认</th></tr></thead><tbody id="lamps"></tbody></table></div></section><div class="grid"><section class="card"><h2>双光学眼实时信号</h2><div id="eyes">等待数据</div><div class="actions"><label>光学眼<select id="eye"><option value="0">eye0 / 0x44</option><option value="1">eye1 / 0x45</option></select></label><button id="dark">采暗态</button><button id="flat">采均匀光增益</button><button id="cal-save">保存眼标定</button></div><p class="small">请在停止 PWM 后执行标定，按后端返回结果核对。</p></section><section class="card"><h2>板载采样</h2><p>记录原始 IMU、20 Hz 深度和双眼逐象限 250 Hz。入水前启动，30 秒后开始记录，持续 60 秒。已设置的水面零点优先，否则用启动时的压力作为本轮零点。</p><div id="reasons" class="notice">正在检查前置条件</div><div class="actions"><button id="sample-start" class="primary">▶ 联动六灯并开始板载采样</button><button id="sample-sensors" disabled>仅记录主板传感器</button><button id="probe">六灯试码 10 秒</button><button id="cancel">取消采样并关灯</button><button id="export">⬇ 取回板上记录</button><button id="release">确认释放板上内存</button></div><p id="sample-status">等待采样状态</p><pre id="sample-job"></pre><p id="sample-led-legend" class="small">连接主板后核对灯语</p></section></div>`;
 let beacon=null,pool=null,sample=null,layout=null,plan=[],decoder={window_s:.75,update_interval_ms:100},dirty=false,active=true,starting=false,clearing=false;
const disposeDepth=mountDepth(root.querySelector('#depth'));
 function drawLamps(){root.querySelector('#lamps').innerHTML=plan.map((r,i)=>`<tr data-row="${i}"><td><input type="checkbox" data-field="enabled" ${r.enabled?'checked':''}></td><td>H${r.channel}</td><td><input type="number" min="1" max="100" step="0.001" data-field="frequency_hz" value="${esc(r.frequency_hz)}"></td><td><input type="number" min="5" max="50" step="0.1" data-field="duty" value="${esc((r.duty||0)*100)}"></td><td>${[0,1,2].map(k=>`<input type="number" step="0.01" data-pos="${k}" value="${esc(r.position_m?.[k]??'')}" placeholder="未知">`).join(' / ')}</td><td><button data-identify="${r.channel}">闪 5 秒</button></td></tr>`).join('');
root.querySelectorAll('[data-row]').forEach(row=>row.oninput=()=>{const p=plan[Number(row.dataset.row)];
row.querySelectorAll('[data-field]').forEach(e=>p[e.dataset.field]=e.type==='checkbox'?e.checked:e.dataset.field==='duty'?Number(e.value)/100:Number(e.value));
row.querySelectorAll('[data-pos]').forEach(e=>{p.position_m=p.position_m||[null,null,null];
p.position_m[Number(e.dataset.pos)]=e.value===''?null:Number(e.value);
});
dirty=true;display();
});
root.querySelectorAll('[data-identify]').forEach(b=>b.onclick=()=>command('identify',{channel:Number(b.dataset.identify)}));
}
 async function command(action,extra={}){try{await api('/gcs/api/beacon/command',{action,...extra,...(action==='off'?{}:{channels:plan,decoder,target:{url:root.querySelector('#url').value}})});
notify('信标操作已完成');
await refresh();
}catch(e){notify(e.message,true);
}}
 bind(root,'connect',async()=>{await api('/gcs/api/beacon/connect',{url:root.querySelector('#url').value});
await refresh();
notify('信标连接请求已完成');
});
bind(root,'layout',async()=>{await api('/gcs/api/pool-test/apply',{wall_offset_m:Number(root.querySelector('#wall').value)/100});
dirty=false;
await refresh();
notify('六灯草案已载入，尚未开灯');
});
bind(root,'save',async()=>{if(!layout)throw Error('尚未读取场地配置');
await api('/gcs/api/layout/save',{layout,channels:plan});
await api('/gcs/api/beacon/save',{channels:plan,decoder});
dirty=false;
notify('灯位与信标草案已保存');
});
bind(root,'run',()=>command('run',{continuous:true,lease_ms:3600000}));
bind(root,'off',()=>command('off'));
 async function sampleAction(action){if(!sample)throw Error('尚未取得采样状态');
if(action==='start'){const reasons=sampleReasons(store.state,sample,pool);
if(reasons.length)throw Error(reasons.join('；'));
}if(action==='start_lights' && dirty){
await api('/gcs/api/beacon/save',{channels:plan,decoder});
dirty=false;
}if(action==='release'){if(!sampleArchived(sample))throw Error('须先手动取回并校验当前会话');
if(!confirm('确认释放主板内存中已取回的本轮记录？'))throw Error('已取消释放');
}const result=await api('/gcs/api/pool-sample',{action,device_id:sample.device_id,boot_id:sample.boot_id,session_id:sample.session_id,beacon_device_id:sample.beacon?.device_id,confirm_release:action==='release'});
await refresh();
if(action==='clear_empty')notify('本轮已清空，可以重新采样');
else notify(action==='start_lights'&&result.state==='countdown'?'灯光已确认，主板已倒计时，可以入水':'采样操作请求已完成');
}
 bind(root,'sample-lights',async()=>{
if(starting)return;
starting=true;
display();
try{await sampleAction('start_lights');}finally{starting=false;display();}
});
 bind(root,'clear-empty',async()=>{
clearing=true;
display();
try{await sampleAction('clear_empty');}finally{clearing=false;display();}
});
 for(const [id,action] of [['sample-start','start'],['sample-sensors','start_sensors'],['probe','probe'],['cancel','cancel'],['export','export'],['release','release']])bind(root,id,()=>sampleAction(action));
 for(const [id,action] of [['dark','dark'],['flat','flat'],['cal-save','save']])bind(root,id,async()=>{await api('/api/station/board',{kind:'eye',action,eye:Number(root.querySelector('#eye').value),confirm_setup:confirm('已按所选动作准备好遮光或均匀光，并保持眼板不动？')});
notify('眼标定请求已完成，请核对读回');
});
 function display(){if(!active)return;
const eyeSelect=root.querySelector('#eye');
if(eyeSelect&&pool?.eyes?.length===2){const selected=eyeSelect.value;eyeSelect.innerHTML=pool.eyes.map((e,i)=>`<option value="${i}">${esc(e.label)} · eye${i} / ${i?'0x45':'0x44'}</option>`).join('');eyeSelect.value=selected;}

root.querySelector('#sample-led-legend').textContent=sample?.sample_led_policy_version>=3?'状态灯常亮：黄＝准备；绿＝开始记录/记录中；紫＝异常但仍记录；白＝完成；红＝失败；蓝＝待机/取消。以黄转绿对齐录制起点（起始即异常时转紫）。':'当前主板尚未确认常亮灯语；升级至 1.1.2 后启用。';
const b=sample?.beacon||{},read=b.readback||{};
const lights=plan.filter(lamp=>lamp.enabled);
const exporting=sample?.job?.state==='running';
const available=sample?.available&&sample.capture_schema>=2&&sample.state==='idle'&&!exporting;
const counts=[sample?.imu_count,sample?.eye0_count,sample?.eye1_count];
if(sample?.capture_schema>=2)counts.push(sample.depth_count);
const canClear=sample?.available&&!exporting&&['countdown','complete','failed','cancelled'].includes(sample.state)&&counts.every(n=>n===0);
root.querySelector('#clear-empty').disabled=starting||clearing||!canClear;
root.querySelector('#sample-lights').disabled=starting||clearing||!available||!b.connected||read.mode!=='off'||read.timing_fault!==false||!lights.length;
const lampsText=lights.map(lamp=>`H${lamp.channel} · ${lamp.frequency_hz} Hz · ${Math.round(lamp.duty*100)}%`).join('　');
const countdown=sample?.lighting&&sample.state==='countdown';
root.querySelector('#lit-ready').textContent=clearing?'正在清空本轮':countdown?`信标已开 · ${Math.ceil(sample.remaining_ms/1000)} 秒后开始记录，可以入水`:
starting?'正在开灯并等待主板回执':!sample?.available?'等待主板连接':
exporting?`${sample.job.stage_label||'下载原始数据'}${sample.job.stage==='download'?` ${sample.job.progress}% · ${sample.job.download_kib_s??0} KiB/s`:''}`:
canClear?'本轮没有采样，可直接清空':
sample.state!=='idle'?'等待本轮结束或释放记录':
!b.connected?'等待 R8 信标连接':read.mode!=='off'?'请先结束当前独立灯光':
lights.length?lampsText:'请启用要参与采样的信标';
root.querySelector('#beacon-status').textContent=`R8 ${b.connected?'在线':'未确认在线'} · ${b.device_id||'—'} · 模式 ${read.mode||'未知'} · 租约 ${read.lease_remaining_ms??'—'} ms`;
const reasons=sampleReasons(store.state,sample,pool);
root.querySelector('#reasons').innerHTML=reasons.length?reasons.map(x=>`<div class="bad">✕ ${esc(x)}</div>`).join(''):'<span class="good">✓ 联动采样前置条件已确认</span>';
root.querySelector('#sample-sensors').disabled=!(sample?.available && sample.capture_schema>=2 && sample.state==='idle');
root.querySelector('#sample-status').textContent=`${sample?.state||'未知'} · 剩余 ${sample?.remaining_ms??'—'} ms · IMU ${sample?.imu_count??'—'} / 深度 ${sample?.depth_count??'—'} / eye0 ${sample?.eye0_count??'—'} / eye1 ${sample?.eye1_count??'—'}`;
const job=sample?.job||{};
root.querySelector('#sample-job').textContent=exporting?`${job.stage_label||'下载原始数据'}${job.stage==='download'?` · ${job.progress}% · ${job.download_kib_s??0} KiB/s`:''}`:
job.state==='done'?`原始数据已校验 · ${job.file}${job.transfer?`\n总耗时 ${job.transfer.elapsed_seconds} 秒`:''}${job.diagnostic_reason?`\n诊断记录：${job.diagnostic_reason}`:''}${job.log_status?`\n${job.log_status}`:''}`:
job.reason||'尚未取回本轮记录';
root.querySelector('#eyes').innerHTML=(pool?.eyes||[]).map((e,i)=>`<article><h3>${esc(e.label)} ${esc(e.address)} · ${e.online===true?'硬件在线':e.online===false?'硬件离线':'硬件状态未知'} · ${e.fresh?'解调数据有效':'解调数据未就绪'}</h3><p>采样率 ${esc(e.frame_hz??'—')} Hz${e.sample_rate_low===true?' · 低于最高载频的 3 倍':e.sample_rate_low===false?' · 满足 3 倍载频检查':' · 采样率检查未知'} · 四象限 ${esc(store.state.eyes?.items?.[i]?.volts?.join(' / ')||'—')}</p><div class="scroll"><table><tr><th>信标</th><th>幅值 mV</th><th>SNR</th><th>状态</th></tr>${(e.rows||[]).map(r=>`<tr><td>${esc(r.label)}</td><td>${esc(r.amplitude_abcd_mv?.join(' / ')||'—')}</td><td>${esc(r.snr??'—')}</td><td>${r.detected?'已检出':esc(r.reason||'未检出')}</td></tr>`).join('')}</table></div></article>`).join('')||'等待双眼数据';
}
 async function refresh(){const [b,p,s,w]=await Promise.all([api('/gcs/api/beacon'),api('/gcs/api/pool-test'),api('/gcs/api/pool-sample'),api('/gcs/api/workspace')]);
if(!active)return;
beacon=b;
pool=p;
sample=s;
store.poolSample=s;
store.poolSampleAt=Date.now();
layout=w.layout;
if(!dirty){plan=structuredClone(b.plan||[]);
decoder=b.station?.draft?.decoder||decoder;
drawLamps();
}display();
}
 const unsub=subscribe(display);
let timer=setInterval(()=>refresh().catch(e=>{if(!active)return;root.querySelector('#sample-sensors').disabled=true;
root.querySelector('#sample-status').textContent='状态读取失败：'+e.message;
}),2000);
root._dispose=()=>{active=false;
clearInterval(timer);
unsub();
disposeDepth();
};
try{await refresh();
}catch(e){if(active)root.querySelector('#sample-sensors').disabled=!(sample?.available && sample.capture_schema>=2 && sample.state==='idle');
root.querySelector('#sample-status').textContent='状态读取失败：'+e.message;
}
}

