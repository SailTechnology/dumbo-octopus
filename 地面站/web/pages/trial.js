import {api,bind} from '../api.js';
import {store,subscribe,fresh} from '../store.js';
import {waterAmplitude,wrists,protocol,clearance} from '../water-review.js';
import {mountWaterReview} from '../components/water-review.js';
import {downloadBoardLog} from './logs.js';

const modes={15:'定深锁航',10:'悬停抗扰',11:'前进',12:'组合辨识',13:'辨识后锁航',14:'零差动'};
const stages={idle:'待机',waiting_placement:'放置倒计时',running:'运行中',centering:'回中保持',
  complete:'已完成',cancelled:'已取消',failed:'已停止'};
const failures={water_pressure:'压力采样不足或档位变化',depth_invalid_after_placement:'起拍时深度无效',
  depth_invalid:'深度数据无效',imu_invalid:'IMU 无效',imu_recording:'IMU 采集中',yaw_probe_imu:'IMU 超时或陀螺超量程',
  current_not_ready:'电流采样未就绪或超限',servo_uart_busy:'舵机引脚被串口占用',yaw_probe_power:'电源或保护异常',
  water_sensor:'姿态或深度失效',water_heave:'升沉速度异常',water_pitch:'俯仰超限',water_tilt:'旧版倾角超限',water_depth:'深度误差超限',
  water_yaw_lost:'纠偏无有效响应',water_course:'航向误差超限',water_clearance:'鳍腕行程越界',
  water_session:'控制会话异常',water_timing:'控制周期超时',water_output_busy:'输出被占用或保护未就绪',
  water_config_changed:'安装参数发生变化',motion_start_rejected:'起拍被拒绝',motion_driver_error:'PWM 驱动写入失败'};
const number=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'--';
const fields={
  wait_s:['放置 / s',1,60,1,20],run_s:['运行 / s',3,120,1,60],weight_mn:['净重 / mN',20,150,1,70],
  min_hz:['下限 / Hz',.8,1.5,.01,.8],start_hz:['起拍 / Hz',.8,1.5,.01,1],max_hz:['上限 / Hz',.8,1.5,.01,1.5],
  a_deg:['A 半幅 / °',25,45,.01,33.75],b_deg:['B 半幅 / °',20,40,.01,40],forward_pct:['推进比例 / %',1,100,1,100],
  depth_kp:['深度 Kp',.001,3,.001,.68],depth_ki:['深度 Ki',0,1,.001,.13],depth_kd:['深度 Kd',0,4,.001,.95],
  yaw_kp:['航向 Kp',.0001,.2,.0001,.054],yaw_kd:['航向 Kd',0,.15,.0001,.0233],yaw_pct:['差动上限 / %',1,100,1,100],
};
const inputs=Object.entries(fields).map(([key,[name,min,max,step]])=>
  `<label>${name}<input id="${key}" type="number" required min="${min}" max="${max}" step="${step}"></label>`);
const segment=(key,values,labels)=>`<div class="trial-switch">${values.map((v,i)=>
  `<label><input type="radio" name="${key}" value="${v}" ${i?'':'checked'}><span>${labels[v]}</span></label>`).join('')}</div>`;
const metrics=[['depth','深度 / m'],['yaw','航向 / °'],['hz','拍频 / Hz'],['elapsed','运行 / s']];
const activeStages=['waiting_placement','running','centering'];

export function mount(root){
  root.className='trial';
  root.innerHTML=`<div class="trial-title"><h1>池试控制</h1><span id="device-info"></span><button id="trial-zero">水面归零</button></div>
    <div class="trial-columns">
    <section><div class="trial-heading"><h2>下轮任务</h2><button id="defaults">恢复默认</button></div>
    <div id="trial-fields">
      ${segment('kind',[15,10,11],modes)}
      ${segment('wrist',[2,1],wrists)}
      <div class="trial-inputs">${inputs.slice(0,6).join('')}</div>
      <details id="tune"><summary>鳍幅与控制增益</summary><div class="trial-inputs">${inputs.slice(6).join('')}</div></details>
    </div>
    <div class="trial-foot" id="plan"></div><div class="trial-foot">断网后主板继续运行至到时</div>
    <button id="trial-start" class="primary" disabled>开始试验</button>
    <div id="command-status" role="status"></div></section>
    <section><div class="trial-heading"><h2>主板实况</h2><strong id="stage"></strong></div>
      <div id="running-task"></div><div id="fault" class="bad" role="alert"></div>
      <div class="trial-metrics">${metrics.map(([k,label])=>`<div>${label}<output id="live-${k}">--</output></div>`).join('')}</div>
      <div class="trial-heading"><h2>舵机输出</h2><strong id="pwm-state"></strong></div>
      <table><thead><tr><th>通道</th><th>PWM 指令 / µs</th><th>电流 / A</th><th>母线 / V</th></tr></thead>
      <tbody>${['B1','A1','中位','B2','A2'].map((label,i)=>`<tr><td>S${i} · ${label}</td><td id="pulse-${i}"></td><td id="amp-${i}"></td><td id="volt-${i}"></td></tr>`).join('')}</tbody></table>
      <div id="last-reason"></div></section>
    </div>
    <section id="results"><div class="trial-actions"><h2>试验数据</h2>
      <button id="board-export">下载板载日志</button><button id="crash-export">导出故障诊断</button></div>
      <div id="transfer" hidden><progress id="transfer-bar" aria-label="日志下载进度"></progress> <span role="status" id="transfer-status"></span></div>
      <div id="reset-info" role="status"></div></section>`;
  const el=id=>root.querySelector('#'+id);
  const start=el('trial-start');
  let kind=15,wrist=2,busy=false,epoch=0,boardKey='',readKey='',last=null,readIndex=0;
  let acceptedFrom=null,reportedStage='';
  const inform=(text,error=false)=>{
    el('command-status').textContent=text;
    el('command-status').classList.toggle('bad',error);
  };
  const key=()=>`r66.task.v1.${kind}.${wrist}`;
  const values=()=>Object.fromEntries(Object.keys(fields).map(k=>[k,el(k).valueAsNumber]));
  function plan(){
    const v=values();
    el('plan').textContent=`${wrists[wrist]} · A ${number(v.a_deg)}° / B ${number(v.b_deg)}°`+
      (wrist===2?' · 侵入预算 0.68 mm':'')+(kind===11&&v.b_deg!==40?' · 模型外推':'');
  }
  function load(reset=false){
    kind=Number(root.querySelector('[name=kind]:checked').value);
    wrist=Number(root.querySelector('[name=wrist]:checked').value);
    const max=waterAmplitude(wrist,kind);
    el('a_deg').max=max;el('a_deg').min=kind===11?25:30;
    el('b_deg').readOnly=kind!==11;
    el('forward_pct').parentElement.hidden=kind!==11;
    for(const k of ['yaw_kp','yaw_kd','yaw_pct'])el(k).parentElement.hidden=kind!==15;
    const base={a_deg:max,run_s:{15:60,10:16,11:8}[kind]};
    let saved;
    try{if(reset)localStorage.removeItem(key());else saved=JSON.parse(localStorage.getItem(key()));}catch{}
    for(const [k,def] of Object.entries(fields))el(k).value=Number.isFinite(saved?.[k])?saved[k]:base[k]??def[4];
    if(kind!==11)el('b_deg').value=40;
    plan();
  }
  load();
  el('defaults').onclick=()=>load(true);
  el('trial-fields').oninput=e=>{
    if(e.target.type==='radio'){load();return;}
    plan();
    if(Object.keys(fields).every(k=>el(k).validity.valid)){
      try{localStorage.setItem(key(),JSON.stringify(values()));}catch{}
    }
  };
  function status(){
    const s=store.state,m=s.motion||{},stage=m.pool_trial_state||'idle';
    const live=fresh()&&m.fresh===true&&m.device_id&&m.device_id===s.link.device_id&&
      [m.boot_id,m.parameter_revision,m.session_id].every(Number.isInteger);
    const on=live&&m.pwm_enabled===true;
    const state=live?stage:'offline';
    const lock=live&&(s.protection?.latched||s.mode==='locked');
    const problem=m.servo_reason||m.pool_trial_reason||m.reason;
    el('device-info').textContent=live?`${s.link.version||''} · 启动 ${m.boot_id} · 会话 ${m.session_id}`:'未收到实时遥测';
    el('stage').textContent=!live?'离线':lock?'保护锁定':state==='waiting_placement'?
      '放置倒计时 '+number(m.pool_trial_wait_remaining_ms/1000,1)+' s':stages[state]||state;
    el('stage').className=lock||state==='failed'?'bad':live?'good':'';
    el('fault').textContent=lock?'保护锁定：'+(s.protection?.reason||problem):
      state==='failed'?(failures[problem]||'试验中止')+' · '+problem:
      state==='running'&&!on?'任务运行中，未确认 PWM 输出':
      live&&m.depth_sensor_zeroed===false?'压力计未归零':live&&on&&!activeStages.includes(stage)?'其他动作正在占用 PWM':'';
    el('pwm-state').textContent=!live||typeof m.pwm_enabled!=='boolean'?'输出未知':on?'PWM 已启用':'PWM 已停';
    el('pwm-state').className=on?'good':'';
    el('last-reason').textContent=live?'板端状态：'+(problem||'--')+(m.active&&m.saturated?' · 输出限幅':''):'';
    el('live-depth').value=number(live&&m.depth_sensor_valid?m.depth_sensor_m:null,3);
    el('live-yaw').value=number(live&&m.pose_valid?m.body_rpy_deg?.[2]:null,1);
    el('live-hz').value=number(on&&m.active?m.current_frequency_hz:null);
    el('live-elapsed').value=number(live&&m.active?m.elapsed_ms/1000:null,1);
    for(let i=0;i<5;i++){
      const c=s.channels?.[i];
      el('pulse-'+i).textContent=on&&m.pulse_us?.[i]>0?number(m.pulse_us[i],0):'--';
      el('amp-'+i).textContent=number(live&&c?.valid?c.current_a:null,3);
      el('volt-'+i).textContent=number(live&&c?.valid?c.bus_v:null);
    }
    if(live){
      const id=m.device_id+':'+m.boot_id;
      if(boardKey&&boardKey!==id){
        ++epoch;++readIndex;last=null;acceptedFrom=null;reportedStage='';
        inform('主板重启或已更换，原任务未重发',true);
      }
      boardKey=id;
      if(acceptedFrom!==m.parameter_revision||activeStages.includes(stage))acceptedFrom=null;
      if(activeStages.includes(reportedStage)&&!activeStages.includes(stage)&&!busy){
        if(stage==='complete')inform('本轮结束，PWM 已停');
        else if(stage==='cancelled')inform('本轮已取消');
        else if(stage==='failed')inform('本轮异常停止',true);
      }
      reportedStage=stage;
      const stamp=id+':'+m.parameter_revision+':'+stage;
      // The POST owns its readback until it finishes. A simultaneous SSE
      // stage change must not invalidate that request or resend the task.
      if(!busy&&stamp!==readKey){readKey=stamp;void readTask();}
    }else readKey='';
    start.disabled=!!(busy||!live||acceptedFrom!==null||activeStages.includes(stage)||on||m.active||lock);
    el('trial-zero').disabled=start.disabled;
    const w=last?.water;
    el('running-task').textContent=!live?'':last&&last.water_task_version!==1?'旧固件 · 需升级至 1.3.0':
      w&&w.id===m.pool_trial_id&&w.wrist===(m.water_progress||m.water)?.wrist?
        `${wrists[w.wrist]} · ${modes[w.id]} · ${w.weight_mn} mN`+(w.task?
          ` · ${w.task.run_s} s · ${number(w.task.min_hz)}–${number(w.task.max_hz)} Hz · A ${number(w.task.a_deg)}° / B ${number(w.task.b_deg)}°`:''):'';
  }
  async function readTask(){
    const token=++readIndex;
    try{
      const b=await api('/gcs/api/trial');
      if(token!==readIndex||!root.isConnected||b.device_id+':'+b.boot_id!==boardKey)return;
      last=b;status();return b;
    }catch{return null;}
  }
  function stop(){
    ++epoch;inform('已请求全停，等待主板状态');
  }
  window.addEventListener('trial-stop',stop);
  start.onclick=async()=>{
    if(start.disabled)return;
    for(const k of Object.keys(fields)){
      if(!el(k).validity.valid){
        if(el('tune').contains(el(k)))el('tune').open=true;
        el(k).reportValidity();return;
      }
    }
    const {weight_mn,...water_task}=values();
    if(water_task.start_hz<water_task.min_hz||water_task.start_hz>water_task.max_hz)
      return inform('起拍频率需在上下限之间',true);
    const m=store.state.motion;
    const body={action:'pool_trial_start',trial_id:kind,wrist,weight_mn,water_task,
      device_id:m.device_id,boot_id:m.boot_id,prior_session:m.session_id,parameter_revision:m.parameter_revision,
      confirm_water:protocol,clearance_sha256:clearance};
    const n=++epoch;
    ++readIndex;busy=true;status();inform('正在下发任务');
    try{
      const result=await api('/gcs/api/motion',body);
      if(n!==epoch)return;
      if(!result.accepted)throw Error('启动未确认，请检查主板状态');
      acceptedFrom=body.parameter_revision;
      inform('已受理，等待读回');
      const b=await readTask();
      if(n!==epoch)return;
      const w=b?.water;
      const match=b?.water_task_version===1&&Number.isInteger(b.parameter_revision)&&
        b.parameter_revision!==body.parameter_revision&&w?.wrist===body.wrist&&w.id===body.trial_id&&w.weight_mn===weight_mn&&
        Object.keys(water_task).every(k=>Math.abs(w.task?.[k]-water_task[k])<.00001);
      if(b?.pool_trial_state==='failed')inform('起拍失败：'+b.pool_trial_reason,true);
      else if(match&&activeStages.includes(b.pool_trial_state))inform('主板已核对本轮参数');
      else inform('命令已受理，参数回读未确认，未重发',true);
    }catch(e){if(n===epoch)inform(e.message,true);}
    finally{busy=false;status();}
  };
  bind(root,'trial-zero',async()=>{
    const {device_id,boot_id}=store.state.motion;
    busy=true;status();
    try{
      const result=await api('/gcs/api/depth',{action:'zero',device_id,boot_id});
      if(result.device_id!==device_id||result.boot_id!==boot_id||!result.zeroed)throw Error('归零未确认');
      inform('水面归零已确认');
    }finally{busy=false;status();}
  });
  bind(root,'board-export',()=>downloadBoardLog(root));
  bind(root,'crash-export',async()=>{
    const d=await api('/gcs/api/board/diagnostics?crash=1');
    const c=d.crash;
    el('reset-info').textContent='复位：'+(d.reset_reason_name??d.reset_reason??'未知')+' · '+
      (c?.available?'异常 PC 0x'+Number(c.pc).toString(16):c?.reason||'无保留异常记录');
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(d,null,2)],{type:'application/json'}));
    a.download='diagnosis-'+d.device_id+'-'+d.boot_id+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500);
  });
  mountWaterReview(el('results'),modes);
  const unsub=subscribe(status),timer=setInterval(status,500);
  root._dispose=()=>{++epoch;++readIndex;unsub();clearInterval(timer);window.removeEventListener('trial-stop',stop);};
  status();
}
