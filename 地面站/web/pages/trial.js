import {api,bind} from '../api.js';
import {store,subscribe,fresh} from '../store.js';
import {fields,schema,checkPackage,matchesTask} from '../water-package.js';
import {waterAmplitude,wrists,protocol,taskProof,coordMap,maneuverId,maneuverTrial} from '../water-review.js';
import {mountWaterReview} from '../components/water-review.js';
import {downloadBoardLog} from './logs.js';

const modes={15:'定深锁航',10:'悬停抗扰',11:'前进',16:'协同控制',12:'组合辨识',13:'辨识后锁航',14:'零差动'};
const stages={idle:'待机',waiting_placement:'放置倒计时',running:'运行中',centering:'回中保持',
  complete:'已完成',cancelled:'已取消',failed:'试验失败'};
const failures={water_imu:'陀螺持续超量程或失效',water_pressure:'压力采样不足或档位变化',depth_invalid_after_placement:'起拍时深度无效',
  depth_invalid:'深度数据无效',imu_invalid:'IMU 无效',imu_recording:'IMU 采集中',yaw_probe_imu:'IMU 超时或陀螺超量程',
  current_not_ready:'电流采样未就绪或超限',servo_uart_busy:'舵机引脚被串口占用',yaw_probe_power:'电源或保护异常',
  water_sensor:'姿态或深度失效',water_heave:'升沉速度异常',water_pitch:'俯仰超限',water_tilt:'旧版倾角超限',water_depth:'深度误差超限',
  water_yaw_lost:'纠偏无有效响应',water_course:'航向误差超限',water_clearance:'鳍腕行程越界',
  water_allocator:'协同分配或模型输出无效',water_session:'控制会话异常',water_timing:'控制周期超时',water_output_busy:'输出被占用或保护未就绪',
  water_config_changed:'安装参数发生变化',motion_start_rejected:'起拍被拒绝',motion_driver_error:'PWM 驱动写入失败'};
const number=(x,n=2)=>Number.isFinite(x)?x.toFixed(n):'--';
const inputs=Object.entries(fields).map(([key,[name,min,max,step]])=>
  `<label>${name}<input id="${key}" type="number" required min="${min}" max="${max}" step="${step}"></label>`);
const segment=(key,values,labels)=>`<div class="trial-switch">${values.map((v,i)=>
  `<label><input type="radio" name="${key}" value="${v}" ${i?'':'checked'}><span>${labels[v]}</span></label>`).join('')}</div>`;
const metrics=[['depth','深度 / m'],['yaw','航向 / °'],['hz','拍频 / Hz'],['elapsed','运行 / s']];
const activeStages=['waiting_placement','running','centering'];
const liveMotion=m=>fresh()&&m.fresh===true&&m.device_id&&
  [m.boot_id,m.parameter_revision,m.session_id].every(Number.isInteger);
const sameContext=(b,m)=>['device_id','boot_id','session_id','parameter_revision'].every(k=>b[k]===m[k]);
const maneuverCapable=(b,id)=>b?.water_maneuver===maneuverId && b.water_task_version===3 &&
  b.water_task_sha256===taskProof && (id!==16||b.water_allocator===coordMap);
const idleReadback=b=>['idle','complete','cancelled','failed'].includes(b?.pool_trial_state);
const currentPlan=(p,b)=>p?.parameter_revision===b.parameter_revision && p.prior_session===b.session_id;

export function mount(root){
  root.className='trial';
  root.innerHTML=`<div class="trial-title"><h1>池试控制</h1><span id="device-info"></span><button id="trial-zero">水面归零</button></div>
    <div class="trial-columns">
    <section><div class="trial-heading"><h2>下轮任务</h2><div class="trial-actions"><button id="import-task">导入</button><button id="export-task">导出</button><button id="defaults">重置</button></div></div>
    <input type="file" id="package-file" hidden accept=".json,application/json">
    <div id="trial-fields">
      ${segment('kind',[15,10,11,16],modes)}
      ${segment('wrist',[2,1],wrists)}
      <div class="trial-inputs">${inputs.slice(0,2).join('')}
        <label class="trial-log"><input type="checkbox" id="log_enabled" checked>运动日志</label>
        <label>实物配重 / g<input id="ballast_g" type="number" min="0" max="5000" step="1" placeholder="未记录"></label>
        ${inputs[2]}${inputs[4]}</div>
      <div class="trial-actions" id="maneuver-row">
        <div class="trial-actions trial-log"><input type="checkbox" id="maneuver" autocomplete="off" aria-describedby="maneuver-status">
          <label for="maneuver"><strong>机动优先（试验）</strong></label></div>
        <small id="maneuver-status" role="status"></small>
      </div>
      <details id="tune"><summary>拍频范围、鳍幅与增益</summary><div class="trial-inputs">${inputs[3]}${inputs[5]}${inputs.slice(6).join('')}</div></details>
    </div>
    <div class="trial-foot" id="plan"></div>
    <div class="trial-commands"><button id="trial-upload" disabled>上传主板</button>
      <button id="trial-start" class="primary" disabled>开始试验</button></div>
    <div id="command-status" role="status"></div></section>
    <section><div class="trial-heading"><h2>主板实况</h2><strong id="stage"></strong></div>
      <div id="running-task"></div><div id="fault" class="bad" role="alert"></div>
      <div class="trial-metrics">${metrics.map(([k,label])=>`<div>${label}<output id="live-${k}">--</output></div>`).join('')}</div>
      <div class="trial-heading"><h2>舵机输出</h2><strong id="pwm-state"></strong></div>
      <table><thead><tr><th>通道</th><th>PWM 指令 / µs</th><th>电流 / A</th><th>母线 / V</th></tr></thead>
      <tbody>${['B1','A1','中位','B2','A2'].map((label,i)=>`<tr><td>S${i} · ${label}</td><td id="pulse-${i}"></td><td id="amp-${i}"></td><td id="volt-${i}"></td></tr>`).join('')}</tbody></table>
      </section>
    </div>
    <section id="results"><div class="trial-actions"><h2>试验数据</h2>
      <button id="board-export">下载板载日志</button><button id="crash-export">导出故障诊断</button></div>
      <div id="transfer" hidden><progress id="transfer-bar" aria-label="日志下载进度"></progress> <span role="status" id="transfer-status"></span></div>
      <div id="reset-info" role="status"></div></section>`;
  const el=id=>root.querySelector('#'+id);
  const start=el('trial-start'),upload=el('trial-upload'),maneuver=el('maneuver');
  let staged=null,pendingManeuver=null;
  let kind=15,wrist=2,busy=false,epoch=0,boardKey='',readKey='',last=null,readIndex=0;
  let acceptedFrom=null,reportedStage='',nextRead=0;
  const inform=(text,error=false)=>{
    el('command-status').textContent=text;
    el('command-status').classList.toggle('bad',error);
  };
  const key=()=>`r66.task.v3.${kind}.${wrist}`;
  const values=()=>Object.fromEntries(Object.keys(fields).map(k=>[k,el(k).valueAsNumber]));
  function draft(){
    const {weight_mn,...water_task}=values();
    water_task.log_enabled=el('log_enabled').checked;
    water_task.ballast_g=el('ballast_g').value===''?null:el('ballast_g').valueAsNumber;
    if(maneuver.checked)water_task.maneuver=true;
    return checkPackage({schema,trial_id:kind,wrist,weight_mn,water_task});
  }
  function plan(){
    const v=values();
    if(kind===16){
      el('b_deg').readOnly=v.forward_pct===0;
      if(v.forward_pct===0)el('b_deg').value=v.b_deg=40;
      el('plan').textContent=`${wrists[wrist]} · 定深锁航 · 推进 ${v.forward_pct}% · A ≤ ${v.a_deg}° / B ≤ ${v.b_deg}° · 模型外推`;
      return;
    }
    const low=maneuver.checked?30:kind===15&&wrist===2?Math.min(v.a_deg,46-3.75*v.yaw_pct/100):v.a_deg;
    const a=low<v.a_deg?number(low)+' 至 '+number(v.a_deg):number(v.a_deg);
    el('plan').textContent=`${wrists[wrist]} · A ${a}° / B ${number(v.b_deg)}° · 在线配平`+
      (wrist===2&&kind!==11?' · W4 净空目标 10 mm':'')+(kind===11&&v.b_deg!==40?' · 模型外推':'');
  }
  function load(reset=false){
    kind=Number(root.querySelector('[name=kind]:checked').value);
    wrist=Number(root.querySelector('[name=wrist]:checked').value);
    el('maneuver-row').hidden=!maneuverTrial(kind);
    maneuver.checked=false;
    const max=waterAmplitude(wrist,kind,true);
    el('a_deg').max=max;el('a_deg').min=kind===11?25:30;
    el('b_deg').min=kind===16?30:20;
    el('b_deg').readOnly=kind!==11&&kind!==16;
    el('forward_pct').min=kind===16?0:1;
    el('forward_pct').parentElement.hidden=kind!==11&&kind!==16;
    for(const k of ['yaw_kp','yaw_kd','yaw_pct'])el(k).parentElement.hidden=kind!==15&&kind!==16;
    const base={a_deg:max,run_s:{15:60,10:16,11:8,16:8}[kind],forward_pct:kind===16?0:100};
    let saved;
    try{if(reset)localStorage.removeItem(key());else saved=JSON.parse(localStorage.getItem(key()));}catch{}
    for(const [k,def] of Object.entries(fields))el(k).value=Number.isFinite(saved?.[k])?saved[k]:base[k]??def[4];
    if(kind!==11&&kind!==16)el('b_deg').value=40;
    plan();
  }
  load();
  function changed(){
    ++epoch;
    if(staged || busy)inform('草稿已变更，需重新上传');
    staged=null;
    status();
  }
  el('defaults').onclick=()=>{
    el('log_enabled').checked=true;el('ballast_g').value='';
    load(true);changed();inform('已恢复本项目默认值');
  };
  el('trial-fields').oninput=e=>{
    changed();
    if(e.target.type==='radio'){load();status();return;}
    plan();
    if(e.target===maneuver)return;
    if(Object.keys(fields).every(k=>el(k).validity.valid)){
      try{localStorage.setItem(key(),JSON.stringify(values()));}catch{}
    }
  };
  el('import-task').onclick=()=>el('package-file').click();
  el('package-file').onchange=async e=>{
    const file=e.target.files[0];e.target.value='';
    if(!file)return;
    try{
      if(file.size>16384)throw Error('任务文件超过 16 KB');
      const pkg=checkPackage(JSON.parse(await file.text()));
      root.querySelector('[name=kind][value="'+pkg.trial_id+'"]').checked=true;
      root.querySelector('[name=wrist][value="'+pkg.wrist+'"]').checked=true;
      load();
      const t=pkg.water_task;
      for(const k of Object.keys(fields))el(k).value=k==='weight_mn'?pkg.weight_mn:t[k];
      el('log_enabled').checked=t.log_enabled;el('ballast_g').value=t.ballast_g??'';
      maneuver.checked=t.maneuver===true;
      plan();changed();inform('已导入草稿 · 未上传');
    }catch(error){inform(error.message,true);}
  };
  el('export-task').onclick=()=>{
    try{
      const a=document.createElement('a');
      a.href=URL.createObjectURL(new Blob([JSON.stringify(draft(),null,2)],{type:'application/json'}));
      a.download='R66-'+kind+'-W'+wrist+'-'+el('run_s').value+'s'+(maneuver.checked?'-maneuver':'')+'.json';
      a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500);
    }catch(e){inform(e.message,true);}
  };
  function available(m){
    const s=store.state;
    return liveMotion(m)&&acceptedFrom===null&&!activeStages.includes(m.pool_trial_state)&&
      m.pwm_enabled!==true&&!m.active&&!s.protection?.latched&&s.mode!=='locked';
  }
  function maneuverReady(b,m){
    // Compact telemetry may omit capabilities. Only the full trial readback can grant them.
    return maneuverTrial(kind)&&maneuverCapable(b,kind)&&sameContext(b,m)&&
      (m.water_maneuver===undefined||m.water_maneuver===maneuverId);
  }
  function status(){
    const s=store.state,m=s.motion||{},stage=m.pool_trial_state||'idle';
    const live=liveMotion(m);
    const on=live&&m.pwm_enabled===true;
    const state=live?stage:'offline';
    const due=state==='running' && [m.pool_trial_reason,m.reason].includes('duration_reached_manual_stop');
    const lock=live&&(s.protection?.latched||s.mode==='locked');
    const problem=m.servo_reason||m.pool_trial_reason||m.reason;
    const stopFailed=live && m.pwm_enabled!==false && [m.servo_reason,m.pool_trial_reason,m.reason]
      .some(reason=>['pwm_stop_failed','water_stop_failed','yaw_probe_stop_failed'].includes(reason));
    el('device-info').textContent=live?`${s.link.version||''} · 启动 ${m.boot_id} · 会话 ${m.session_id}`:'未收到实时遥测';
    el('stage').textContent=!live?'离线':stopFailed?'停机未确认':lock?'保护锁定':state==='waiting_placement'?
      '放置倒计时 '+number(m.pool_trial_wait_remaining_ms/1000,1)+' s':due?'已达设定时长，等待人工急停':stages[state]||state;
    el('stage').className=stopFailed||lock||state==='failed'?'bad':live?'good':'';
    el('fault').textContent=stopFailed?'主板报告 PWM 关断失败':lock?'保护锁定：'+(s.protection?.reason||problem):
      state==='failed'?(failures[problem]||'试验中止')+' · '+problem:
      state==='running'&&!on?'任务运行中，未确认 PWM 输出':
      live&&m.depth_sensor_zeroed===false?'压力计未归零':live&&on&&!activeStages.includes(stage)?'其他动作正在占用 PWM':'';
    el('pwm-state').textContent=stopFailed?'PWM 关断未确认':!live||typeof m.pwm_enabled!=='boolean'?'输出未知':on?'PWM 已启用':'PWM 已停';
    el('pwm-state').className=stopFailed?'bad':on?'good':'';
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
        ++epoch;++readIndex;last=null;staged=null;acceptedFrom=null;reportedStage='';
        inform('主板重启或已更换，原任务未重发',true);
      }
      boardKey=id;
      if(acceptedFrom!==m.parameter_revision||activeStages.includes(stage))acceptedFrom=null;
      if(activeStages.includes(reportedStage)&&!activeStages.includes(stage)&&!busy){
        if(stopFailed)inform('急停未确认，请核实主板输出',true);
        else if(stage==='complete')inform('本轮已完成');
        else if(stage==='cancelled')inform('本轮已取消');
        else if(stage==='failed')inform('本轮异常停止',true);
      }
      reportedStage=stage;
      const stamp=id+':'+m.session_id+':'+m.parameter_revision+':'+stage;
      // The POST owns its readback until it finishes. A simultaneous SSE
      // stage change must not invalidate that request or resend the task.
      if(!busy&&stamp!==readKey&&Date.now()>=nextRead){readKey=stamp;void readTask();}
    }else{
      readKey='';last=null;
      if(pendingManeuver===epoch){
        ++epoch;++readIndex;inform('连接中断，机动任务未确认，未重发',true);
      }
      if(staged){staged=null;inform('连接中断，启动确认已失效',true);}
    }
    if(staged && (activeStages.includes(stage) || on || lock))staged=null;
    const blocked=busy||!available(m);
    // A task from another controller family cannot authorize a coordinated
    // upload. Wait for a fresh idle readback that advertises the allocator.
    const compatible=!!last && (kind!==16 || last.water_allocator===coordMap);
    const ready=live&&maneuverReady(last,m);
    maneuver.disabled=!maneuverTrial(kind)||(live&&!ready&&!maneuver.checked);
    el('maneuver-status').textContent=!live?'离线草稿':!ready?'未确认主板机动能力':
      maneuver.checked?'机动优先已选':'主板支持';
    el('maneuver-status').classList.toggle('bad',!!(live&&maneuver.checked&&!ready));
    if(staged?.pkg.water_task.maneuver && (!ready || !idleReadback(last) || last.water_plan?.plan_id!==staged.plan_id ||
        !currentPlan(last.water_plan,last)||!matchesTask(last.water_plan,staged.pkg))){
      staged=null;inform('机动任务确认已失效，请重新上传',true);
    }
    upload.disabled=blocked || !compatible || (maneuver.checked&&(!ready||!idleReadback(last)));
    start.disabled=upload.disabled || !staged;
    el('trial-zero').disabled=blocked;
    const w=last?.water;
    el('running-task').textContent=!live?'':kind===16&&!compatible?'未确认协同分配器':
      w&&w.id===m.pool_trial_id&&w.wrist===(m.water_progress||m.water)?.wrist?
        `${wrists[w.wrist]} · ${modes[w.id]} · ${w.weight_mn} mN`+(w.task?
          ` · ${w.task.run_s} s · ${w.task.log_enabled?'日志开':'日志关'} · 配重 ${w.task.ballast_g??'未记录'}${w.task.ballast_g==null?'':' g'}`+
          (w.task.maneuver===true?' · 机动优先（试验）':''):''):'';
  }
  async function readTask(){
    const token=++readIndex;
    try{
      const b=await api('/gcs/api/trial');
      if(token!==readIndex||!root.isConnected)return;
      if(b.boot_id!==store.state.motion.boot_id||b.device_id!==store.state.motion.device_id){
        last=null;readKey='';nextRead=Date.now()+500;return;
      }
      if(!activeStages.includes(b.pool_trial_state))acceptedFrom=null;
      last=b;status();return b;
    }catch{
      if(token===readIndex){last=null;nextRead=Date.now()+2000;readKey='';}
      return null;
    }
  }
  function stop(){
    ++epoch;staged=null;acceptedFrom=null;status();inform('已请求急停，等待主板状态');
  }
  window.addEventListener('trial-stop',stop);
  async function submit(launch){
    status();
    if((launch?start:upload).disabled)return;
    let pkg;
    try{pkg=draft();}catch(e){return inform(e.message,true);}
    if(launch&&!matchesTask(last.water_plan,pkg)){
      staged=null;status();return inform('草稿已变更，需重新上传',true);
    }
    const m=store.state.motion;
    const body={action:launch?'water_launch':'water_upload',trial_id:kind,wrist,weight_mn:pkg.weight_mn,water_task:pkg.water_task,
      device_id:m.device_id,boot_id:m.boot_id,prior_session:m.session_id,parameter_revision:m.parameter_revision,
      confirm_water:protocol,clearance_sha256:taskProof};
    if(launch)body.plan_id=staged.plan_id;
    const n=++epoch;
    if(pkg.water_task.maneuver)pendingManeuver=n;
    ++readIndex;busy=true;staged=null;status();inform(launch?'正在启动':'正在上传任务');
    try{
      let previousPlan;
      if(pkg.water_task.maneuver){
        const b=await readTask();
        if(n!==epoch)return;
        const current=store.state.motion||{};
        if(!available(current)||!maneuverReady(b,current)||!sameContext(b,m)||!idleReadback(b))
          throw Error('未确认当前主板机动能力或状态，未发送命令');
        const p=b.water_plan;
        previousPlan=p?.plan_id;
        if(launch&&(p?.plan_id!==body.plan_id||!currentPlan(p,b)||!matchesTask(p,pkg)))
          throw Error('机动任务回读已变化，请重新上传');
      }
      const result=await api('/gcs/api/motion',body);
      if(n!==epoch)return;
      if(!result.accepted)throw Error('命令未确认，请检查主板状态');
      if(launch)acceptedFrom=body.parameter_revision;
      const b=await readTask();
      if(n!==epoch)return;
      if(!b)throw Error('未取得主板任务回读');
      if(!launch){
        const p=b.water_plan;
        if(!p||!Number.isInteger(p.plan_id)||p.plan_id<=0||p.plan_id>0xffffffff)
          throw Error('板端没有返回任务编号，未启用启动');
        if(pkg.water_task.maneuver&&(!maneuverReady(b,m)||!idleReadback(b)||!currentPlan(p,b)||p.plan_id===previousPlan))
          throw Error('主板机动能力或任务上下文不一致，请重新上传');
        if(!matchesTask(p,pkg))throw Error('板端任务与草稿不一致，请重新上传');
        staged={plan_id:p.plan_id,pkg};
        inform('任务 #'+p.plan_id+' 已回读 · '+modes[kind]+(pkg.water_task.maneuver?' · 机动优先（试验）':'')+' '+pkg.water_task.run_s+' s · 未启动');
      }else if(b.pool_trial_state==='failed')inform('起拍失败：'+b.pool_trial_reason,true);
      else if(pkg.water_task.maneuver&&(!maneuverCapable(b,kind)||!matchesTask(b.water,pkg)))
        inform('启动已受理，机动任务回读不一致，请核实主板状态，未重发',true);
      else if(b.water?.plan_id===body.plan_id&&activeStages.includes(b.pool_trial_state))
        inform('任务 #'+body.plan_id+' 已启动');
      else inform('启动已受理，运行状态未确认，未重发',true);
    }catch(e){if(n===epoch)inform(e.message,true);}
    finally{pendingManeuver=null;busy=false;status();}
  }
  upload.onclick=()=>submit(false);
  start.onclick=()=>submit(true);
  bind(root,'trial-zero',async()=>{
    const {device_id,boot_id}=store.state.motion;
    busy=true;status();
    try{
      const result=await api('/gcs/api/depth',{action:'zero',device_id,boot_id});
      if(!result.zeroed)throw Error('归零未确认');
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
