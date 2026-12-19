import {sequence,trialDraft,probeDraft,probeBoard,probeResult,probeWindows,readExport,register,recordSheet} from '../yaw-registration.js';
import {forwardSessions,trackSheet,measureTrack} from '../forward-track.js';
import {api,bind,notify} from '../api.js';

function download(file,name){
  const a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob([JSON.stringify(file,null,2)],{type:'application/json'}));
  a.download=name+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}

export function mountYaw(root,config,setDraft,board,readBoard,clearRecheck){
  const el=document.createElement('details');
  el.className='yaw-check';
  el.innerHTML=`<summary>R66 · 水中偏航辨识</summary>
    <div class="actions">
      <div class="yc-modes" role="radiogroup" aria-label="辨识方法">
        <label><input name="yc-mode" type="radio" id="yc-auto" checked>板载辨识</label>
        <label><input name="yc-mode" type="radio" id="yc-fixed">九组对照</label>
      </div>
      <select id="yc-window" aria-label="板载辨识窗口">${[7,6,5].map(id=>
        `<option value="${id}">${probeWindows[id].label} · ${probeWindows[id].cycles} 拍</option>`).join('')}</select>
      <select id="yc-axis" aria-label="偏航通道"><option value="EQ">EQ · Roll ±4°</option><option value="DW">DW · 快慢拍 ±0.02</option></select>
    </div>
    <div id="yc-paired">
    <p id="yc-plan"></p>
    <div class="actions">
      <button id="yc-probe">启动单次试验</button>
      <button id="yc-read">读取辨识结果</button>
    </div>
    </div>
    <div id="yc-reference" hidden>
    <div class="actions">
      <select id="yc-order" aria-label="辨识次序">${sequence.map((n,i)=>`<option value="${i}">${i+1} / 9 · ${['负向','零输入','正向'][n+1]}</option>`).join('')}</select>
      <button id="yc-draft">生成单次草稿</button>
    </div>
    <p>固定 1 Hz · 6 s · 无定深、无回正 · 正常回中 2 s · 组间至少 10 s</p>
    <div class="actions">
      <label>板载日志<input id="yc-log" type="file" accept=".jsonl"></label>
      <button id="yc-sheet" disabled>生成记录单</button>
      <label>现场记录<input id="yc-record" type="file" accept=".json"></label>
      <button id="yc-analyze">核算九组响应</button>
    </div>
    </div>
    <p id="yc-result" role="status">尚未辨识</p>
    <div class="actions" id="yc-lock"><label><input type="checkbox" id="yc-verified"> 已复核带载转向、制动和装配一致性</label>
      <label><input type="checkbox" id="yc-recovery" disabled> 失航回正与限推</label>
      <button id="yc-use" disabled>生成定深锁航草稿</button></div>`;
  root.querySelector('#parameter-status').after(el);
  const status=document.createElement('p');
  status.id='yc-status';status.hidden=true;
  const action=document.createElement('strong'),diagnosis=document.createElement('span');
  status.append(action,diagnosis);
  root.querySelector('#heading-lock').closest('.metrics').after(status);
  const get=id=>el.querySelector('#yc-'+id);
  const windowId=()=>Number(get('window').value);
  // Neutral still needs a single configured axis on the wire. Neither axis is driven differentially.
  const probeAxis=()=>windowId()===7?'EQ':get('axis').value;
  function showReading(message){
    get('result').replaceChildren(...message.split(' · ').map(text=>{
      const span=document.createElement('span');
      span.textContent=text;
      return span;
    }));
  }
  let data=null,result=null,generation=0;
  const reset=()=>{
    generation++;result=null;get('verified').checked=false;get('use').disabled=true;
    get('recovery').disabled=true;get('recovery').checked=false;
    get('result').textContent='尚未辨识';
  };
  get('axis').onchange=get('record').onchange=reset;
  // Cancel an older, in-flight bare-fin read even if the wrist is deselected again.
  root.querySelector('#water-wrist')?.addEventListener('change',reset);
  root.addEventListener('cancel-motion',reset);
  const setMode=()=>{
    reset();
    const auto=get('auto').checked,id=windowId(),neutral=auto && id===7;
    get('window').hidden=get('paired').hidden=!auto;
    get('reference').hidden=auto;
    get('axis').hidden=get('lock').hidden=neutral;
    get('plan').textContent='池试 '+id+' · '+(neutral?'EQ、DW 均为零':'反序双试，每次一轮')+
      ' · 只定深，不回正航向和姿态';
  };
  get('auto').onchange=get('fixed').onchange=get('window').onchange=setMode;
  setMode();
  bind(el,'yc-probe',async()=>{
    reset();clearRecheck();
    const token=generation,axis=probeAxis(),base=board(),draft=probeDraft(config(),axis);
    const trial=windowId(),{label,limit,cycles,confirm:profile}=probeWindows[trial];
    const b=await readBoard();
    if(token!==generation||get('probe').disabled||!el.isConnected)return;
    probeBoard(b,trial);
    if(!base || base.device_id!==b.device_id || base.boot_id!==b.boot_id ||
       b.pwm_enabled!==false || b.active!==false || !['idle','complete','failed','cancelled'].includes(b.pool_trial_state))
      throw Error('主板已切换或尚未停机，未启动');
    if(b.yaw_probe?.rest_ms>0)throw Error('停机后需静置，剩余 '+Math.ceil(b.yaw_probe.rest_ms/1000)+' s');
    const action=label+' '+cycles+' 拍，'+(trial===7?'零差动，双鳍仍会拍动':axis==='EQ'?'仅 EQ ±4°':'仅 DW ±0.02');
    if(!confirm('确认 R66 装配、拆腕、空中方向、带载角度、保护及回收条件已核实？本次'+action+
       '。20 秒放置后主动拍动，最长 '+limit+' 秒，正常回中 2 秒。只靠拍频定深，不回正航向或姿态，可能转动或漂移。断网不会停止。'))return;
    await api('/gcs/api/motion',{action:'pool_trial_start',trial_id:trial,device_id:b.device_id,boot_id:b.boot_id,
      parameter_revision:b.parameter_revision,confirm_yaw_probe:axis,config:draft,
      ...(profile?{confirm_probe_window:profile}:{})});
    if(token===generation)get('result').textContent=action+' · 已布置，等待放置';
  });
  bind(el,'yc-read',async()=>{
    reset();
    const token=generation;
    try{
      const b=await readBoard();
      if(token!==generation)return;
      const sample=probeResult(b,probeAxis(),windowId());
      if(sample.response)result=sample;
      showReading(sample.message);
    }catch(e){if(token===generation)showReading('拒收：'+e.message);}
  });
  get('log').onchange=async()=>{
    reset();data=null;get('sheet').disabled=true;
    const token=generation;
    try{
      const text=await get('log').files[0].text();
      if(token!==generation)return;
      data=readExport(text);get('sheet').disabled=false;
      get('result').textContent=data.header.device_id+' · 开机 '+data.header.boot_id;
    }catch(e){get('result').textContent=e.message;}
  };
  bind(el,'yc-sheet',async()=>{
    const sheet=recordSheet(data,get('axis').value);
    download(sheet,'R66-'+sheet.axis+'-'+sheet.boot_id);
  });
  bind(el,'yc-analyze',async()=>{
    reset();
    const file=get('record').files[0],token=generation;
    if(!data||!file)throw Error('请选择板载日志和对应现场记录');
    try{
      const sheet=JSON.parse(await file.text());
      if(token!==generation)return;
      if(sheet.axis!==get('axis').value)throw Error('通道不匹配');
      result=register(data,sheet);
      get('result').textContent=`${result.axis} 正负半差 ${result.response.toFixed(2)} °/s · 零漂门槛 ${result.threshold.toFixed(2)} °/s · 仅作局部响应`;
    }catch(e){get('result').textContent='拒收：'+e.message;}
  });
  get('verified').onchange=()=>{
    get('use').disabled=!result||!get('verified').checked;
    get('recovery').disabled=get('use').disabled;
    if(get('use').disabled)get('recovery').checked=false;
  };
  bind(el,'yc-draft',async()=>{
    const base=config();
    if(base.unified_frequency_max_hz<1)throw Error('当前拍频上限不足 1 Hz，未改变上限');
    setDraft(trialDraft(base,get('axis').value,sequence[Number(get('order').value)]));
    notify('单次辨识草稿已生成，未发送');
  });
  bind(el,'yc-use',async()=>{
    if(result?.session){
      const original=result,token=generation;
      try{
        const current=probeResult(await readBoard(),probeAxis(),windowId());
        if(token!==generation)return;
        if(JSON.stringify(current)!==JSON.stringify(original))throw Error('辨识结果已改变，请重新核实');
      }catch(e){if(token===generation)reset();throw e;}
    }
    const b=board();
    if(!result||!get('verified').checked||!b||b.device_id!==result.device_id||
       b.boot_id!==result.boot_id||b.active!==false||b.pwm_enabled!==false)
      throw Error('需要同一开机、已停止的主板及复核记录');
    const recovery=get('recovery').checked;
    if(recovery&&!['heading-recovery-20261218','heading-recheck-20261218'].includes(b.yaw_controller_id))
      throw Error('失航回正需要支持航向保护的主板');
    const trial=result.session?probeDraft(config(),result.axis):trialDraft(config(),result.axis,0);
    setDraft({...trial,depth_hold:true,unified_heading_gate:true,unified_identification_mode:0,
      unified_yaw_response_dps:result.response,unified_yaw_autotrim:true,unified_yaw_recovery:recovery});
    notify('定深锁航草稿已生成，未发送');
  });
  mountTrack(el);
  return m=>{
    if(result?.session && (!m.fresh || m.boot_id!==result.boot_id || m.device_id!==result.device_id ||
       m.active!==false || m.pwm_enabled!==false || m.session_id!==result.session ||
       (m.pool_trial_id!=null && m.pool_trial_id!==result.trial) ||
       (m.parameter_revision!=null && m.parameter_revision!==result.revision) ||
       (m.pool_trial_state && m.pool_trial_state!=='complete'))){
      reset();get('result').textContent='主板状态已变化，请重读辨识结果';
    }
    status.hidden=!m.fresh||!m.active||!m.yaw_response_dps;
    if(status.hidden)return;
    const value=x=>Number.isFinite(x)?x.toFixed(2):'—';
    const phase=['未启动','等待整拍','采集中','已更新','未更新','连续三拍回正不足'][m.yaw_cycle_state]||'未知';
    const labels=[m.yaw_eq_prior_enabled?'EQ':'DW',`推进请求 ${value(m.forward_fraction*100)}%`];
    const details=[`目标 / 整拍 ${value(m.yaw_target_dps)} / ${value(m.yaw_cycle_dps)} °/s`,
      `配平 ${value(m.yaw_bias_dps)} °/s`,`${phase} · 累计更新 ${m.yaw_trim_updates} 次`];
    if(m.yaw_recovery_enabled){
      labels.push(['失航保护开启','暂停推进','向参考步态回调','逐步恢复'][m.yaw_recovery_state]||'状态未知',
        `失航 ${m.yaw_losses} 次`);
      const latched=m.yaw_lost&&(m.yaw_recheck_state===5||(!m.yaw_recheck_enabled&&
        (m.yaw_controller_id||board()?.yaw_controller_id)==='heading-recheck-20261218'));
      if(m.yaw_lost)labels.unshift(latched?'失航 · 本次锁止推进':'失航 · 暂停推进');
      if(latched)details.push('航向回正仍在运行');
      else if(m.yaw_weak_cycles)labels.push('回正不足 '+m.yaw_weak_cycles+' 拍');
      if(m.yaw_capped)labels.push('限额 '+value(1000*m.yaw_limit_n)+' mN');
      details.push(m.cruise_refine_enabled?(m.cruise_refined?'直行寻优已采用':'直行寻优待用'):'直行寻优关闭');
      if(m.yaw_recheck_enabled){
        const stages=['待命','等待稳定','响应采集','制动确认','通过','未通过'];
        const reasons=['','输入中断','整拍无效','超出稳态范围','响应不一致','超时','再次失航','换档'];
        labels.push('主动复核：'+(stages[m.yaw_recheck_state]||'未知'));
        if(m.yaw_recheck_reason)labels.push(reasons[m.yaw_recheck_reason]||'未知原因');
        details.push(`复核 ${m.yaw_recheck_step} / 12 拍`);
        if(m.yaw_recheck_state===2)details.push('附加指令 '+value(m.yaw_recheck_drive_dps)+' °/s');
        if(m.yaw_recheck_ratio>0)details.push('响应 / 参考 '+value(m.yaw_recheck_ratio));
      }
    }else if(m.yaw_recovery_enabled===false)details.push('失航保护关闭','直行寻优关闭');
    status.dataset.lost=String(m.yaw_lost===true);
    action.textContent=labels.join(' · ');
    diagnosis.textContent=details.join(' · ');
  };
}

function mountTrack(anchor){
  const box=document.createElement('details');
  box.className='yaw-check track-check';
  box.innerHTML=`<summary>R66 · 双档直行复核</summary>
    <div class="actions">
      <label>板载日志<input id="ft-log" type="file" accept=".jsonl"></label>
      <select id="ft-session" aria-label="前进会话" disabled></select>
      <button id="ft-template" disabled>导出轨迹模板</button>
    </div>
    <div class="actions">
      <label>标定轨迹<input id="ft-track" type="file" accept=".json"></label>
      <button id="ft-analyze" disabled>核算两档</button>
      <button id="ft-export" disabled>导出结果</button>
    </div>
    <p id="ft-status" role="status">等待池试 3 日志和固定视角轨迹</p>
    <div id="ft-output" class="scroll"></div>`;
  anchor.after(box);
  const get=id=>box.querySelector('#ft-'+id);
  let data=null,result=null,version=0;
  function reset(){
    ++version;result=null;
    get('output').replaceChildren();get('export').disabled=true;
    const ready=!!data&&!!get('session').value;
    get('template').disabled=get('session').disabled=!ready;
    get('analyze').disabled=!ready||!get('track').files.length;
    get('status').textContent=ready?'等待核算':'没有可用的前进会话';
  }
  get('log').onchange=async()=>{
    data=null;get('session').replaceChildren();reset();
    const token=version;
    try{
      const log=await get('log').files[0].text();
      if(token!==version)return;
      data=readExport(log);
      for(const id of forwardSessions(data))get('session').add(new Option('会话 '+id,String(id)));
      reset();
    }catch(e){if(token===version)get('status').textContent=e.message;}
  };
  get('session').onchange=get('track').onchange=reset;
  bind(box,'ft-template',async()=>{
    const sheet=trackSheet(data,Number(get('session').value));
    download(sheet,'R66-track-'+sheet.boot_id+'-'+sheet.session);
  });
  bind(box,'ft-analyze',async()=>{
    reset();
    const token=version;
    try{
      const sheet=JSON.parse(await get('track').files[0].text());
      if(token!==version)return;
      if(sheet.session!==Number(get('session').value))throw Error('轨迹会话不匹配');
      result=measureTrack(data,sheet);
      get('status').textContent='固定视角 · 会话 '+result.session;
      const table=document.createElement('table');
      const row=(title,items)=>{
        const tr=table.insertRow();
        const label=document.createElement('th');
        label.scope='row';label.textContent=title;tr.append(label);
        for(const item of items)tr.insertCell().textContent=item;
      };
      row('档位',['低档','高档']);
      row('方向',result.levels.map(x=>x.direction));
      for(const [title,key,places] of [
        ['时长 s','duration_s',1],['沿向 m/s','along_mps',3],['横向 m/s','cross_mps',3],
        ['最大横偏 m','max_abs_cross_m',3],['航向 RMS °','yaw_rms_deg',1],['深度 RMS m','depth_rms_m',3],
        ['折减后请求 mN','effective_request_mn',1],['失航帧 %','lost_pct',1],
        ['限额帧 %','capped_pct',1],['复核采集帧 %','recheck_pct',1],['寻优采用帧 %','refined_pct',1]
      ])row(title,result.levels.map(x=>Number.isFinite(x[key])?x[key].toFixed(places):'—'));
      get('output').replaceChildren(table);get('export').disabled=false;
    }catch(e){if(token===version)get('status').textContent='拒收：'+e.message;}
  });
  bind(box,'ft-export',async()=>download(result,'R66-result-'+result.boot_id+'-'+result.session));
}
