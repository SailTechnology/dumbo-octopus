import {api,bind,notify} from '../api.js';
import {waterAmplitude,wrists,protocol,clearance,probeReason,waterWarning} from '../water-review.js';
import {mountWaterReview} from './water-review.js';
export {waterAmplitude};

const names={15:'定深锁航 · 固定参数 · 60 s',14:'零差动 · 6 拍',10:'悬停抗扰 · 16 s',11:'前进 · 8 s',12:'K 组合辨识 · 10 拍',13:'定深锁航 · 18 s'};
const directReady=b=>b?.water_direct_mode==='r66_fixed_heading_60s_v1'&&b.water_direct_duration_s===60;
const paired=p=>p?.axis==='K' && p.current===true && p.lock_ready===true && p.cycles===10 && p.step===10 &&
  p.reason===0 && p.baseline_mask===0 && Number.isFinite(p.paired_response_dps) &&
  p.paired_response_dps>=6 && p.paired_response_dps<=60;
const stages={idle:'待机',waiting_placement:'等待放置',running:'运行中',centering:'回中，仍有 PWM',
  complete:'已结束',failed:'故障停机',cancelled:'已取消'};
const show=x=>Number.isFinite(x)?x.toFixed(2):'--';
const identity=m=>m.device_id&&[m.boot_id,m.parameter_revision,m.session_id].every(Number.isInteger)?
  [m.device_id,m.boot_id,m.parameter_revision,m.session_id].join(':'):null;

export function directStatus(m){
  const fields=[m.yaw_feedback_enabled?'固定参数锁航':'起拍中'];
  const add=(label,v,limit,scale,unit,flag)=>{
    const warning=(m.allocation_flags&flag)||Math.abs(v)>limit;
    if(Number.isFinite(v))fields.push(label+' '+(v*scale).toFixed(1)+' '+unit+(warning?'（偏差告警）':''));
  };
  add('深差',m.depth_error_m,.08,100,'cm',waterWarning.depth);
  add('升沉',m.depth_rate_mps,.10,100,'cm/s',waterWarning.heave);
  add('航向误差',m.yaw_error_deg,30,1,'°',waterWarning.course);
  const roll=m.body_rpy_deg?.[0];
  if((m.allocation_flags&waterWarning.roll)||Math.abs(roll)>=20)
    fields.push('横滚告警'+(Number.isFinite(roll)?' '+roll.toFixed(1)+'°':''));
  const pitch=m.body_rpy_deg?.[1];
  if((m.allocation_flags&waterWarning.pitch)||Math.abs(pitch)>=20)
    fields.push('俯仰告警'+(Number.isFinite(pitch)?' '+pitch.toFixed(1)+'°':''));
  if(m.allocation_flags&waterWarning.rate)fields.push('偏航速率告警');
  if((m.allocation_flags&waterWarning.weak)||m.yaw_lost||m.yaw_cycle_state===5)fields.push('回正响应告警');
  return fields.join(' · ');
}

const stopLabels={water_depth:'深差超限',water_heave:'升沉速度异常',water_course:'航向偏差超限',
  water_tilt:'横滚或俯仰达到 20°',water_sensor:'姿态或深度采样异常',water_yaw_lost:'航向控制异常',
  water_pitch:'俯仰达到 20°',water_rate:'航向速率超限或无效',water_clearance:'动作超出净空范围',water_frequency:'拍频越界',
  motion_start_rejected:'控制器启动未通过',water_stop_failed:'PWM 关断异常'};
export function stopReason(m){
  const reason=[m.pool_trial_reason,m.reason].find(x=>x&&!['idle','pool_trial_running','motion_complete','motion_centering'].includes(x));
  if(!reason)return '未取得停机原因';
  return Object.hasOwn(stopLabels,reason)?stopLabels[reason]+'（'+reason+'）':reason;
}

export function mountWater(root,board,readBoard){
  const section=document.createElement('section');
  section.className='water-panel';
  section.innerHTML=`<div class="actions"><h2>R66 · 双腕态池试</h2>
    <label>实物腕态<select id="water-wrist"><option value="">未选择</option><option value="1">收腕</option><option value="2">展腕（开腕）</option></select></label>
    <label>单次动作<select id="water-id">${[15,14,10,11,12,13].map(i=>'<option value="'+i+'">'+names[i]+'</option>').join('')}</select></label>
    <label>负载先验 / mN<input id="water-load" type="number" value="70" min="60" max="95" step="1"></label>
    <label id="water-gap" hidden>额外侵入上界 / mm<input id="water-extra" type="number" step="any" min="0" max="0.68" autocomplete="off"></label>
    <button id="water-start" class="primary" disabled>布置一次</button><button id="water-stop" class="danger">全部停止</button>
    <button id="water-read">读取结果</button><button id="water-export" disabled>导出结果</button></div>
    <p id="water-bounds"></p><p id="water-block" role="status"></p><p id="water-live" role="status"></p><p id="water-result"></p>`;
  root.querySelector('.grid').before(section);
  mountWaterReview(section,names);
  const get=key=>section.querySelector('#water-'+key);
  let generation=0,record=null,active=false,known=false,binding=null,stopRead=null;
  const clear=()=>{++generation;record=null;get('export').disabled=true;get('result').textContent='';};
  const resetGap=()=>{get('extra').value='';clear();controls();};
  const validGap=()=>get('extra').valueAsNumber>0 && get('extra').valueAsNumber<=.68;
  function controls(){
    const wrist=Number(get('wrist').value),id=Number(get('id').value);
    get('wrist').disabled=get('id').disabled=get('load').disabled=active;
    get('gap').hidden=wrist!==2;
    get('extra').disabled=!binding || wrist!==2;
    const reason=active?'':!binding?'等待主板新鲜遥测和停机确认':!wrists[wrist]?'未选择实物腕态':
      wrist===2&&!validGap()?'展腕净空上界未填写或超限':!get('load').checkValidity()||!Number.isInteger(get('load').valueAsNumber)?'负载先验须为 60 至 95 mN 的整数':'';
    get('block').textContent=reason;
    get('start').disabled=active || !!reason;
    for(const btn of root.querySelectorAll('#start,#pool-trial-1,#pool-trial-2,#pool-trial-3,#pool-trial-4,#yc-probe')){
      if(wrist){
        if(!btn.disabled){btn.disabled=true;btn.dataset.wristBlock='1';}
      }else if(btn.dataset.wristBlock){delete btn.dataset.wristBlock;btn.disabled=false;}
    }
    const bounds=wrists[wrist]?'A ±'+waterAmplitude(wrist,id)+'° · B ±40° · A 硬限 ±'+(wrist===1?47.5:37.5)+'°':'腕态未确认';
    const geometry=wrist===2?' · W4 平展 · 机底至膜面 10 mm':wrist===1?' · D120 收腕代理':'';
    const margin=wrist===2?' · 膜上拱、鳍弯曲、装配及测量误差合计上界 ≤0.68 mm'+
      (validGap()?' · 扣除后模型间隙 ≥'+((15680-Math.ceil(1000*get('extra').valueAsNumber))/1000).toFixed(3)+' mm':' · 净空未核实'):'';
    get('bounds').textContent=bounds+' · 拍频 0.80–1.50 Hz'+geometry+margin+' · 无自动收放';
  }
  get('wrist').onchange=get('id').onchange=resetGap;
  root.addEventListener('cancel-motion',resetGap);
  get('load').oninput=resetGap;
  get('extra').oninput=()=>{clear();controls();};
  controls();
  function summarize(b){
    const w=b.water,p=b.yaw_probe;
    if(!w)return b.pool_trial_id===15&&['failed','cancelled'].includes(b.pool_trial_state)?
      stages[b.pool_trial_state]+' · '+stopReason(b):'尚无本次开机的组合试验';
    const bound=w.wrist===2?' · 板端上界 '+(w.w4_extra_um/1000).toFixed(3)+' mm':'';
    const label=(wrists[w.wrist]||'腕态未知')+' · '+names[w.id]+' · 会话 '+b.session_id+' · '+(stages[b.pool_trial_state]||'未知')+bound;
    if(b.pool_trial_state!=='complete' || b.pwm_enabled!==false)return label+' · '+
      (w.id===15&&['failed','cancelled'].includes(b.pool_trial_state)?stopReason(b):b.pool_trial_reason);
    if(w.id===15)return label+' · 固定参数 · 深度配平 '+show(w.trim_mn)+' mN';
    if(w.id===13)return label+' · 实测 '+show(w.anchor_dps)+' → 辨识 '+show(w.gain_dps)+
      ' °/s · 更新 '+w.updates+' 次 · 偏置 '+show(w.bias_dps)+' °/s';
    if(!p || p.axis!=='K')return label+' · 深度配平 '+show(w.trim_mn)+' mN';
    const windowStats=label+' · 均频 '+(p.mean_hz>0?show(p.mean_hz):'--')+' Hz · 窗内峰值深差 '+show(100*p.peak_depth_m)+' cm';
    if(p.reason)return windowStats+' · 拒收：'+probeReason(p.reason,p.baseline_mask,w.id);
    if(p.baseline_mask!==0)return windowStats+' · 基线记录缺失或异常';
    if(!p.current)return windowStats+' · 结果已失效';
    if(w.id===14)return windowStats+' · '+(p.state===6?'基线通过':'未通过')+' · 漂转 '+show(p.baseline_dps)+' °/s';
    if(w.pressure_hz!==b.water_pressure_hz)return windowStats+' · 压力档位已变，须重新辨识';
    const verdict=paired(p)?'双轮通过 · 配对 '+show(p.paired_response_dps)+' °/s':
      p.response_dps<0?'方向冲突，禁止锁航':p.previous_session?'两轮不一致，禁止锁航':'待同参数反序轮';
    return windowStats+' · '+(p.reverse?'负向先行':'正向先行')+' · 本轮 '+show(p.response_dps)+' °/s · '+verdict;
  }
  async function read(token){
    const before=board(),b=await readBoard();
    if(token!==generation || !section.isConnected)throw Error('操作已取消');
    if(!before || before.device_id!==b.device_id || before.boot_id!==b.boot_id ||
       b.water_protocol!==protocol || b.water_max_hz!==1.5 || b.water_clearance_sha256!==clearance)
      throw Error('需要同一台 K4B 主板及匹配的净空校验；快传与加速度记录需 1.2.22 日志版');
    if(b.water?.wrist===2&&(!Number.isInteger(b.water.w4_extra_um)||b.water.w4_extra_um<1||b.water.w4_extra_um>680))
      throw Error('主板开腕净空上界缺失或超限');
    get('result').textContent=summarize(b)+' · 压力 '+(b.water_pressure_hz??'--')+
      ' Hz · 实测 '+show(b.water_pressure_measured_hz)+' Hz';
    if(b.water && !b.active && b.pwm_enabled===false && ['complete','failed','cancelled'].includes(b.pool_trial_state)){
      const {device_id,boot_id,session_id,parameter_revision,pool_trial_state,pool_trial_reason,water,yaw_probe}=b;
      record={device_id,boot_id,session_id,parameter_revision,pool_trial_state,pool_trial_reason,water,yaw_probe,
        protocol:b.water_protocol,clearance_sha256:b.water_clearance_sha256,max_hz:b.water_max_hz};
      get('export').disabled=false;
    }
    return b;
  }
  bind(section,'water-read',async()=>{clear();await read(generation);});
  bind(section,'water-export',async()=>{
    if(!record)return;
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(record,null,2)],{type:'application/json'}));
    a.download='R66-K4B-W'+record.water.wrist+'-'+record.boot_id+'-'+record.session_id+'.json';a.click();
    setTimeout(()=>URL.revokeObjectURL(a.href),1000);
  });
  bind(section,'water-stop',async()=>{
    await api('/gcs/api/motion',{action:'stop'});notify('全停命令已完成');
  });
  bind(section,'water-start',async()=>{
    clear();
    const token=generation,trial_id=Number(get('id').value),weight_mn=get('load').valueAsNumber;
    const wrist=Number(get('wrist').value);
    if(!wrists[wrist] || active || !known)throw Error('请核对停机状态和实物腕态');
    if(wrist===2&&!validGap())throw Error('开腕额外侵入上界未知或超出预算');
    const extra=wrist===2?{w4_extra_mm:get('extra').valueAsNumber}:{};
    if(!get('load').checkValidity() || !Number.isInteger(weight_mn))throw Error('负载先验须为 60 至 95 mN 的整数');
    const b=await read(token),p=b.yaw_probe;
    if(!binding||identity(b)!==binding){
      resetGap();throw Error('会话或参数已变，请等待遥测更新并重新核实装配');
    }
    if(b.pwm_enabled!==false || b.active!==false || !['idle','complete','failed','cancelled'].includes(b.pool_trial_state))
      throw Error('板端尚未全停');
    if(b.water_rest_ms!==0)throw Error('停机静置剩余 '+Math.ceil(b.water_rest_ms/1000)+' s');
    if(!b.water_battery_ready || !b.depth_sensor_valid || !b.pose_valid)
      throw Error('检查电池、保护、深度归零和 IMU');
    const pressure=b.water_pressure_measured_hz;
    if(![10,20,50].includes(b.water_pressure_hz)||!Number.isFinite(pressure)||pressure<8)
      throw Error('压力档位须为 10、20 或 50 Hz，实测至少 8 Hz');
    const s2=b.water_s2_us;
    if(!Number.isInteger(s2) || (s2!==0 && (s2<500 || s2>2500)))throw Error('请核对 S2 标定脉宽');
    const winch=s2===0?'S2 无脉冲（0 μs）':'S2 标定中位 '+s2+' μs';
    if(trial_id===15&&!directReady(b))throw Error('主板不支持 60 秒固定参数定深锁航，未发送');
    if(trial_id===13 && (!paired(p) || b.water?.id!==12 || b.water.weight_mn!==weight_mn || b.water.wrist!==wrist))
      throw Error('须先取得同腕态、同负载、相邻两轮 K 组合正反序辨识结果');
    if(trial_id===13 && wrist===2 && b.water.w4_extra_um!==Math.ceil(extra.w4_extra_mm*1000))
      throw Error('开腕净空上界已变化，须按本轮装配重新辨识');
    if(trial_id===13 && b.water.pressure_hz!==b.water_pressure_hz)
      throw Error('压力档位已变化，须重新辨识');
    const mode=trial_id===13?'已人工复核两轮无接触、方向和制动正确？实测 '+show(p.paired_response_dps)+' °/s，锁定放置结束时航向。航向误差超过 30° 或持续纠偏无效会停机。':
      trial_id===15?'锁定放置结束时的深度和航向，固定参数运行 60 秒，不做辨识或自适应。1.2.30：深差、升沉、航向、横滚、俯仰和有限大偏航速率只记录告警；无效传感器、过流、低压、PWM 越界和手动停止仍会停机。':
      trial_id===12?'前 7 s 零差动，随后双向激励、单拍反向制动。EQ ±3.75°、DW ∓0.075，不保证回正。':
      trial_id===11?'前进方向待测，不回正。':'只调拍频定深，不回正航向。';
    const timing=trial_id===14?'含 7 s 定深稳定段，主动运行上限 19 s。':trial_id===12?'主动运行上限 19 s。':'';
    const gate=wrist===2?'已核实 W4 加高定位环、局部凸台、带载膜面上拱、两侧全频带跟踪误差 ≤5° 和启停、反转净空？实测额外侵入含误差上界 '+extra.w4_extra_mm+' mm。':'已核实两侧腕足完全束紧，不能松脱进入扫掠区？';
    if(!confirm(wrists[wrist]+' · '+names[trial_id]+' · '+weight_mn+' mN · 压力 '+b.water_pressure_hz+' Hz（实测 '+show(pressure)+' Hz）\n'+
       get('bounds').textContent+'\n'+mode+timing+'\n'+gate+
       '\n'+winch+'。确认实物已固定在'+wrists[wrist]+'，S2 输出和停发均不改变腕态，低速带载扫幅已排除鳍、膜、绳路和夹具干涉？'+
       '\n保护与独立回收已就绪？20 s 后拍动，正常回中 0.30 s 后保持 2 s。断网不停机。'))return;
    if(token!==generation || !section.isConnected || active || !known)return;
    get('extra').value='';controls();
    await api('/gcs/api/motion',{action:'pool_trial_start',trial_id,weight_mn,wrist,...extra,clearance_checked:true,device_id:b.device_id,
      boot_id:b.boot_id,parameter_revision:b.parameter_revision,prior_session:b.session_id,confirm_water:protocol,clearance_sha256:clearance});
    if(token===generation){clear();notify('已布置一次 · 等待放置 20 s');}
  });
  return m=>{
    const p=m.water_progress||m.water,stage=m.pool_trial_state;
    known=!!m.fresh;
    if(known){
      active=['waiting_placement','running','centering'].includes(stage) || m.pwm_enabled===true || m.active===true;
      if(active && wrists[p?.wrist]){
        get('wrist').value=String(p.wrist);
        get('id').value=String(m.pool_trial_id);
      }
    }
    const current=known&&!active?identity(m):null;
    if(current!==binding){binding=current;resetGap();}
    else controls();
    if(record && (record.boot_id!==m.boot_id || record.device_id!==m.device_id ||
       record.parameter_revision!==m.parameter_revision))clear();
    if(!m.fresh){stopRead=null;get('live').textContent='无新鲜遥测 · 停机状态未知';return;}
    const fields=[m.pwm_enabled===false?'PWM 已停':'PWM 未确认停止'];
    const stopped=stage==='failed'||stage==='cancelled';
    const directStop=m.pool_trial_id===15&&stopped;
    // Compact telemetry can omit the sequence reason, particularly before PWM starts.
    if(!directStop)stopRead=null;
    if(directStop&&current&&stopRead?.key!==current&&!m.pool_trial_reason){
      const request=stopRead={key:current};
      readBoard().then(b=>{
        if(stopRead!==request||identity(b)!==current||b.pool_trial_id!==15||
          b.pool_trial_state!==stage||!section.isConnected)return;
        request.reason=b.pool_trial_reason;
        get('result').textContent=summarize(b);
      }).catch(()=>{if(stopRead===request)get('result').textContent='停机原因回读失败';});
    }
    if((p||directStop) && names[m.pool_trial_id]){
      fields.push(wrists[p?.wrist]||'腕态未知',names[m.pool_trial_id],stages[stage]||'未知');
      if(stage==='running')fields.push(show(m.current_frequency_hz)+' Hz');
      if(stage==='running' && m.pool_trial_id===15)fields.push(directStatus(m));
      if(stopped)fields.push(directStop?stopReason({...m,pool_trial_reason:m.pool_trial_reason||stopRead?.reason}):m.pool_trial_reason||m.reason||'已中止');
      if(stage==='waiting_placement')fields.push(Math.ceil(m.pool_trial_wait_remaining_ms/1000)+' s');
      if(stage==='running' && [12,14].includes(m.pool_trial_id))fields.push((p.step??m.yaw_probe?.step??0)+' 拍');
      if(stage==='running' && m.pool_trial_id===13)
        fields.push('辨识 '+show(p.gain_dps)+' °/s','当前 '+show(p.effective_dps)+' °/s','更新 '+p.updates+' 次');
      if(stage==='running')fields.push('深度配平 '+show(p.trim_mn)+' mN');
    }
    if(m.water_rest_ms>0)fields.push('静置剩余 '+Math.ceil(m.water_rest_ms/1000)+' s');
    get('live').textContent=fields.join(' · ');
  };
}
