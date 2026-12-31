import {bind} from '../api.js';
import {readWaterLog,reviewWindow,verdict,noteEvidence,wrists,protocol,versions,forwardTrial} from '../water-review.js';

// File-only review: no board connection, cached gain or command callbacks.
export function mountWaterReview(section,names){
  const root=document.createElement('details');
  root.className='water-review';
  root.innerHTML=`<summary>双腕态复盘 · 离线</summary>
    <div class="review-line">
      <label>板载日志<input type="file" accept=".jsonl,.ndjson" id="wr-log"></label>
      <label>试验会话<select id="wr-session" disabled></select></label>
      <button id="wr-export" disabled>导出整批复盘</button>
    </div>
    <p id="wr-source" role="status"></p><p id="wr-interruptions" role="status"></p><p id="wr-status" role="status"></p>
    <dl id="wr-metrics"></dl>
    <div id="wr-window" hidden>
      <div class="review-line">
        <label>起拍后 / s<input id="wr-from" type="number" min="0" step="any"></label>
        <label>至 / s<input id="wr-to" type="number" min="0" step="any"></label>
        <button id="wr-calc">区间统计</button>
      </div>
      <p id="wr-window-result" role="status"></p>
    </div>
    <div id="wr-observation" hidden>
      <div class="review-line">
        <label>影像编号<input id="wr-video" maxlength="100"></label>
        <label id="wr-onset" hidden>扰动开始 / 启动后 s<input id="wr-begin" type="number" min="0" step="any"></label>
        <label id="wr-marker">扰动结束 / 启动后 s<input id="wr-end" type="number" min="0" step="any"></label>
        <div id="wr-distance" hidden>
          <label>初向位移 / cm<input id="wr-along" type="number" step="any"></label>
          <label>自然漂移 / cm<input id="wr-drift" type="number" step="any"></label>
          <label>合计误差界 / cm<input id="wr-error" type="number" step="any" min="0"></label>
          <label><input id="wr-match" type="checkbox"> 已标定，同轴等时</label>
        </div>
        <label><input id="wr-free" type="checkbox"> 确认无接触</label>
        <button id="wr-note">核算本轮</button>
      </div>
    </div>`;
  section.append(root);
  const get=k=>root.querySelector('#wr-'+k),select=get('session');
  let token=0,data=null,run=null;
  const trialName=id=>id===12&&versions[data.report.protocol]==='K3'?'K 组合辨识 · 8 拍':names[id];
  const option=r=>'#'+r.session+' · '+(wrists[r.wrist]||'未知')+' · '+
    (r.task?.route_kind===1?'两潜两浮':r.task?.route_kind===2?'近底前进':r.task?.wrist_grasp?'抓取演示':trialName(r.trial)||'异常会话')+(r.task?.network?' · 九参数网络':'');
  const display=(el,value)=>{el.textContent=value;};
  function results(){
    const r=run;
    const metrics=get('metrics');
    metrics.replaceChildren();
    const reversed=(r?.task?.wrist_assist||r?.task?.wrist_grasp)&&r.task.wrist_reverse===true;
    const status=r?verdict(r):'';
    display(get('status'),status+(reversed?' · 注意：本轮旧指令方向与实物相反，2500 µs 在本机实际为收拢端':''));
    get('status').classList.toggle('review-alert',!!r&&(!!r.error||reversed||/超标|冲突|未持续|后退|不足|贴限|余量小|仍在/.test(status)));
    if(!r)return;
    function metric(name,value){
      const term=document.createElement('dt'),desc=document.createElement('dd'),group=document.createElement('div');
      display(term,name);display(desc,value);
      group.append(term,desc);metrics.append(group);
    }
    if(r.ballast_g!=null)metric('实物配重',r.ballast_g+' g');
    const t=r.depth_trace;
    const o=r.observed;
    if(o){
      metric('记录跨度',o.span_s.toFixed(3)+' s');
      if(r.error&&o.yaw_peak_deg!=null)metric('峰值航向误差',o.yaw_peak_deg.toFixed(2)+'°');
      if(o.last_yaw_error_deg!=null)metric('末帧航向误差',o.last_yaw_error_deg.toFixed(2)+'°');
      metric('航向跨界',o.yaw_wraps+' 次');
      if(o.max_wrap_error_step_deg!=null)metric('跨界最大误差步长',o.max_wrap_error_step_deg.toFixed(2)+'°');
      if(o.longest_at_max_s!=null)metric('最长连续上限段',o.max_hz+' Hz · '+o.longest_at_max_s.toFixed(2)+' s');
      if(o.depth_slope_at_max_cm_s!=null)metric('该段深度斜率',o.depth_slope_at_max_cm_s.toFixed(2)+' cm/s');
    }
    if(r.task){
      const p=r.task;
      if(p.network){
        metric('控制器','V1 九参数自适应网络');
        metric('网络模型',p.network.model);
      }
      metric(p.network&&!p.stop_at_end?'放置 / 提醒':'放置 / 运行',(p.wait_ms/1000)+' / '+p.run_s+' s');
      metric('下限 / 起拍 / 上限',[p.min_hz,p.start_hz,p.max_hz].join(' / ')+' Hz');
      metric(p.network?'A / B 半幅上限':'A / B 半幅',p.a_deg+'° / '+p.b_deg+'°');
      if(p.network?.beta_pct!==undefined)metric('爆发度',p.network.beta_pct+'%');
      if(p.stop_at_end!==undefined)metric('到时停机',p.stop_at_end?'开':'关');
      metric('深度 PID',[p.depth_kp,p.depth_ki,p.depth_kd].join(' / '));
      if([15,16].includes(r.trial))metric('航向 PD · 限幅',p.yaw_kp+' / '+p.yaw_kd+' · '+p.yaw_pct+'%');
      if([11,16].includes(r.trial))metric('推进比例',p.forward_pct+'%');
      if(p.maneuver)metric('机动优先（试验）',p.network?(p.fast_stroke?'快拍':'开启'):p.strategy);
      if(p.network&&p.fast_stroke)metric('快拍 / 上浮倍率',p.stroke_ratio+' / '+p.lift_ratio);
      if(p.wrist_grasp){
        metric('释放深度','水面下 '+p.grasp_release_cm+' cm');
        metric('最大下沉行程',p.grasp_travel_cm+' cm');
        metric('合拢时长',p.grasp_close_ms+' ms');
        if(p.grasp_dwell_ms){
          metric('最少下沉 / 释放余量',p.grasp_min_cm+' / '+p.grasp_margin_cm+' cm');
          metric('回看 / 确认',p.grasp_recent_ms+' / '+p.grasp_dwell_ms+' ms');
          metric('下沉 / 进入 / 期间速度',[p.grasp_down_mm_s,p.grasp_stop_mm_s,p.grasp_break_mm_s].join(' / ')+' mm/s');
          metric('期间 / 结束偏移',p.grasp_band_mm+' / '+p.grasp_drift_mm+' mm');
        }
        metric('到位设置',p.grasp_auto_release?'自动释放':'保持闭合');
        if(p.grasp_lead_cm)metric('抓持上浮余量',p.grasp_lead_cm+' cm');
        if(r.grasp){
          metric('目标深度范围',r.grasp.target_range_cm.map(v=>v.toFixed(1)).join(' 至 ')+' cm');
          metric('末帧深度 / 目标',r.grasp.last_depth_cm.toFixed(1)+' / '+r.grasp.last_target_cm.toFixed(1)+' cm');
          metric('末帧 S2 指令',r.grasp.last_s2_us+' µs');
        }
      }
      if(p.route_kind){
        metric('航段深度',p.route_cm.join(' → ')+' cm');
        metric('相对航向',p.route_yaw.join(' / ')+'°');
      }
      if(p.wrist_assist){
        if(r.wrist_range_us&&!p.route_kind)metric('定深目标 / 首次进入 ±2 cm','20 cm / '+(r.wrist_entry_s==null?'未进入':r.wrist_entry_s.toFixed(2)+' s'));
        metric(p.w480_wrist_hz?'整拍 · 频率上限 / 行程':p.wrist_variable?'无级收腕 · 频率 / 幅度上限':'腕部单拍频率 / 幅度上限',p.wrist_hz+' Hz / '+p.wrist_amp_pct+'%');
        if(p.wrist_delay_s)metric('腕部启动不应期',p.wrist_delay_s+' s');
        if(!p.w480_wrist_hz)metric('腕部介入激进度',String(p.wrist_aggression));
        metric((p.wrist_variable?'基准':'')+'收 / 停 / 展占比',[p.wrist_close_pct,p.wrist_hold_pct,100-p.wrist_close_pct-p.wrist_hold_pct].join(' / ')+' %');
      }
      if(p.wrist_assist||p.wrist_grasp)metric('S2 展 / 收',p.wrist_reverse?'2500 / 500 µs':'500 / 2500 µs');
      if(r.wrist_range_us)metric('S2 指令',r.wrist_range_us.join(' 至 ')+' µs');
    }
    if(r.maneuver){
      const m=r.maneuver;
      metric('机动 / 转向 / 制动（帧）',[m.maneuver_frames,m.turn_frames,m.brake_frames].join(' / '));
      metric('弱效增强（帧）',m.boost_frames);
      metric('深度优先收回（帧）',m.depth_priority_frames);
      metric('持续反向降级（帧）',m.reverse_fallback_frames);
    }
    if(r.imu){
      const a=r.imu;
      if(a.rate_peak_dps!=null)metric('角速率峰值',a.rate_peak_dps.toFixed(1)+' °/s');
      if(a.max_age_ms!=null)metric('IMU 末帧 / 最大延迟',(a.last_age_ms??'--')+' / '+a.max_age_ms+' ms');
      metric('有效加速度样本',a.distinct+' / '+a.frames);
      metric('IMU 饱和计数增量',a.saturation_increase+' 次');
      if(a.distinct){
        metric('线加速度模峰值',a.peak_mps2.toFixed(2)+' m/s²');
        metric('垂向加速度绝对峰值',a.vertical_peak_mps2.toFixed(2)+' m/s²');
      }
    }
    if(r.online){
      metric(r.network?'有符号 A 指令范围':'A 指令半幅范围',r.online.a_range_deg.map(v=>v.toFixed(2)).join(' 至 ')+'°');
      if(r.online.balance_hz!==null)metric('末帧平衡拍频估计',r.online.balance_hz.toFixed(3)+' Hz');
    }
    if(r.coord){
      const prior=r.wrist===1?'拆腕台架':'历史 8 mm 展腕台架';
      metric('水动力模型',r.task?.maneuver?'裸鳍 Z/K/R 形态先验':r.coord.provider==='r66-cfd-first-v1'?'裸鳍 CFD + '+prior+'差量':prior+'先验');
    }
    if(r.network)metric('负 A 指令',r.network.negative_a_frames+' 帧');
    const model=r.network||r.coord;
    if(model){
      metric('B 指令半幅范围',model.b_range_deg.map(v=>v.toFixed(2)).join(' 至 ')+'°');
      metric('模型预测水平推力',model.predicted_forward_mn.map(v=>v.toFixed(1)).join(' 至 ')+' mN');
      metric(r.network?'末段 Fz 残差 RMS':'末段垂向等效残差 RMS',model.tail_z_residual_mn.toFixed(2)+' mN');
    }
    if(r.lock?.network){
      metric('锁航方式','网络自适应');
    }else if(r.lock?.online){
      metric('锁航方式','在线配平');
      metric('偏置更新',r.lock.trim_updates+' 次');
    }else if(r.lock?.fixed){
      if(r.lock.scale_dps)metric('控制归一化',r.lock.scale_dps+' °/s');
      else metric('固定标称增益',r.lock.gain_dps.toFixed(2)+' °/s');
      metric('首次锁航反馈',r.lock.first_observed_s.toFixed(2)+' s');
    }else if(r.lock){
      metric('首个锁航样本',r.lock.first_observed_s.toFixed(3)+' s');
      metric('辨识参考拍频',r.lock.ref_hz.toFixed(3)+' Hz');
      metric('锁航最大频差',r.lock.peak_gap_hz.toFixed(3)+' Hz');
      metric('双轮锚点',r.lock.anchor_dps.toFixed(2)+' °/s');
    }
    if(r.error&&t){
      metric('异常段样本',t.frames+' 帧');
      metric('最低拍频',t.min_hz.toFixed(2)+' Hz');
      metric('最高拍频',t.max_hz.toFixed(2)+' Hz');
      metric('升力限幅',t.limited_pct.toFixed(1)+'%');
      metric('压力隔离',t.isolated_frames+' 帧');
    }
    if(t){
      const z=t.last_second_error_cm;
      const p=t.pressure;
      if(r.pressure_hz)metric('压力档位',r.pressure_hz+' Hz');
      metric('不同压力样本',p?p.distinct+' 个':'不可核实');
      metric('日志内更新率',p?p.hz.toFixed(1)+' Hz':'不可核实');
      metric('最大采样间隔',p?p.max_gap_ms+' ms':'不可核实');
      metric('下限附近帧',t.low_hz_pct.toFixed(1)+'%');
      metric('上限附近帧',t.high_hz_pct.toFixed(1)+'%');
      metric('末 1 s 平均深差',z===null?'缺有效帧':Math.abs(z)<.005?'0.00 cm':
        (z>0?'深 ':'浅 ')+Math.abs(z).toFixed(2)+' cm');
      metric('横滚峰值',t.roll_peak_deg===null?'缺有效帧':t.roll_peak_deg.toFixed(1)+'°');
      metric('俯仰峰值',t.pitch_peak_deg===null?'缺有效帧':t.pitch_peak_deg.toFixed(1)+'°');
    }
    if(r.log_enabled===false){
      metric('板端结束记录',r.stop_reason||'未知');
      return;
    }
    if(r.error)return;
    if(r.wrist===2)metric(r.online||r.lock?.fixed?'额外侵入预算':'板端额外侵入上界',r.w4_extra_um===null?'旧版未记录':(r.w4_extra_um/1000).toFixed(3)+' mm');
    if(r.lock?.fixed)metric('锁航方式',wrists[r.wrist]+'直启');
    metric('峰值升沉速度',r.heave_peak_cm_s.toFixed(1)+' cm/s');
    metric('PWM 限速帧',r.clipped_frames+' 帧');
    metric('末 3 s 深差 RMS',r.depth_tail_cm.toFixed(2)+' cm');
    metric('末 3 s 航向 RMS',r.yaw_tail_deg.toFixed(2)+'°');
    metric('峰值深差',r.depth_peak_cm.toFixed(2)+' cm');
    metric('峰值航向误差',r.yaw_peak_deg.toFixed(2)+'°');
    metric('末 3 s 均频',r.tail_hz.toFixed(2)+' Hz');
    metric(r.network?'垂向力需求限幅':r.online?'拍频需求限幅':'升力限幅',r.force_limited_pct.toFixed(1)+'%');
    if(!r.online)metric('末帧配平',r.tail_trim_mn.toFixed(1)+' mN');
    const support=r.support;
    if(support){
      if(support.recovery_frames)metric('首次基线补偿',support.recovery_first_s.toFixed(2)+' s');
      metric('末段上调余量',support.top_hz.toFixed(3)+' Hz');
      metric('末段下调余量',support.bottom_hz.toFixed(3)+' Hz');
      metric('末段配平贴限',support.at_limit_pct.toFixed(1)+'%');
      const rate=support.depth_slope_cm_s;
      metric('末段深度趋势',rate===null?'压力样本不足':Math.abs(rate)<.005?'0.00 cm/s':
        (rate>0?'沉 ':'浮 ')+Math.abs(rate).toFixed(2)+' cm/s');
      metric('末段俯仰峰峰值',support.pitch_pp_deg===null?'无记录':support.pitch_pp_deg.toFixed(1)+'°');
      if(support.engaged){
        metric('弱支撑修正',support.activation_s.toFixed(2)+' s');
        metric('末帧相对支撑估计',support.relative_end.toFixed(3));
      }
    }
    metric('压力隔离',r.isolated_frames+' 帧');
    if(r.probe){
      const p=r.probe;
      metric('基线漂转',p.baseline_dps.toFixed(2)+' °/s');
      if(r.trial===12){
        metric('K 响应',p.response_dps.toFixed(2)+' °/s');
        metric('辨识滞后',p.lag_s.toFixed(2)+' s');
        metric('留出 RMS',p.test_rms.toFixed(2)+' °/s');
        if(p.previous_session)metric('反序预测 RMS',p.prediction_rms.toFixed(2)+' °/s');
      }
    }
    if(r.lock&&!r.lock.fixed&&!r.lock.network){
      metric(r.lock.online&&!r.lock.updates?'沿用响应初值':'结束增益',r.lock.gain_dps.toFixed(2)+' °/s');
      metric('增益更新',r.lock.updates+' 次');
      metric('偏置',r.lock.bias_dps.toFixed(2)+' °/s');
    }
  }
  function showWindow(w){
    const parts=[];
    if(w){
      parts.push(w.frames+' 帧');
      if(w.range_hz)parts.push([...new Set(w.range_hz.map(v=>v.toFixed(2)))].join(' 至 ')+' Hz');
      if(w.mean_a_deg!=null)parts.push('平均 A 指令 '+w.mean_a_deg.toFixed(2)+'°');
      if(w.estimated_fin_power_w!=null)parts.push('四路鳍舵机估算电功率 '+w.estimated_fin_power_w.toFixed(2)+' W');
      if(w.roll_peak_deg!=null)parts.push('横滚峰值 '+w.roll_peak_deg.toFixed(2)+'°');
      if(w.pitch_peak_deg!=null)parts.push('俯仰峰值 '+w.pitch_peak_deg.toFixed(2)+'°');
      parts.push(w.depth_slope_cm_s==null?'深度趋势不可用':'深度斜率 '+w.depth_slope_cm_s.toFixed(3)+' cm/s');
    }
    display(get('window-result'),parts.join(' · '));
  }
  get('window').oninput=()=>{
    if(run)delete run.interval;
    showWindow(null);
  };
  get('calc').onclick=()=>{
    try{
      run.interval=reviewWindow(data.sessions.get(run.session),get('from').valueAsNumber,get('to').valueAsNumber);
      showWindow(run.interval);
    }catch(e){display(get('window-result'),e.message);}
  };
  function pick(){
    run=data?.report.runs[select.selectedIndex]||null;
    results();
    get('window').hidden=!run?.observed;
    get('from').value=run?.interval?.from_s??'';
    get('to').value=run?.interval?.to_s??'';
    showWindow(run?.interval);
    get('observation').hidden=!run||run.log_enabled===false||!!run.error||!!run.task?.wrist_grasp||![10,11,13,15,16].includes(run.trial);
    get('marker').hidden=forwardTrial(run);
    get('onset').hidden=forwardTrial(run)||![13,15,16].includes(run?.trial);
    get('distance').hidden=!forwardTrial(run);
    const n=run?.evidence;
    get('video').value=n?.video??'';
    get('begin').value=n?.begin_s??'';
    get('end').value=n?.end_s??'';
    get('along').value=n?.along_cm??'';
    get('drift').value=n?.drift_cm??'';
    get('error').value=n?.error_cm??'';
    get('match').checked=!!n?.same_interval;
    get('free').checked=!!n?.contact_free;
  }
  get('log').onchange=async()=>{
    const request=++token,file=get('log').files[0];
    select.replaceChildren();data=null;pick();
    get('export').disabled=select.disabled=true;
    display(get('source'),file?'读取中':'');
    display(get('interruptions'),'');
    if(!file)return;
    try{
      const text=await file.text();
      if(token!==request||!section.isConnected)return;
      data=readWaterLog(text);
      const h=data.report;
      if(h.interruptions.length){
        const last=h.interruptions.at(-1);
        display(get('interruptions'),'停机异常或取消事件 '+h.interruptions.length+' 条 · 最近：'+
          trialName(last.trial)+' · '+(last.state==='failed'?'失败':'取消')+' · '+last.reason);
      }
      display(get('source'),(h.fixture?'合成测试 · ':'')+versions[h.protocol]+(h.protocol===protocol?' · ':' 旧版 · ')+h.device_id+' · 开机 '+h.boot_id+' · '+h.runs.length+
        ' 轮 · '+h.runs.filter(r=>r.error).length+' 轮异常'+(h.sample_capacity_wrapped?' · 环缓存已覆盖早期样本':''));
      for(const r of h.runs)select.add(new Option(option(r)+(r.error?' · 异常':''),r.session));
      select.selectedIndex=h.runs.length-1;
      get('export').disabled=false;
      select.disabled=!h.runs.length;
      pick();
    }catch(e){if(token===request)display(get('source'),e.message);}
  };
  select.onchange=pick;
  get('observation').oninput=()=>{
    if(run?.evidence){delete run.evidence;results();}
  };
  bind(root,'wr-note',async()=>{
    run.evidence=noteEvidence(run,data.sessions.get(run.session).samples,{
      video:get('video').value,contact_free:get('free').checked,same_interval:get('match').checked,
      begin_s:get('begin').valueAsNumber,end_s:get('end').valueAsNumber,along_cm:get('along').valueAsNumber,
      drift_cm:get('drift').valueAsNumber,error_cm:get('error').valueAsNumber
    });
    results();
  });
  bind(root,'wr-export',async()=>{
    const h=data.report,a=document.createElement('a');
    const runs=h.runs.map(r=>({...r,verdict:verdict(r)}));
    a.href=URL.createObjectURL(new Blob([JSON.stringify({...h,runs},null,2)],{type:'application/json'}));
    a.download='R66-'+versions[h.protocol]+'-review-'+h.boot_id+'.json';a.click();
    setTimeout(()=>URL.revokeObjectURL(a.href),1000);
  });
}
