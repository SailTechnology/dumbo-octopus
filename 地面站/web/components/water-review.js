import {bind} from '../api.js';
import {readWaterLog,verdict,noteEvidence,wrists,protocol,versions} from '../water-review.js';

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
  const option=r=>'#'+r.session+' · '+(wrists[r.wrist]||'未知')+' · '+(trialName(r.trial)||'异常会话');
  const display=(el,value)=>{el.textContent=value;};
  function results(){
    const r=run;
    const metrics=get('metrics');
    metrics.replaceChildren();
    display(get('status'),r?verdict(r):'');
    get('status').classList.toggle('review-alert',!!r&&(!!r.error||/超标|冲突|未持续|后退|不足|贴限|余量小|仍在/.test(verdict(r))));
    if(!r)return;
    function metric(name,value){
      const term=document.createElement('dt'),desc=document.createElement('dd'),group=document.createElement('div');
      display(term,name);display(desc,value);
      group.append(term,desc);metrics.append(group);
    }
    const t=r.depth_trace;
    if(r.task){
      const p=r.task;
      metric('放置 / 运行',(p.wait_ms/1000)+' / '+p.run_s+' s');
      metric('下限 / 起拍 / 上限',[p.min_hz,p.start_hz,p.max_hz].join(' / ')+' Hz');
      metric('A / B 半幅',p.a_deg+'° / '+p.b_deg+'°');
      metric('深度 PID',[p.depth_kp,p.depth_ki,p.depth_kd].join(' / '));
      if(r.trial===15)metric('航向 PD · 限幅',p.yaw_kp+' / '+p.yaw_kd+' · '+p.yaw_pct+'%');
      if(r.trial===11)metric('推进比例',p.forward_pct+'%');
    }
    if(r.imu){
      const a=r.imu;
      metric('有效加速度样本',a.distinct+' / '+a.frames);
      metric('IMU 饱和计数增量',a.saturation_increase+' 次');
      if(a.distinct){
        metric('线加速度模峰值',a.peak_mps2.toFixed(2)+' m/s²');
        metric('垂向加速度绝对峰值',a.vertical_peak_mps2.toFixed(2)+' m/s²');
      }
    }
    if(r.lock?.fixed){
      metric('固定标称增益',r.lock.gain_dps.toFixed(2)+' °/s');
      metric('首次锁航反馈',r.lock.first_observed_s.toFixed(2)+' s');
      const d=r.disturbance;
      metric('横滚峰值',d.roll_peak_deg.toFixed(1)+'°');
      metric('横滚 ≥20° 告警',d.roll_frames+' 帧');
      metric('俯仰峰值',d.pitch_peak_deg.toFixed(1)+'°');
      metric('深差 >8 cm',d.depth_frames+' 帧');
      metric('升沉速度峰值',d.heave_peak_cm_s.toFixed(1)+' cm/s');
      metric('升沉速度 >10 cm/s',d.heave_frames+' 帧');
      metric('航向偏差 >30°',d.course_frames+' 帧');
      metric('回正响应告警',d.recovery_warning_frames+' 帧');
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
    if(r.error)return;
    if(r.wrist===2)metric(r.direct?'额外侵入预算':'板端额外侵入上界',r.w4_extra_um===null?'旧版未记录':(r.w4_extra_um/1000).toFixed(3)+' mm');
    if(r.direct)metric('锁航方式',wrists[r.wrist]+'直启');
    metric('峰值升沉速度',r.heave_peak_cm_s.toFixed(1)+' cm/s');
    metric('扰动越界帧',r.excursion_frames+' 帧');
    metric('PWM 限速帧',r.clipped_frames+' 帧');
    metric('末 3 s 深差 RMS',r.depth_tail_cm.toFixed(2)+' cm');
    metric('末 3 s 航向 RMS',r.yaw_tail_deg.toFixed(2)+'°');
    metric('峰值深差',r.depth_peak_cm.toFixed(2)+' cm');
    metric('峰值航向误差',r.yaw_peak_deg.toFixed(2)+'°');
    metric('末 3 s 均频',r.tail_hz.toFixed(2)+' Hz');
    metric('升力限幅',r.force_limited_pct.toFixed(1)+'%');
    metric('末帧配平',r.tail_trim_mn.toFixed(1)+' mN');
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
    if(r.lock&&!r.lock.fixed){
      metric('结束增益',r.lock.gain_dps.toFixed(2)+' °/s');
      metric('增益更新',r.lock.updates+' 次');
      metric('偏置',r.lock.bias_dps.toFixed(2)+' °/s');
    }
  }
  function pick(){
    run=data?.report.runs[select.selectedIndex]||null;
    results();
    get('observation').hidden=!run||!!run.error||![10,11,13,15].includes(run.trial);
    get('marker').hidden=run?.trial===11;
    get('onset').hidden=![13,15].includes(run?.trial);
    get('distance').hidden=run?.trial!==11;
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
