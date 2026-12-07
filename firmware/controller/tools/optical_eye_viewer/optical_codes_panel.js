(function(root){
  'use strict';
  const reasons={sample_rate_low:'采样率不足，无法可靠分离频率',metadata_stale:'灯光模式信息已过期，等待重新确认',unsupported_profile:'主板灯光频率配置不受支持',waiting:'等待光学眼采样',warming_up:'正在积累采样，保持光照稳定',stale:'采样已过期，等待新的数据',restarted:'主板已重启，重新积累采样',sample_gap:'采样有中断，等待连续数据',sequence_gap:'采样帧不连续，等待完整数据',saturated:'信号饱和，请减弱光照；当前不判断灯光 ID',fit_failed:'采样不足以分离频率，请保持光照稳定',decode_error:'识别数据异常，等待下一窗口'};
  const fmt=(value,digits=2)=>Number.isFinite(value)?value.toFixed(digits):'—';
  const compact=value=>Number.isFinite(value)?String(Number(value.toFixed(3))):'—';
  function configFor(live,eye){
    const config=live?.codes||{},ids=config.eyes?.[eye]?.ids||[];
    return {window:Number.isFinite(config.window_s)&&config.window_s>0?config.window_s:4,interval:Number.isFinite(config.update_interval_ms)&&config.update_interval_ms>0?config.update_interval_ms:500,
      frequencies:[0,1].map(index=>{const hz=config.frequencies_hz?.[index]??ids.find(id=>id.id===index+1)?.frequency_hz;return Number.isFinite(hz)&&hz>0?hz:[3,7][index];})};
  }
  function stateFor(live,eye,fresh){
    let result=live?.codes?.eyes?.[eye]||{valid:false,reason:'waiting'};
    if(!fresh&&(result.valid||Number.isFinite(result.frame_age_ms)))result={valid:false,reason:'stale'};
    const valid=Boolean(result.valid),ids=valid&&Array.isArray(result.ids)?result.ids:[];
    return {valid,reason:result.reason,status:valid?`正在识别 · ${result.samples||0} 帧 / ${fmt(result.seconds,1)} 秒 · 两种频率独立判断`:reasons[result.reason]||'等待有效识别结果',ids:[1,2].map(id=>ids.find(item=>item.id===id)||null)};
  }
  function drawPosition(canvas,item,color){
    const box=canvas.getBoundingClientRect(),w=box.width,h=box.height,dpr=root.devicePixelRatio||1;
    if(w<1||h<1)return;
    if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);}
    const c=canvas.getContext('2d'),cx=w/2,cy=h/2,r=Math.min(w,h)/2-9,s=r/Math.SQRT2;
    c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);c.beginPath();c.arc(cx,cy,r,0,Math.PI*2);c.fillStyle='#f4f8fa';c.fill();c.strokeStyle='#d8e3e9';c.lineWidth=1;c.stroke();
    c.beginPath();c.moveTo(cx-r,cy);c.lineTo(cx+r,cy);c.moveTo(cx,cy-r);c.lineTo(cx,cy+r);c.stroke();
    if(item?.present&&Number.isFinite(item.u)&&Number.isFinite(item.v)){
      const x=cx+item.u*s,y=cy-item.v*s;c.beginPath();c.moveTo(cx,cy);c.lineTo(x,y);c.strokeStyle=color;c.stroke();c.beginPath();c.arc(x,y,5,0,Math.PI*2);c.fillStyle=color;c.fill();
    }else{c.font='11px "Segoe UI","Microsoft YaHei",sans-serif';c.textAlign='center';c.fillStyle='#81939e';c.fillText('—',cx,cy+4);}
  }
  function render(live,eye,fresh){
    const state=stateFor(live,eye,fresh),config=configFor(live,eye),get=id=>root.document.getElementById(id);
    if(!get('codes-status'))return;
    get('codes-status').textContent=state.status;
    if(get('codes-window-tag'))get('codes-window-tag').textContent=`频率 ID · ${compact(config.window)} 秒窗口`;
    if(get('codes-window-note'))get('codes-window-note').textContent=`使用最近 ${compact(config.window)} 秒识别两种闪光频率，每 ${compact(config.interval/1000)} 秒更新；圆点为感光面归一化光强分布，尚未标定为光源角度。这里只读显示，不控制测试灯。`;
    state.ids.forEach((item,index)=>{
      const id=index+1,detected=Boolean(item?.present),badge=get(`code-state-${id}`);
      if(get(`code-title-${id}`))get(`code-title-${id}`).textContent=`灯 ${id} · ${compact(config.frequencies[index])} Hz`;
      if(get(`code-frequency-${id}`))get(`code-frequency-${id}`).textContent=`${compact(config.frequencies[index])} Hz 分量幅度 · 四象限合计`;
      badge.textContent=state.valid?(detected?'已检测':'未检测'):(state.reason==='saturated'?'饱和':state.reason==='stale'?'数据过期':'等待');badge.classList.toggle('detected',detected);
      get(`code-amplitude-${id}`).textContent=`${fmt(item?.sum_amplitude_v*1000)} mV`;
      get(`code-quadrants-${id}`).textContent=Array.isArray(item?.amplitude_abcd_v)?item.amplitude_abcd_v.map((v,q)=>`${'ABCD'[q]} ${fmt(v*1000)}`).join(' · ')+' mV':'A / B / C / D：—';
      get(`code-uv-${id}`).textContent=detected?`u ${fmt(item.u,3)} · v ${fmt(item.v,3)}`:'u — · v —';
      drawPosition(get(`code-position-${id}`),item,index===0?'#247bd1':'#d77c28');
    });
  }
  const api={stateFor,configFor,render};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  else root.OpticalCodesPanel=api;
})(typeof window!=='undefined'?window:this);
