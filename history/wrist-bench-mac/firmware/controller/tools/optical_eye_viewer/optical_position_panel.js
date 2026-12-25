(function(root){
  'use strict';
  const DEFAULT_WARNING='未标定；需大致正对灯对，倾斜会混入距离。';
  const reasons={sample_rate_low:'采样率不足，无法可靠分离频率',metadata_stale:'灯光模式信息已过期，等待重新确认',unsupported_profile:'主板灯光频率配置不受支持',waiting:'等待双灯方向数据',warming_up:'正在积累双灯采样',stale:'数据已过期，等待新的采样',offline:'采样中断，等待重新连接',wrong_eye:'当前眼板没有双灯几何结果',saturated:'信号饱和，不能估算位置',need_both_ids:'需要同时检测到两种灯光 ID',both_ids_required:'需要同时检测到两种灯光 ID',missing_id:'未同时识别两种灯光 ID',ids_missing:'未同时识别两种灯光 ID',code_invalid:'双灯识别暂不可用',direction_invalid:'方向响应无效，需要调整光照或标定',dead_zone:'角度响应处于死区，需要调整位置或标定',deadzone:'角度响应处于死区，需要调整位置或标定',insufficient_response:'角度响应不足，需要标定',response_too_small:'角度响应不足，需要标定',ambiguous:'方向响应存在歧义，不能估算位置',ill_conditioned:'两灯方向过于接近，距离估算不可靠',small_separation:'双灯张角太小，距离估算不可靠',separation_too_small:'双灯张角太小，距离估算不可靠',invalid_geometry:'几何条件不足，不能估算位置',out_of_range:'超出模型可用范围',unsupported_model:'当前模型不适用于本面板',invalid_result:'模型结果无效，等待有效数据',needs_calibration:'角度响应不足，需要标定'};
  Object.assign(reasons,{invalid_baseline:'设计灯间距参数无效',need_two_ids:'需要同时检测到两种灯光 ID',invalid_direction:'方向响应无效，需要调整光照或标定',center_ambiguous:'位于孔径中心死区，角度无法唯一反演',outside_model:'角度响应超出名义模型范围，需要标定',non_unique:'方向存在多个几何解，不能估算位置',near_field_outside_model:'距离过近，孔径模型不适用，请拉远测试',sample_gap:'采样有中断，等待连续双灯数据',sequence_gap:'采样帧不连续，等待完整数据',restarted:'主板已重启，重新积累采样',fit_failed:'双灯频率分离失败，等待稳定采样',decode_error:'双灯识别数据异常，等待下一窗口'});
  reasons.ill_conditioned='单灯角度响应病态，位置估算不可靠';
  const fmt=(n,digits=1)=>Number.isFinite(n)?n.toFixed(digits):'—';
  function stateFor(live,eye,fresh){
    const estimate=live?.position_estimate;
    let reason=estimate?.reason||'waiting',valid=Boolean(estimate?.valid);
    if(estimate&&(estimate.eye??0)!==eye){valid=false;reason='wrong_eye';}
    else if(estimate&&!fresh){valid=false;reason='stale';}
    else if(valid&&estimate.model!=='nominal_air_equal_range'){valid=false;reason='unsupported_model';}
    else if(valid&&(!Array.isArray(estimate.xyz_mm)||estimate.xyz_mm.length!==3||!estimate.xyz_mm.every(Number.isFinite)||estimate.xyz_mm[2]<=0||!Number.isFinite(estimate.distance_mm)||estimate.distance_mm<=0||!Number.isFinite(estimate.separation_deg)||estimate.separation_deg<=0||estimate.separation_deg>=180||!Number.isFinite(estimate.baseline_mm)||estimate.baseline_mm<=0)){valid=false;reason='invalid_result';}
    return {valid,reason,status:valid?'双灯中点 · 当前几何模型估算':reasons[reason]||'几何解不可用；角度响应可能不足，需进一步标定',xyz:valid?estimate.xyz_mm.slice():null,distance:valid?estimate.distance_mm:null,separation:valid?estimate.separation_deg:null,baseline:Number.isFinite(estimate?.baseline_mm)?estimate.baseline_mm:null,warning:DEFAULT_WARNING};
  }
  function niceAxis(value){const power=10**Math.floor(Math.log10(value));return Math.ceil(value/power)*power;}
  function draw(canvas,state){
    const box=canvas.getBoundingClientRect(),w=box.width,h=box.height,dpr=root.devicePixelRatio||1;
    if(w<1||h<1)return;
    if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);}
    const c=canvas.getContext('2d'),cx=w/2,cy=h*.64,span=Math.min(w*.38,h*.55),axis=state.valid?niceAxis(Math.max(...state.xyz.map(Math.abs),1)*1.15):100;
    const project=([x,y,z])=>[cx+(x-y)*.707*span/axis,cy+(x+y)*.35*span/axis-z*.85*span/axis];
    c.setTransform(dpr,0,0,dpr,0,0);c.clearRect(0,0,w,h);c.font='11px "Segoe UI","Microsoft YaHei",sans-serif';c.lineWidth=1.2;c.textAlign='center';
    for(const [vector,label,color] of [[[axis,0,0],'X 右','#b7714b'],[[0,axis,0],'Y 上','#54847d'],[[0,0,axis],'Z 前','#567fa6']]){
      const [x,y]=project(vector);c.strokeStyle=color;c.beginPath();c.moveTo(cx,cy);c.lineTo(x,y);c.stroke();c.fillStyle=color;c.fillText(label,x+(x-cx)*.08,y+(y-cy)*.08+4);
    }
    c.fillStyle='#78909d';c.fillText('光学眼',cx,cy+18);
    if(state.valid){
      const [x,y]=project(state.xyz),floor=project([state.xyz[0],state.xyz[1],0]);c.setLineDash([3,3]);c.strokeStyle='#729cac';c.beginPath();c.moveTo(cx,cy);c.lineTo(...floor);c.lineTo(x,y);c.stroke();c.setLineDash([]);c.strokeStyle='#087b7c';c.beginPath();c.moveTo(cx,cy);c.lineTo(x,y);c.stroke();c.fillStyle='#087b7c';c.beginPath();c.arc(x,y,5,0,Math.PI*2);c.fill();c.textAlign=x>w*.65?'right':'left';c.fillText('双灯中点',x+(x>w*.65?-9:9),y-7);
    }else{c.fillStyle='#7e919d';c.textAlign='center';c.fillText('暂无有效位置',cx,20);}
    return axis;
  }
  function render(live,eye,fresh){
    const state=stateFor(live,eye,fresh),get=id=>root.document.getElementById(id);
    if(!get('position-status'))return;
    get('position-status').textContent=state.status;
    ['x','y','z'].forEach((name,index)=>{get(`position-${name}`).textContent=fmt(state.xyz?.[index]);});
    get('position-distance').textContent=fmt(state.distance);
    get('position-geometry').textContent=`灯间距 ${fmt(state.baseline,2)} mm · 双灯张角 ${fmt(state.separation,2)}°`;
    get('position-warning').textContent=state.warning;
    const axis=draw(get('position-model'),state);
    get('position-scale').textContent=state.valid?`示意坐标轴长 ${fmt(axis,0)} mm · 自动缩放 · 无历史外推`:'示意坐标轴 · 当前无有效点';
  }
  const api={stateFor,render};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  else root.OpticalPositionPanel=api;
})(typeof window!=='undefined'?window:this);
