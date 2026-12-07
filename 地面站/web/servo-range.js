'use strict';
(function(root){
  const keys=['min_angle','neutral','max_angle'];
  function bounds(p){
    if(!p||keys.some(k=>!Number.isInteger(p[k]))||p.min_angle>=p.max_angle||p.neutral<p.min_angle||p.neutral>p.max_angle)throw Error('请先读取有效的三点行程参数');
    return {min:-p.min_angle,max:4096-p.max_angle};
  }
  function shift(p,delta){
    const b=bounds(p);
    if(!Number.isInteger(delta)||delta<b.min||delta>b.max)throw Error(`整体偏移范围为 ${b.min}～${b.max}，不能截断行程`);
    return Object.fromEntries(keys.map(k=>[k,p[k]+delta]));
  }
  function symmetric(p){
    bounds(p);const span=Math.min(p.neutral-p.min_angle,p.max_angle-p.neutral);
    if(span<1)throw Error('中位必须位于两个端点之间');
    return {min_angle:p.neutral-span,neutral:p.neutral,max_angle:p.neutral+span};
  }
  const api={bounds,shift,symmetric};root.ServoRange=api;if(typeof module!=='undefined')module.exports=api;
})(typeof window!=='undefined'?window:globalThis);
