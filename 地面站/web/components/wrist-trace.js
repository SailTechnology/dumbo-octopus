// Responsive, shared time base for the depth and actuator traces.
export const colors={depth:'#00776a',fin:'#4969a2',wrist:'#b04c21',mark:'#995b1a'};
export function plot(canvas, {seconds,series,marks=[],band=false,unit},cursor) {
  const {width:w,height:h}=canvas.getBoundingClientRect();
  if (!w || !h) return;
  const ratio=window.devicePixelRatio || 1;
  canvas.width=Math.round(w*ratio);
  canvas.height=Math.round(h*ratio);
  const c=canvas.getContext('2d');
  c.scale(ratio,ratio);
  const left=44,right=w-16,top=15,bottom=h-27;
  let min=0,max=0;
  for (const line of series) {
    for (const v of line.values) { min=Math.min(min,v); max=Math.max(max,v); }
  }
  if (band) { min=Math.min(min,-2); max=Math.max(max,2); }
  if (unit==='%') max=100;
  if (unit==='μs') min=Math.min(...series[0].values);
  for (const m of marks) if (m.y!==undefined) max=Math.max(max,m.y);
  const delta=(max-min || 1)/4;
  const scale=10**Math.floor(Math.log10(delta));
  const dy=[1,2,2.5,5,10].find(n=>n*scale>=delta)*scale;
  min=Math.floor(min/dy)*dy;
  max=Math.ceil(max/dy)*dy;
  if (max===min) max+=dy;
  const x=t=>left+t/seconds*(right-left);
  const y=v=>top+(max-v)/(max-min)*(bottom-top);
  function line(x0,y0,x1,y1,color) {
    c.strokeStyle=color;c.lineWidth=1;c.beginPath();c.moveTo(x0,y0);c.lineTo(x1,y1);c.stroke();
  }
  c.font='12px system-ui'; c.textAlign='right'; c.textBaseline='middle';
  if (band) {
    c.fillStyle='#e4f5ed';
    c.fillRect(left,y(2),right-left,y(-2)-y(2));
  }
  c.fillStyle='#506875';
  for (let i=0;i<=Math.round((max-min)/dy);i++){
    const v=min+i*dy;
    line(left,y(v),right,y(v),v===0?'#a5b9bd':'#dde7ea');
    c.fillText(String(+v.toFixed(2)),left-7,y(v));
  }
  const ticks=w<460?4:8;
  for (let i=0;i<=ticks;i++) {
    const t=seconds*i/ticks;
    c.textAlign=i===ticks?'right':'center';
    c.fillText(String(+t.toFixed(2))+(i===ticks?' s':''),x(t),h-11);
    if (i!==0 && i!==ticks) line(x(t),top,x(t),bottom,'#ebf0f1');
  }
  c.setLineDash([4,4]);
  for (const m of marks) {
    if (m.y!==undefined) line(left,y(m.y),right,y(m.y),colors.mark);
    else line(x(m.t),top,x(m.t),bottom,m.color||colors.mark);
  }
  for (const {color,values,dashed} of series) {
    c.strokeStyle=color; c.lineWidth=2.2; c.beginPath();
    c.setLineDash(dashed?[6,4]:[]);
    values.forEach((v,i)=>c.lineTo(x(i*seconds/(values.length-1)),y(v)));
    c.stroke();
  }
  c.setLineDash([]);
  if (cursor!=null) {
    const at=x(cursor);
    line(at,top,at,bottom,'#354954');
    for (const {color,values} of series) {
      const i=Math.round(cursor/seconds*(values.length-1));
      c.fillStyle=color;c.beginPath();c.arc(at,y(values[i]),3.8,0,2*Math.PI);c.fill();
    }
  }
}

export function timeAt(event,seconds) {
  const rect=event.currentTarget.getBoundingClientRect();
  return seconds*Math.max(0,Math.min(1,(event.clientX-rect.left-44)/(rect.width-60)));
}
