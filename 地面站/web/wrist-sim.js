import {fields as water} from './water-package.js';

export const schema = 'dumbo-v1-wrist-preview/v1';
export const modes = {fin:'纯鳍', depth:'定深助推', grip:'抓取保持', bench:'台架波形'};
export const curves = {linear:'线性', sine:'半余弦', smooth:'平滑三次'};
export const fields = {
  enter:['偏深触发 / cm',3,30,.1,16], reset:['复位误差 / cm',.5,29,.1,2],
  confirm:['确认时间 / ms',150,2000,10,350], brake:['上浮禁入 / cm/s',.5,8,.1,2.5],
  close:['收缩 / ms',250,1500,1,300], hold:['收端停留 / ms',0,1000,1,150],
  open:['释放 / ms',300,4000,1,1600], interval:['复展后间隔 / ms',200,10000,1,1500],
  limit:['每轮最多 / 次',1,3,1,1],
  offset:['初始深差 / cm',-20,30,.1,16], load:['水中净重 / mN',40,130,1,70],
  mass:['等效质量 / kg',.5,3,.01,1], finGain:['鳍升力倍率',.5,1.3,.01,1],
  wristGain:['腕力倍率',0,3,.01,1], recoil:['回程阻力倍率',0,4,.01,1],
  kp:water.depth_kp, ki:water.depth_ki, kd:water.depth_kd,
  hz:['拍频 / Hz',.02,5,.01,.5], release:['释放占运动段 / %',5,95,.1,67],
  holdA:['展端停留 / ms',0,40000,1,200], holdB:['收端停留 / ms',0,40000,1,150],
  a:['展端 A / μs',500,2500,1,1500], b:['收端 B / μs',500,2500,1,2200],
  gripDelay:['合拢起点 / ms',0,3000,1,500], gripClose:['合拢用时 / ms',250,3000,1,545],
  liftDelay:['起升相对 t50 / ms',-500,3000,1,300],
};
export const defaults = Object.freeze({schema,mode:'depth',curve:'linear',
  ...Object.fromEntries(Object.entries(fields).map(([k,f])=>[k,f[4]]))});

export function validate(p) {
  if (p?.schema!==schema || Object.keys(p).length!==Object.keys(defaults).length ||
      typeof p.mode!=='string' || !Object.hasOwn(modes,p.mode) ||
      typeof p.curve!=='string' || !Object.hasOwn(curves,p.curve))
    throw Error('仅接受 V1 腕部仿真参数，不能使用池试任务包');
  for (const [key,[name,min,max,step]] of Object.entries(fields)) {
    const n=p[key];
    if (!Number.isFinite(n) || n<min || n>max || Math.abs(n/step-Math.round(n/step))>1e-6)
      throw Error(name+'：范围 '+min+' 至 '+max+'，步长 '+step);
  }
  if (p.reset+1>p.enter+1e-6) throw Error('复位误差须比触发值至少小 1 cm');
  if (p.close>=p.open) throw Error('定深时收缩必须快于释放');
  if (p.a===p.b) throw Error('台架端点不能重合');
  if (p.holdA+p.holdB>800/p.hz+1e-6) throw Error('两端停留合计不能超过周期的 80%');
  if (p.gripDelay+p.gripClose/2+p.liftDelay<0) throw Error('起升时刻不能早于预演起点');
  return p;
}

export const step=.005, columns=['error_cm','down_cm_s','command','position','fin_hz',
  'phase','inhibit_mask','strokes','fin_mN','wrist_mN'];
const width=columns.length;
export function simulator(bytes) {
  // Zig's WASI runtime initializes its stack guard with random_get.
  const {exports:e}=new WebAssembly.Instance(new WebAssembly.Module(bytes), {
    wasi_snapshot_preview1:{random_get:(addr,n)=>{
      crypto.getRandomValues(new Uint8Array(e.memory.buffer,addr,n));
      return 0;
    }}
  });
  e._initialize?.();
  return function run(p,enable=p.mode==='depth') {
    validate(p);
    if (!['fin','depth'].includes(p.mode) || (enable && p.mode!=='depth'))
      throw Error('非定深模式不能调用助推');
    const n=e.wrist_simulate(+enable,p.offset,p.load,p.finGain,p.wristGain,p.recoil,p.mass,
      p.enter,p.reset,p.brake,p.confirm,p.close,p.hold,p.open,p.interval,p.limit,p.kp,p.ki,p.kd);
    if (n!==4001) throw Error(({'-1':'组合超出控制器范围','-2':'联锁中止','-3':'深度越界'})[n] || '仿真版本不匹配');
    // A second call reuses the same C buffer. Keep the reference run independent.
    const rows=new Float32Array(e.memory.buffer,e.wrist_trace(),n*width).slice();
    let sum=0,lastOutside=-1,first=null,impulse=0,overshoot=0;
    for (let i=0;i<n;i++) {
      const j=i*width, z=rows[j];
      if (!Number.isFinite(z)) throw Error('深度仿真出现非有限值');
      if (Math.abs(z)>2) lastOutside=i;
      if (first===null && rows[j+7]) first=i*step;
      if (i) sum+=Math.abs(z);
      overshoot=Math.max(overshoot,p.offset<0?z:-z);
      impulse+=rows[j+9]*step;
    }
    // Require at least one full second of evidence in the band, through the end.
    const settled=lastOutside+1<=n-1-1/step ? (lastOutside+1)*step : null;
    return {rows,n,first,settled,impulse,overshoot,mae:sum/(n-1),end:rows[(n-1)*width],strokes:rows[(n-1)*width+7]};
  };
}

export function bench(p) {
  validate(p);
  const period=1000/p.hz, active=period-p.holdA-p.holdB, open=active*p.release/100, close=active-open;
  function value(ms) {
    const t=ms%period-p.holdA;
    const x=t<=0?0:t<close?t/close:t<close+p.holdB?1:(active+p.holdB-t)/open;
    return p.curve==='linear'?x:p.curve==='sine'?(1-Math.cos(Math.PI*x))/2:x*x*(3-2*x);
  }
  return {period,open,close,value};
}

export function grip(p) {
  validate(p);
  const t50=p.gripDelay+p.gripClose/2, lift=t50+p.liftDelay, end=p.gripDelay+p.gripClose;
  return {t50,lift,end,until:Math.max(lift,end)+2000,
    value:ms=>Math.max(0,Math.min(1,(ms-p.gripDelay)/p.gripClose))};
}
