(function(root){
  'use strict';
  function position(volts, cal){
    if(!Array.isArray(volts)||volts.length!==4||volts.some(v=>!Number.isFinite(v)))return {valid:false,reason:'invalid'};
    if(volts.some(v=>v<.05||v>2.75))return {valid:false,reason:'saturated'};
    if(!cal?.dark_valid)return {valid:false,reason:'need_dark'};
    const dark=cal.dark_abcd,noise=cal.noise_abcd,gain=cal.gain_abcd||[1,1,1,1];
    if(![dark,noise,gain].every(a=>Array.isArray(a)&&a.length===4&&a.every(Number.isFinite)))return {valid:false,reason:'invalid'};
    let noise2=0,negative=false;
    const signal=volts.map((v,i)=>{const n=noise[i]*gain[i],s=(dark[i]-v)*gain[i];noise2+=n*n;negative ||= s < -Math.max(.005,6*n);return Math.max(0,s);});
    const sum=signal.reduce((a,b)=>a+b,0);
    if(negative)return {valid:false,reason:'negative',signal,sum};
    if(sum<=Math.max(.02,10*Math.sqrt(noise2)))return {valid:false,reason:'weak',signal,sum};
    const [a,b,c,d]=signal;
    return {valid:true,u:(a+b-c-d)/sum,v:(b+c-a-d)/sum,signal,sum};
  }
  function darkReference(frames){
    if(frames.length<64)return {ok:false,reason:'有效帧不足 64，保持遮光后重试'};
    const mean=[0,0,0,0],m2=[0,0,0,0];let n=0;
    for(const f of frames){n++;for(let q=0;q<4;q++){const delta=f.volts[q]-mean[q];mean[q]+=delta/n;m2[q]+=delta*(f.volts[q]-mean[q]);}}
    const sd=m2.map(v=>Math.sqrt(v/(n-1)));
    if(mean.some(v=>v<.2||v>2.6))return {ok:false,reason:'遮光电压不在 0.2–2.6 V，先检查漏光、供电和焊接'};
    if(sd.some(v=>v>.005))return {ok:false,reason:'遮光过程中波动过大，保持稳定后重试'};
    return {ok:true,calibration:{dark_valid:true,dark_abcd:mean,noise_abcd:sd,gain_abcd:[1,1,1,1],source:'本页遮光采集',captured_at:new Date().toISOString()}};
  }
  // Display-only causal filter: never interpolate through an invalid sample or restart.
  // The input and raw voltage data are left untouched. One first sample cannot be
  // distinguished from an impulse; subsequent isolated impulses use a 3-point median.
  function filterPositions(points, options={}){
    const smooth=options.mode==='light',tauUs=40000,maxGapUs=100000;
    let previous=null,window=[],filtered=null;
    const median3=a=>a[0]+a[1]+a[2]-Math.min(...a)-Math.max(...a);
    return points.map(point=>{
      if(!point.valid||![point.u,point.v,point.t_us].every(Number.isFinite)){
        previous=null;window=[];filtered=null;
        return {...point,valid:false,reason:point.reason||'invalid',segmentStart:true};
      }
      const dt=previous?point.t_us-previous.t_us:0;
      const reset=!previous||dt<=0||dt>maxGapUs||point.boot_id!==previous.boot_id;
      if(reset){window=[point,point,point];filtered={u:point.u,v:point.v};}
      else if(smooth){
        window.shift();window.push(point);
        const alpha=1-Math.exp(-dt/tauUs);
        filtered.u+=alpha*(median3(window.map(p=>p.u))-filtered.u);
        filtered.v+=alpha*(median3(window.map(p=>p.v))-filtered.v);
      }
      previous=point;
      return {...point,u:smooth?filtered.u:point.u,v:smooth?filtered.v:point.v,segmentStart:reset};
    });
  }
  const api={position,darkReference,filterPositions};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  else root.OpticalMath=api;
})(typeof window!=='undefined'?window:this);
