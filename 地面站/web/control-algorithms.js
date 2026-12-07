/* Mirrors pure firmware controller; parity-tested against compiled C. */
(function(root){
  const clip=(v,l,h)=>Math.min(h,Math.max(l,v)),wrap=v=>v-360*Math.round(v/360);
  const reset=()=>({integral:[0,0,0],previous_rate:[0,0,0],derivative:[0,0,0],target:[0,0,0],p:[0,0,0],i:[0,0,0],d:[0,0,0],ff:[0,0,0],initialized:false});
  function step(c,s,dt,rpy,rate,yawError,saturated){
    if(!c.controller_id)return [c.kp_roll*(c.target_roll_deg-rpy[0])-c.kd_roll*rate[0],c.kp_pitch*(c.target_pitch_deg-rpy[1])-c.kd_pitch*rate[1],c.kp_yaw*yawError+c.kd_yaw*(c.yaw_rate_dps-rate[2])];
    if(dt<=0||dt>.2){Object.assign(s,reset());dt=.02;}
    const errorAngle=[wrap(c.target_roll_deg-rpy[0]),c.target_pitch_deg-rpy[1],yawError],alpha=dt/(dt+1/(2*Math.PI*c.d_filter_hz));
    const out=[0,0,0];
    for(let j=0;j<3;j++){
      const target=c.controller_id===1?c.rate_target_dps[j]:c.angle_p[j]*errorAngle[j]+(j===2?c.yaw_rate_dps:0);
      s.target[j]=clip(target,-c.rate_limit_dps,c.rate_limit_dps);
      const error=s.target[j]-rate[j],derivative=s.initialized?-(rate[j]-s.previous_rate[j])/dt:0;
      s.derivative[j]+=alpha*(derivative-s.derivative[j]);s.previous_rate[j]=rate[j];
      s.p[j]=c.rate_p[j]*error;s.d[j]=c.rate_d[j]*s.derivative[j];s.ff[j]=c.rate_ff[j]*s.target[j];
      const candidate=clip(s.integral[j]+c.rate_i[j]*error*dt,-c.rate_imax[j],c.rate_imax[j]),sum=s.p[j]+candidate+s.d[j]+s.ff[j];
      const unwind=candidate*s.integral[j]>=0&&Math.abs(candidate)<Math.abs(s.integral[j]);
      if((!saturated&&Math.abs(sum)<=c.control_limit_us)||unwind)s.integral[j]=candidate;
      s.integral[j]=clip(s.integral[j],-c.rate_imax[j],c.rate_imax[j]);s.i[j]=s.integral[j];
      out[j]=clip(s.p[j]+s.i[j]+s.d[j]+s.ff[j],-c.control_limit_us,c.control_limit_us);
    }s.initialized=true;return out;
  }
  function wave(c,p){if(!c.waveform_id)return Math.sin(p);let t=p/(2*Math.PI)+.25;t-=Math.floor(t);return t<c.stroke_fraction?-1+2*t/c.stroke_fraction:1-2*(t-c.stroke_fraction)/(1-c.stroke_fraction);}
  function mix(c,phase,amplitude,correction){const [roll,pitch,yaw]=correction,common=c.bias_us+pitch,p=c.phase_deg.map(x=>phase+x*Math.PI/180);
    return [-common+yaw+c.twist_us*wave(c,p[0]+Math.PI/2),(amplitude-roll)*wave(c,p[1]),common+yaw-c.twist_us*wave(c,p[2]+Math.PI/2),-(amplitude+roll)*wave(c,p[3])].map((v,i)=>v*c.logical_gain[i]);}
  const value={reset,step,wave,mix};root.ControlAlgorithms=value;if(typeof module!=='undefined')module.exports=value;
})(typeof window==='undefined'?globalThis:window);
