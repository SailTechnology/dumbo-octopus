/* Kinematic preview of the bounded firmware generator; no hydrodynamics. */
(function(root){
  'use strict';
  const clip=(x,lo,hi)=>Math.min(hi,Math.max(lo,x));
  const defaults=()=>({stabilize:false,autonomous:false,target_roll_deg:0,target_pitch_deg:0,frequency_hz:.5,frequency_slew_hz_s:.25,amplitude_us:20,twist_us:10,bias_us:0,yaw_rate_dps:0,kp_roll:.8,kd_roll:.25,kp_pitch:.8,kd_pitch:.25,kd_yaw:.25,slew_us_s:150,ramp_s:2,duration_s:15,channel:[0,1,2,3],direction:[1,1,1,1],center_us:[1500,1500,1500,1500,1500],mount_deg:[0,0,0]});
  function rotation(rpy){const [a,b,d]=rpy.map(v=>v*Math.PI/180),ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b),cd=Math.cos(d),sd=Math.sin(d);return [[cd*cb,cd*sb*sa-sd*ca,cd*sb*ca+sd*sa],[sd*cb,sd*sb*sa+cd*ca,sd*sb*ca-cd*sa],[-sb,cb*sa,cb*ca]];}
  function begin(config){return {config:structuredClone(config),time:0,phase_rad:0,current_frequency_hz:config.frequency_hz,ramp:0,output_us:[...config.center_us],logical_us:[0,0,0,0],correction_us:[0,0,0],saturated:false};}
  function setFrequency(s,target){if(!Number.isFinite(target)||target<.1||target>1.5)return false;s.config.frequency_hz=target;return true;}
  function advance(s,dt,rpy=[0,0,0],rate=[0,0,0]){
    const c=s.config,previous=s.current_frequency_hz,difference=c.frequency_hz-previous;
    const transition=Math.min(dt,Math.abs(difference)/c.frequency_slew_hz_s);
    s.current_frequency_hz=previous+clip(difference,-c.frequency_slew_hz_s*dt,c.frequency_slew_hz_s*dt);
    const cycles=(previous+s.current_frequency_hz)*.5*transition+s.current_frequency_hz*(dt-transition);
    s.time+=dt;s.phase_rad=(s.phase_rad+2*Math.PI*cycles)%(2*Math.PI);
    const t=clip(s.time/c.ramp_s,0,1);s.ramp=t*t*(3-2*t);s.saturated=false;
    const raw=c.stabilize?[c.kp_roll*(c.target_roll_deg-rpy[0])-c.kd_roll*rate[0],c.kp_pitch*(c.target_pitch_deg-rpy[1])-c.kd_pitch*rate[1],c.kd_yaw*(c.yaw_rate_dps-rate[2])]:[0,0,0];
    s.correction_us=raw.map(v=>clip(v,-20,20));s.saturated=raw.some(v=>Math.abs(v)>20);
    const [roll,pitch,yaw]=s.correction_us,common=c.bias_us+pitch,left=clip(c.amplitude_us-roll,0,80),right=clip(c.amplitude_us+roll,0,80);
    s.saturated||=left!==c.amplitude_us-roll||right!==c.amplitude_us+roll;
    s.logical_us=[-common+yaw+c.twist_us*Math.cos(s.phase_rad),left*Math.sin(s.phase_rad),common+yaw-c.twist_us*Math.cos(s.phase_rad),-right*Math.sin(s.phase_rad)].map(v=>v*s.ramp);
    for(let i=0;i<4;i++){const ch=c.channel[i],target=c.center_us[ch]+c.direction[i]*s.logical_us[i],bounded=clip(target,1400,1600),step=clip(bounded-s.output_us[ch],-c.slew_us_s*dt,c.slew_us_s*dt);s.saturated||=bounded!==target||Math.abs(bounded-s.output_us[ch])>c.slew_us_s*dt+.001;s.output_us[ch]+=step;}
    return s;
  }
  function angles(pulses,c,usPerDeg=1000/90){
    const a={};['A1','B1','A2','B2'].forEach((k,i)=>{const ch=c.channel[i];a[k]=Number.isFinite(pulses?.[ch])?(pulses[ch]-c.center_us[ch])*c.direction[i]/usPerDeg:0;});
    a.W=Number.isFinite(pulses?.[4])?(pulses[4]-c.center_us[4])/usPerDeg:0;return a;
  }
  const value={defaults,rotation,begin,advance,setFrequency,angles,clip};root.MotionMath=value;if(typeof module!=='undefined')module.exports=value;
})(typeof window==='undefined'?globalThis:window);
