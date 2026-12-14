/* Kinematic preview of the bounded firmware generator; no hydrodynamics. */
(function(root){
  'use strict';
  const wrap=x=>x-360*Math.round(x/360);
  const clip=(x,lo,hi)=>Math.min(hi,Math.max(lo,x));
  if(typeof module!=='undefined'){require('./parameter-defaults.js');root.ControlAlgorithms=require('./control-algorithms.js');}
  if(typeof module!=='undefined')root.UnifiedMotion=require('./unified-motion.js');
  const defaults=()=>structuredClone(root.ParameterDefaults);

  function rotation(rpy){const [a,b,d]=rpy.map(v=>v*Math.PI/180),ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b),cd=Math.cos(d),sd=Math.sin(d);return [[cd*cb,cd*sb*sa-sd*ca,cd*sb*ca+sd*sa],[sd*cb,sd*sb*sa+cd*ca,sd*sb*ca-cd*sa],[-sb,cb*sa,cb*ca]];}
  function begin(config){return {config:{...defaults(),...structuredClone(config)},controller:root.ControlAlgorithms.reset(),time:0,phase_rad:0,current_frequency_hz:config.frequency_hz,ramp:0,output_us:config.center_us.map((v,i)=>v+(config.trim_us?.[i]||0)),logical_us:[0,0,0,0],correction_us:[0,0,0],saturated:false,heading_valid:false,target_yaw_deg:0,yaw_error_deg:0,inertial_valid:false,inertial_window_ready:false,mean_az:0,inertial_vz:0,inertial_z:0,vertical_correction_us:0};}
  function setFrequency(s,target){if(!Number.isFinite(target)||target<=0)return false;s.config.frequency_hz=target;return true;}
  function advance(s,dt,rpy=[0,0,0],rate=[0,0,0]){
    const c=s.config;s.current_frequency_hz=c.frequency_hz;
    s.time+=dt;s.phase_rad=(s.phase_rad+2*Math.PI*c.frequency_hz*dt)%(2*Math.PI);s.ramp=1;const wasSaturated=s.saturated;s.saturated=false;
    if(c.stabilize){
      if(!s.heading_valid){s.target_yaw_deg=rpy[2];s.heading_valid=true;}
      else s.target_yaw_deg=wrap(s.target_yaw_deg+wrap(c.yaw_rate_dps*dt));
      s.yaw_error_deg=wrap(s.target_yaw_deg-rpy[2]);
    }else s.heading_valid=false;
    const raw=c.stabilize?root.ControlAlgorithms.step(c,s.controller,dt,rpy,rate,s.yaw_error_deg,wasSaturated):[0,0,0];

    s.correction_us=raw;
    s.vertical_correction_us=c.stabilize&&c.inertial_assist&&s.inertial_valid&&s.inertial_window_ready?-c.kz_position*s.inertial_z-c.kz_velocity*s.inertial_vz-c.kz_accel*s.mean_az:0;
    let amplitude=c.amplitude_us+s.vertical_correction_us;
    if(c.stabilize&&c.inertial_assist&&amplitude<0){amplitude=0;s.saturated=true;}
    s.logical_us=root.ControlAlgorithms.mix(c,s.phase_rad,amplitude,raw);
    for(let i=0;i<4;i++){const ch=c.channel[i],target=c.center_us[ch]+c.trim_us[ch]+c.direction[i]*s.logical_us[i],center=c.center_us[ch]+c.trim_us[ch],span=Math.min(c.pwm_half_span_us[i],center-c.min_us[ch],c.max_us[ch]-center),bounded=clip(target,center-span,center+span);s.saturated||=bounded!==target;s.output_us[ch]=bounded;}
    return s;
  }

  function angles(pulses,c,usPerDeg=1000/90){
    const a={};['A1','B1','A2','B2'].forEach((k,i)=>{const ch=c.channel[i];a[k]=Number.isFinite(pulses?.[ch])?(pulses[ch]-c.center_us[ch]-(c.trim_us?.[ch]||0))*c.direction[i]*(i%2?(c.flap_total_deg??120)/2:90)/(c.pwm_half_span_us?.[i]||1000):0;});
    const spare=[0,1,2,3,4].find(i=>!c.channel.includes(i));
    a.W=Number.isFinite(pulses?.[spare])?(pulses[spare]-c.center_us[spare]-(c.trim_us?.[spare]||0))/usPerDeg:0;return a;
  }
  const unifiedAngles=(q,phase)=>root.UnifiedMotion.angles(q,phase);
  const value={defaults,rotation,begin,advance,setFrequency,angles,unifiedAngles,clip};root.MotionMath=value;if(typeof module!=='undefined')module.exports=value;
})(typeof window==='undefined'?globalThis:window);
