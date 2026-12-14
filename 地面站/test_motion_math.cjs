const assert=require('node:assert/strict'),fs=require('node:fs');
const M=require('./web/motion-math.js');
const trace=JSON.parse(fs.readFileSync(process.argv[2],'utf8').replace(/^\uFEFF/,''));
let maxError=0,maxPhaseError=0,maxFrequencyError=0;
for(let scenario=0;scenario<12;scenario++){
  const c=M.defaults();c.controller_id=0;if(scenario>0)c.stabilize=true;
  if(scenario===2)Object.assign(c,{amplitude_us:80,twist_us:60,bias_us:40,slew_us_s:60,center_us:[1550,1500,1500,1500,1500]});
  if(scenario===3){c.channel=[4,3,1,0];c.direction[1]=-1;c.frequency_hz=1.3;}
  if(scenario===5){c.frequency_hz=1.3;c.frequency_slew_hz_s=1;}
  if(scenario===4){c.target_roll_deg=5;c.target_pitch_deg=-3;}
  if(scenario===5){c.target_roll_deg=-4;c.target_pitch_deg=7;}
  if(scenario>=6){c.controller_id=scenario%2?2:1;c.rate_target_dps[0]=15;c.rate_target_dps[1]=-10;
    c.rate_i[0]=.1;c.rate_i[1]=.2;c.rate_d[0]=.02;c.rate_ff[0]=.05;c.target_roll_deg=5;c.target_pitch_deg=3;c.logical_gain[1]=.8;c.phase_deg[3]=30;
    if(scenario>=8){c.waveform_id=1;c.stroke_fraction=.2;}
    if(scenario>=10){c.trim_us[0]=200;c.min_us[0]=1690;c.max_us[0]=1710;c.rate_imax[0]=2;}}
  const s=M.begin(c);
  for(let k=0;k<200;k++){
    if(scenario===4){if(k===20)M.setFrequency(s,1.5);if(k===90)M.setFrequency(s,.1);if(k===150)M.setFrequency(s,.603);}
    if(scenario===5){if(k===0)M.setFrequency(s,.1);if(k===80)M.setFrequency(s,1.5);if(k>=130&&k<160)M.setFrequency(s,k%2?1.5:.1);}
    M.advance(s,.02,[10,-5,0],[1,2,-3]);
    for(let i=0;i<5;i++){const error=Math.abs(s.output_us[i]-trace[scenario][k][i]);maxError=Math.max(maxError,error);assert.ok(error<.03,`${scenario}/${k}/S${i} delta=${error}`);}
    const phaseError=Math.abs(Math.atan2(Math.sin(s.phase_rad-trace[scenario][k][5]),Math.cos(s.phase_rad-trace[scenario][k][5]))),frequencyError=Math.abs(s.current_frequency_hz-trace[scenario][k][6]);
    maxPhaseError=Math.max(maxPhaseError,phaseError);maxFrequencyError=Math.max(maxFrequencyError,frequencyError);
    assert.ok(phaseError<.0001);assert.ok(frequencyError<.00001);
  }
}
const r=M.rotation([0,0,90]);assert.ok(Math.abs(r[0][1]+1)<1e-10);
const c=M.defaults(),a=M.angles([1500,1600,1400,1500,1520],c);
assert.equal(a.B1,6);assert.equal(a.A2,-9);assert.equal(a.W,1.8);
console.log(JSON.stringify({passed:true,comparisons:12000,phase_frequency_comparisons:4800,max_pwm_error_us:maxError,max_phase_error_rad:maxPhaseError,max_frequency_error_hz:maxFrequencyError,evidence:'JS preview vs production C generator; not physical motion'}));

// Endpoints, center trim, adjustable flap travel and mirrored installation.
for(const flap of [120,180,240])for(const direction of [-1,1]){
  const c=M.defaults();c.channel=[4,2,0,1];c.direction=[direction,direction,direction,direction];c.flap_total_deg=flap;
  c.trim_us=[20,-30,40,-50,60];c.pwm_half_span_us=[600,800,900,1000];
  for(const sign of [-1,0,1]){const pulses=c.center_us.map((v,i)=>v+c.trim_us[i]);
    c.channel.forEach((ch,i)=>pulses[ch]+=sign*direction*c.pwm_half_span_us[i]);
    const a=M.angles(pulses,c);['A1','B1','A2','B2'].forEach((key,i)=>assert.ok(Math.abs(a[key]-sign*(i%2?flap/2:90))<1e-9));
  }
}
const cfg=M.defaults();cfg.amplitude_us=4000;cfg.twist_us=4000;cfg.trim_us[0]=200;cfg.min_us[0]=1600;cfg.max_us[0]=2000;
const state=M.begin(cfg);let low=Infinity,high=-Infinity;
for(let k=0;k<100;k++){M.advance(state,.02);low=Math.min(low,state.output_us[0]);high=Math.max(high,state.output_us[0]);}
assert.equal(low,1600);assert.equal(high,1800);
const range=require('./web/servo-range.js');assert.deepEqual(range.symmetric({min_angle:100,neutral:1000,max_angle:2200}),{min_angle:100,neutral:1000,max_angle:1900});

// Unified R66 kinematic preview: mirrored A/B strokes at zero and quarter-cycle.
const q=M.defaults();const unifiedQ=[.87,0,0,0,0,0,0,0,45,-30,40,0];
const zero=M.unifiedAngles(unifiedQ,0),quarter=M.unifiedAngles(unifiedQ,Math.PI/2);
assert.ok(Math.abs(zero[0]-45*Math.cos(-30*Math.PI/180))<1e-9);assert.ok(Math.abs(zero[2]+zero[0])<1e-9);
assert.ok(Math.abs(zero[1])<1e-9&&Math.abs(zero[3])<1e-9);
assert.ok(Math.abs(quarter[0]-22.5)<1e-9&&Math.abs(quarter[2]+22.5)<1e-9);
assert.ok(Math.abs(quarter[1]-40)<1e-9&&Math.abs(quarter[3]+40)<1e-9);
