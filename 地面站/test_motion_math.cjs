const assert=require('node:assert/strict'),fs=require('node:fs');
const M=require('./web/motion-math.js');
const trace=JSON.parse(fs.readFileSync(process.argv[2],'utf8').replace(/^\uFEFF/,''));
let maxError=0,maxPhaseError=0,maxFrequencyError=0;
for(let scenario=0;scenario<6;scenario++){
  const c=M.defaults();if(scenario>0)c.stabilize=true;
  if(scenario===2)Object.assign(c,{amplitude_us:80,twist_us:60,bias_us:40,slew_us_s:60,center_us:[1550,1500,1500,1500,1500]});
  if(scenario===3){c.channel=[3,1,2,0];c.direction[1]=-1;c.frequency_hz=1.3;}
  if(scenario===5){c.frequency_hz=1.3;c.frequency_slew_hz_s=1;}
  if(scenario===4){c.target_roll_deg=5;c.target_pitch_deg=-3;}
  if(scenario===5){c.target_roll_deg=-4;c.target_pitch_deg=7;}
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
assert.equal(a.B1,9);assert.equal(a.A2,-9);assert.equal(a.W,1.8);
console.log(JSON.stringify({passed:true,comparisons:6000,phase_frequency_comparisons:2400,max_pwm_error_us:maxError,max_phase_error_rad:maxPhaseError,max_frequency_error_hz:maxFrequencyError,evidence:'JS preview vs production C generator; not physical motion'}));
