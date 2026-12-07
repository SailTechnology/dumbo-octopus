const assert=require('node:assert/strict'),fs=require('node:fs');
const M=require('./web/motion-math.js');
const trace=JSON.parse(fs.readFileSync(process.argv[2],'utf8').replace(/^\uFEFF/,''));
let maxError=0;
for(let scenario=0;scenario<4;scenario++){
  const c=M.defaults();if(scenario>0)c.stabilize=true;
  if(scenario===2)Object.assign(c,{amplitude_us:80,twist_us:60,bias_us:40,slew_us_s:60,center_us:[1550,1500,1500,1500,1500]});
  if(scenario===3){c.channel=[3,1,2,0];c.direction[1]=-1;c.frequency_hz=1.3;}
  const s=M.begin(c);
  for(let k=0;k<200;k++){
    M.advance(s,.02,[10,-5,0],[1,2,-3]);
    for(let i=0;i<5;i++){const error=Math.abs(s.output_us[i]-trace[scenario][k][i]);maxError=Math.max(maxError,error);assert.ok(error<.03,`${scenario}/${k}/S${i} delta=${error}`);}
  }
}
const r=M.rotation([0,0,90]);assert.ok(Math.abs(r[0][1]+1)<1e-10);
const c=M.defaults(),a=M.angles([1500,1600,1400,1500,1520],c);
assert.equal(a.B1,9);assert.equal(a.A2,-9);assert.equal(a.W,1.8);
console.log(JSON.stringify({passed:true,comparisons:4000,max_pwm_error_us:maxError,evidence:'JS preview vs production C generator; not physical motion'}));
