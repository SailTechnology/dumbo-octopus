const assert = require('node:assert/strict');
const { position, darkReference, filterPositions } = require('./optical_math.js');
const cal = {dark_valid:true,dark_abcd:[1,1,1,1],noise_abcd:[.001,.001,.001,.001],gain_abcd:[1,1,1,1]};
const cases = [
  [[.6,.6,.6,.6],0,0,'center'],
  [[.6,.6,1,1],1,0,'right'],
  [[1,1,.6,.6],-1,0,'left'],
  [[1,.6,.6,1],0,1,'up'],
  [[.6,1,1,.6],0,-1,'down'],
  [[.6,1,1,1],1,-1,'A quadrant'],
];
for (const [volts,u,v,label] of cases) {
  const p = position(volts,cal);
  assert.equal(p.valid,true,label);
  assert.ok(Math.abs(p.u-u)<1e-12 && Math.abs(p.v-v)<1e-12,label);
}
assert.equal(position([0,.7,.7,.7],cal).reason,'saturated');
assert.equal(position([2.8,.7,.7,.7],cal).reason,'saturated');
assert.equal(position([1,1,1,1],cal).reason,'weak');
assert.equal(position([1.1,.8,.8,.8],cal).reason,'negative');
assert.equal(position([.8,.8,.8,.8],null).reason,'need_dark');
assert.equal(position([NaN,.8,.8,.8],cal).reason,'invalid');
assert.equal(darkReference(Array.from({length:63},()=>({volts:[1,1,1,1]}))).ok,false);
assert.equal(darkReference(Array.from({length:100},(_,i)=>({volts:[1+(i%2)*.02,1,1,1]}))).ok,false);
assert.equal(darkReference(Array.from({length:100},()=>({volts:[.01,1,1,1]}))).ok,false);
const dark = darkReference(Array.from({length:100},(_,i)=>({volts:[1+(i%2)*.001,.9,.8,.7]})));
assert.equal(dark.ok,true);
assert.ok(Math.abs(dark.calibration.dark_abcd[0]-1.0005)<1e-12);
console.log('PASS: quadrant orientation, normalization, saturation, weak light, missing/invalid reference, dark-capture count/noise/range gates (synthetic values).');

const point=(i,u=0,v=0)=>({valid:true,t_us:i*20000,u,v,boot_id:'test-boot',seq:i});
const light=points=>filterPositions(points,{mode:'light'});
const close=(actual,expected,label)=>assert.ok(Math.abs(actual-expected)<1e-12,label);
const impulse=Array.from({length:30},(_,i)=>point(i,i===10?1:0,i===10?-1:0));
const before=JSON.stringify(impulse);
const despiked=light(impulse);
assert.ok(despiked.every(p=>Math.abs(p.u)<1e-12&&Math.abs(p.v)<1e-12),'isolated impulse removed after warm-up');
assert.equal(JSON.stringify(impulse),before,'raw points are immutable');
const raw=filterPositions(impulse);
assert.equal(raw[10].u,1,'default mode preserves raw spike');
assert.deepEqual(light(impulse.slice(0,11)),despiked.slice(0,11),'future data cannot affect the causal output');

const step=light(Array.from({length:40},(_,i)=>point(i,i>=10?1:0)));
const step90ms=(step.find(p=>p.u>=.9).t_us-200000)/1000;
assert.ok(step90ms>=60&&step90ms<=120,'a real step reaches 90% within 120 ms');
assert.ok(step.every((p,i)=>i===0||p.u>=step[i-1].u),'step has no overshoot or reverse movement');
close(step[10].u,0,'first step sample is rejected by causal median');
const irregular=light([point(0),point(1,1),{...point(2,1),t_us:70000}]);
close(irregular[2].u,1-Math.exp(-50000/40000),'EMA uses actual 50 ms sample interval');

for(const reason of ['saturated','negative','weak','offline']){
  const filtered=light([point(0,.8),point(1,.8),{...point(2),valid:false,reason},point(3,-.6)]);
  assert.equal(filtered[2].valid,false,`${reason} is never interpolated`);
  assert.equal(filtered[2].reason,reason,`${reason} is retained`);
  assert.equal(filtered[3].segmentStart,true,`${reason} breaks the trail`);
  close(filtered[3].u,-.6,`${reason} clears the filter immediately`);
}
for(const after of [
  {...point(1,-.6),t_us:100001},
  {...point(1,-.6),t_us:0},
  {...point(1,-.6),t_us:-1},
  {...point(1,-.6),boot_id:'new-boot'},
]){
  const filtered=light([point(0,.8),after]);
  assert.equal(filtered[1].segmentStart,true,'time gap, rollback, duplicate timestamp or boot breaks the trail');
  close(filtered[1].u,-.6,'reset does not blend old and new segments');
}
assert.equal(light([point(0),{...point(1,1),t_us:100000}])[1].segmentStart,false,'exactly 100 ms is still contiguous');

const simulatedMotion=[];
for(const hz of [.5,1]){
  const samples=Array.from({length:1000},(_,i)=>point(i,.7*Math.cos(2*Math.PI*hz*i*.02),.7*Math.sin(2*Math.PI*hz*i*.02)));
  const filtered=light(samples).slice(100);
  let phase=0,radius=0;
  filtered.forEach(p=>{const expected=samples[p.seq];phase+=Math.atan2(expected.v*p.u-expected.u*p.v,expected.u*p.u+expected.v*p.v);radius+=Math.hypot(p.u,p.v);});
  const lagMs=phase/filtered.length/(2*Math.PI*hz)*1000, radiusRatio=radius/filtered.length/.7;
  assert.ok(lagMs>30&&lagMs<80,'smooth circular movement has a bounded causal delay');
  assert.ok(radiusRatio>.94&&radiusRatio<=1.001,'circle radius attenuation remains bounded at 0.5 and 1 Hz');
  simulatedMotion.push({hz,lag_ms:lagMs,radius_ratio:radiusRatio});
}
console.log('PASS: causal impulse rejection, raw-data preservation, actual-timestamp EMA, step response, invalid/gap/boot resets, and circular-motion lag (synthetic values).');
console.log(JSON.stringify({step_90_percent_ms:step90ms,simulated_circular_motion:simulatedMotion},null,2));

// Optional real capture replay: node test_optical_math.cjs <capture directory>.
// This quantifies display changes; no angular ground truth is available.
if(process.argv[2]){
  const fs=require('node:fs'),path=require('node:path'),directory=process.argv[2];
  const analysis=JSON.parse(fs.readFileSync(path.join(directory,'analysis.json'),'utf8').replace(/^\uFEFF/,''));
  const lines=fs.readFileSync(path.join(directory,'source_capture.csv'),'utf8').replace(/^\uFEFF/,'').trim().split(/\r?\n/),headers=lines.shift().split(',');
  const records=lines.map(line=>Object.fromEntries(line.split(',').map((v,i)=>[headers[i],v])));
  const start=Number(records[0].read_us_ch3),interval=analysis.longest_valid_intervals[0];
  const points=records.map(r=>({...position(['A','B','C','D'].map(q=>Number(r[`voltage_${q}_V`])),analysis.reference),t_us:Number(r.read_us_ch3),seq:Number(r.seq),boot_id:r.boot_id}));
  const within=p=>(p.t_us-start)/1e6>=interval.start_s-1e-9&&(p.t_us-start)/1e6<=interval.end_s+1e-9;
  const source=points.filter(within),filtered=light(points).filter(within);
  assert.equal(source.length,interval.frames,'same longest valid interval as prior capture analysis');
  assert.ok(source.every(p=>p.valid),'replayed interval contains valid points only');
  function stats(series){const distances=series.slice(1).map((p,i)=>Math.hypot(p.u-series[i].u,p.v-series[i].v));return {frames:series.length,max_step_uv:Math.max(...distances),steps_over_0_2:distances.filter(d=>d>.2).length};}
  const originalStats=stats(source),filteredStats=stats(filtered);
  close(originalStats.max_step_uv,analysis.longest_valid_interval_max_step_uv,'real source agrees with previous review');
  assert.equal(originalStats.steps_over_0_2,analysis.longest_valid_interval_steps_over_0_2);
  assert.ok(filteredStats.steps_over_0_2<originalStats.steps_over_0_2,'replay reduces large display jumps');
  console.log(JSON.stringify({capture_replay:{start_s:interval.start_s,end_s:interval.end_s,raw:originalStats,light:filteredStats,caveat:'Reduced display jumps are not evidence of improved angular accuracy. Replay uses the saved bench dark reference, not an unrecorded page reference.'}},null,2));
}
