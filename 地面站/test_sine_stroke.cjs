const assert=require('node:assert/strict'),M=require('./web/motion-math.js');
const c={...M.defaults(),frequency_hz:2,amplitude_us:500,twist_us:600};
for(const phase of [.01,.125,.25,.375,.5,.625,.75,.875,.99]){
 const s=M.begin(c);M.advance(s,phase/c.frequency_hz);
 const expected=[600*Math.cos(2*Math.PI*phase),500*Math.sin(2*Math.PI*phase),-600*Math.cos(2*Math.PI*phase),-500*Math.sin(2*Math.PI*phase)];
 s.logical_us.forEach((v,i)=>assert(Math.abs(v-expected[i])<1e-6));
}
console.log('PASS restored sine/quadrature commands and mirrored sides; no hardware IO');
