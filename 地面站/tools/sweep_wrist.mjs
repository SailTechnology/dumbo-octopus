// Local, synthetic depth comparisons only. No network or controller transport.
import {readFileSync} from 'node:fs';
import {defaults,simulator} from '../web/wrist-sim.js';

const run=simulator(readFileSync(new URL('../web/r66-wrist.wasm',import.meta.url)));
const cases = [
  ['shallow',{offset:-12}],['small',{offset:4}],['edge',{offset:8}],
  ['mid',{offset:12}],['startup',{offset:13}],['border',{offset:14}],
  ['deep',{}],['deeper',{offset:22}],['heavy',{load:90}],
  ['overload',{load:110,finGain:.8}],['weak',{wristGain:.5}],['zero',{wristGain:0}],
  ['strong',{wristGain:2}],['return',{recoil:4}],['light',{mass:.7}],['inertia',{mass:1.6}],
];
const profiles=[
  ['archive',{close:545,open:1106}],['quick',{close:350,open:1400}],
  ['early',{enter:8}],['midGate',{enter:14}],
  ['twice',{limit:2}],['shortGap',{limit:2,interval:500}],
  ['default',{}],
];
console.log('case,profile,offset_cm,load_mN,fin_gain,wrist_gain,return_gain,mass_kg,enter_cm,close_ms,hold_ms,open_ms,interval_ms,limit,strokes,first_s,settled_s,mae_cm,overshoot_cm,end_cm,impulse_mNs');
for (const [id,plant] of cases) {
  for (const [name,params] of [['fin',{}],...profiles]) {
    const p={...defaults,...plant,...params};
    const r=run(p,name!=='fin');
    console.log([id,name,p.offset,p.load,p.finGain,p.wristGain,p.recoil,p.mass,p.enter,p.close,p.hold,p.open,
      p.interval,p.limit,r.strokes,...[r.first,r.settled,r.mae,r.overshoot,r.end,r.impulse].map(v=>v?.toFixed(3)??'')].join(','));
  }
}
