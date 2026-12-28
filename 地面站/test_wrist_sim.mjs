import {readFileSync} from 'node:fs';
import test from 'node:test';
import assert from 'node:assert/strict';
import {bench,columns,defaults,grip,simulator,validate} from './web/wrist-sim.js';
import {checkPackage} from './web/water-package.js';
const run=simulator(readFileSync(new URL('./web/r66-wrist.wasm',import.meta.url)));
const base=run(defaults,false);

test('V1 depth gate leaves the fin-only trace unchanged below threshold',()=>{
  for (const offset of [-12,0,4,8,12,13,14]) {
    const p={...defaults,offset}, r=run(p);
    assert.equal(r.first,null);
    assert.equal(r.strokes,0);
    const fin=run(p,false);
    for (let i=0;i<r.n*columns.length;i+=columns.length) {
      assert.equal(r.rows[i],fin.rows[i]);
      assert.equal(r.rows[i+3],0);
    }
  }
  const early=run({...defaults,offset:13,enter:14});
  assert.equal(early.strokes,1);
  assert.ok(early.overshoot>2 && early.settled>run({...defaults,offset:13}).settled);
});

test('one stroke, complete return, stable within 2 cm, both traces retained',()=>{
  const r=run(defaults);
  assert.equal(r.strokes,1);
  assert.ok(r.first>defaults.confirm/1000 && r.settled<base.settled);
  assert.ok(r.impulse>0 && r.mae<base.mae && r.rows.at(-7)<.01);
  assert.deepEqual(run(defaults,false).rows,base.rows);
  assert.notDeepEqual(run({...defaults,kp:1.4}).rows,r.rows);
  assert.notDeepEqual(run({...defaults,close:450}).rows,r.rows);
  assert.equal(run({...defaults,brake:.5}).strokes,0);
});

test('return drag and overload can erase the gain; a late pass is not settling',()=>{
  const p={...defaults,load:110,finGain:.8,limit:2};
  assert.ok(run({...defaults,recoil:4}).settled>base.settled);
  assert.ok(run({...defaults,close:545,open:1106,recoil:4}).impulse<0);
  const single=run(p),two=run({...p,interval:500});
  assert.equal(single.settled,null);
  assert.equal(single.strokes,1);
  assert.equal(two.strokes,2);
  assert.ok(two.mae>single.mae);
});

test('Mac eaa098c dwell order, drive and recovery, grip never reopens',()=>{
  for(const curve of ['linear','smooth','sine']) {
    const w=bench({...defaults,curve});
    assert.equal(w.period,2000);
    assert.equal(w.close,544.5);
    assert.equal(w.open,1105.5);
    assert.equal(w.value(200),0);
    assert.ok(Math.abs(w.value(472.25)-.5)<1e-8);
    assert.equal(w.value(800),1);
    assert.ok(Math.abs(w.value(1447.25)-.5)<1e-8);
    assert.equal(w.value(2000),0);
  }
  const g=grip(defaults);
  assert.equal(g.value(g.t50),.5);
  assert.equal(g.value(g.end),1);
  assert.equal(g.value(g.until+10000),1);
  assert.throws(()=>run({...defaults,mode:'grip'},true));
});

test('preview is not a board task, invalid parameters rejected before WASM coercion',()=>{
  assert.throws(()=>checkPackage(defaults));
  for(const invalid of [{schema:'dumbo-water-task/v3'},{extra:true},{mode:'toString'},{curve:null},
    {offset:NaN},{brake:Infinity},{close:'300'},{close:800,open:500},{reset:15.1},{limit:2.5},
    {interval:199},{confirm:0},{a:2200},{holdA:1500},{gripDelay:0,liftDelay:-500}]) {
    assert.throws(()=>validate({...defaults,...invalid}));
  }
});
