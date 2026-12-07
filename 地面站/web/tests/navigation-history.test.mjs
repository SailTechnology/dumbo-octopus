// Offline only: node --test 地面站/web/tests/navigation-history.test.mjs
import assert from 'node:assert/strict';
import test from 'node:test';
import {TraceHistory, MAX_TRACE_POINTS} from '../pages/navigation-history.js';
import {mount, unmount} from '../pages/navigation.js';

const point = (t, kind='qualified') => ({t, x:t, y:-t, z:t/2, kind,
  color:kind==='qualified'?'#2563eb':'#6b7280'});

test('one million samples per curve stay bounded and cover the whole session, including both ends', () => {
  const xy=new TraceHistory('x','y'), z=new TraceHistory('t','z');
  for(let i=0; i<1_000_000; i++) {
    const p=point(i);
    xy.observe(p); z.observe(p);
    assert.ok(xy.points.length<=MAX_TRACE_POINTS);
    assert.ok(z.points.length<=MAX_TRACE_POINTS);
    assert.equal(xy.points[0].t,0);
    assert.equal(xy.points.at(-1).t,i);
    assert.equal(z.points[0].t,0);
    assert.equal(z.points.at(-1).t,i);
  }
  for(const trace of [xy,z]) {
    assert.equal(trace.count,1_000_000);
    assert.ok(trace.stride>1);
    for(let i=1;i<trace.points.length;i++) {
      const gap=trace.points[i].t-trace.points[i-1].t;
      assert.ok(gap>0 && gap<=trace.stride, 'no large hole replacing early history');
      assert.equal(trace.points[i].breakBefore,false);
    }
    for(let quarter=0;quarter<4;quarter++) {
      assert.ok(trace.points.some(p=>p.t>=quarter*250_000 && p.t<(quarter+1)*250_000));
    }
  }
});

test('bounds include omitted extrema and never reread old coordinates', () => {
  const trace=new TraceHistory('x','y',8);
  trace.observe(point(0));
  Object.defineProperty(trace.points[0],'x',{get(){throw Error('rescanned old x');}});
  Object.defineProperty(trace.points[0],'y',{get(){throw Error('rescanned old y');}});
  for(let i=1;i<100;i++) trace.observe({...point(i),x:i===3?12345:i,y:i===3?-12345:-i});
  assert.ok(!trace.points.some(p=>p.t===3), 'the extreme sample was thinned out');
  assert.deepEqual(trace.bounds,{xmin:0,xmax:12360,ymin:-12360,ymax:20});
  const revision=trace.revision, bounds={...trace.bounds};
  trace.observe({...point(99),x:99999});
  trace.observe(null);
  assert.equal(trace.revision,revision, 'no geometry change for duplicate/gap-only ticks');
  assert.deepEqual(trace.bounds,bounds);
});

test('thinning cannot reconnect a dropped gap or blue-grey-blue transition', () => {
  const trace=new TraceHistory('x','y',8);
  const breaks=[9,17,18];
  for(let i=0;i<100;i++) {
    if(i===9)trace.observe(null);
    trace.observe(point(i,i===17?'candidate':'qualified'));
  }
  assert.ok(breaks.every(t=>!trace.points.some(p=>p.t===t)), 'boundaries themselves were omitted');
  for(let i=1;i<trace.points.length;i++) {
    const before=trace.points[i-1], after=trace.points[i];
    assert.equal(after.breakBefore,breaks.some(t=>t>before.t && t<=after.t));
  }
});

test('qualification changes at the same timestamp and pressure source changes break the next line', () => {
  const trace=new TraceHistory('t','z');
  trace.observe(point(1));
  const revision=trace.revision;
  trace.observe(point(1,'candidate'));
  trace.observe(point(1));
  assert.equal(trace.revision,revision);
  trace.observe(point(2));
  trace.observe(point(3,'candidate'));
  trace.observe(point(4,'pressure'));
  trace.observe(point(5,'pressure'));
  assert.deepEqual(trace.points.map(p=>p.breakBefore),[true,true,true,true,false]);
});

test('many discontinuities stay bounded; invalid samples and clock regressions also break continuity', () => {
  const trace=new TraceHistory('t','z',16);
  for(let i=0;i<20_000;i++) {
    trace.observe(null);
    trace.observe(point(i,i%2?'candidate':'qualified'));
    assert.ok(trace.points.length<=16);
  }
  assert.ok(trace.points.every(p=>p.breakBefore));
  trace.observe({...point(20_000),z:NaN});
  trace.observe(point(20_001));
  assert.equal(trace.points.at(-1).breakBefore,true);
  trace.observe(point(0));
  trace.observe(point(20_002));
  assert.equal(trace.points.at(-1).breakBefore,true);
});

test('new sessions reset bounds, thinning and continuity, and limits of two still retain both ends', () => {
  const trace=new TraceHistory('x','y',2);
  for(let i=0;i<100;i++) {
    trace.observe(point(i));
    assert.ok(trace.points.length<=2);
    assert.equal(trace.points[0].t,0);
    assert.equal(trace.points.at(-1).t,i);
  }
  const revision=trace.revision;
  trace.clear();
  assert.ok(trace.revision>revision);
  assert.deepEqual(trace.points,[]);
  assert.equal(trace.bounds,null);
  assert.equal(trace.stride,1);
  trace.observe({...point(1),x:-30,y:30});
  assert.deepEqual(trace.bounds,{xmin:-40,xmax:-20,ymin:20,ymax:40});
  assert.equal(trace.count,1);
  assert.equal(trace.points[0].breakBefore,true);
});

function snapshot(session, time=1) {
  return {session_id:session, active:true, status:'TRACKING', reason:'', estimate:{
    position_cm:[time,time+1,time+2], position_time_s:time, position_valid:true,
    height_cm:time+2, pressure_sample_s:time, host_output_age_s:0, position_age_upper_s:0,
    usable_for_display:true, display_mode:'qualified_support',
    health:{status:'TRACKING',state_age_s:0,optical_age_s:0,imu_age_s:0,pressure_age_s:0}}};
}

// Small DOM/timer/fetch doubles exercise the real page module, with all network
// calls intercepted. No browser, HTTP listener, board discovery or real timers.
function pageHarness(t, session) {
  const elements=new Map();
  const root={innerHTML:'',querySelector(selector){
    if(!elements.has(selector))elements.set(selector,{
      textContent:'',dataset:{},checked:false,writes:0,html:'',
      set innerHTML(value){this.html=value;this.writes++;},get innerHTML(){return this.html;}
    });
    return elements.get(selector);
  }};
  const h={root,now:0,wall:1_000_000,response:snapshot(session),hold:false,error:null,pending:[]};
  h.el=id=>root.querySelector('#'+id);
  t.mock.method(performance,'now',()=>h.now);
  t.mock.method(Date,'now',()=>h.wall);
  t.mock.method(globalThis,'setInterval',callback=>{h.tick=callback;return 1;});
  t.mock.method(globalThis,'clearInterval',()=>{});
  t.mock.method(globalThis,'fetch',async(path,options)=>{
    assert.equal(path,'/gcs/api/navigation');
    assert.equal(options.method,undefined, 'mount and polling must remain GET only');
    if(h.hold)await new Promise(resolve=>h.pending.push(resolve));
    if(h.error)throw Error(h.error);
    return {ok:true,text:async()=>JSON.stringify(h.response)};
  });
  h.flush=()=>new Promise(resolve=>setImmediate(resolve));
  h.advance=async(ms)=>{h.now+=ms;h.tick();await h.flush();};
  h.release=async()=>{h.hold=false;h.pending.splice(0).forEach(resolve=>resolve());await h.flush();};
  t.after(async()=>{unmount();await h.release();});
  return h;
}

test('unchanged snapshots and timer-only ageing never rebuild SVG; wall clock jumps cannot change freshness', async t => {
  const h=pageHarness(t,'monotonic');
  await mount(h.root);
  assert.match(h.el('nav-position').textContent,/合格跟踪/); // performance.now() may be zero.
  assert.equal(h.el('nav-xy').writes,1);
  assert.equal(h.el('nav-z').writes,1);
  for(let i=0;i<10;i++)await h.advance(10); // Repeated snapshot of exactly the same position.
  h.hold=true;
  h.wall+=86_400_000;
  await h.advance(100);
  assert.match(h.el('nav-position').textContent,/合格跟踪/);
  h.wall-=2*86_400_000;
  await h.advance(600);
  assert.match(h.el('nav-status').textContent,/数据过期/);
  assert.equal(h.el('nav-position').textContent,'当前位置：—');
  assert.equal(h.el('nav-xy').writes,1);
  assert.equal(h.el('nav-z').writes,1);
  h.response=snapshot('monotonic',2);
  await h.release();
  assert.equal(h.el('nav-xy').writes,1, 'slow response remains stale after transit ageing');
  await h.advance(10);
  assert.equal(h.el('nav-xy').writes,2);
  assert.equal(h.el('nav-z').writes,2);
  assert.equal((h.el('nav-xy').innerHTML.match(/<circle /g)||[]).length,2);
  assert.doesNotMatch(h.el('nav-xy').innerHTML,/<polyline /, 'stale gap cannot be bridged');
});

test('page keeps duplicate-time qualification transitions, independent height updates and session resets', async t => {
  const h=pageHarness(t,'qualification');
  await mount(h.root);
  h.response.estimate.usable_for_display=false;
  h.response.estimate.display_mode='experimental_candidate';
  await h.advance(10);
  assert.match(h.el('nav-position').textContent,/实验候选/);
  h.response=snapshot('qualification');
  await h.advance(10);
  assert.equal(h.el('nav-xy').writes,1);
  h.response=snapshot('qualification',2);
  await h.advance(10);
  assert.equal((h.el('nav-xy').innerHTML.match(/<circle /g)||[]).length,2);
  const xyWrites=h.el('nav-xy').writes, zWrites=h.el('nav-z').writes;
  h.response.estimate.position_valid=false;
  h.response.estimate.pressure_sample_s=3;
  await h.advance(10);
  assert.equal(h.el('nav-xy').writes,xyWrites);
  assert.equal(h.el('nav-z').writes,zWrites+1);
  assert.match(h.el('nav-position').textContent,/压力独立高度/);
  h.response=snapshot('new-session',1);
  await h.advance(10);
  assert.equal((h.el('nav-xy').innerHTML.match(/<circle /g)||[]).length,1);
  assert.doesNotMatch(h.root.innerHTML,/id="nav-experimental"[^>]*checked/);
  assert.match(h.root.innerHTML,/长记录抽稀展示/);
});

test('fetch errors and leaving the page retain old geometry but break the next segment', async t => {
  const h=pageHarness(t,'disconnect');
  await mount(h.root);
  h.error='offline';
  await h.advance(10);
  assert.match(h.el('nav-status').textContent,/连接中断/);
  h.error=null;
  h.response=snapshot('disconnect',2);
  await h.advance(10);
  assert.equal((h.el('nav-xy').innerHTML.match(/<circle /g)||[]).length,2);
  unmount();
  h.response=snapshot('disconnect',3);
  await mount(h.root);
  assert.equal((h.el('nav-xy').innerHTML.match(/<circle /g)||[]).length,3);
  assert.doesNotMatch(h.el('nav-xy').innerHTML,/<polyline /);
});
