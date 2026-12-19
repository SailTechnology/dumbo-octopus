import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import fs from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import test from 'node:test';
import {fileURLToPath} from 'node:url';
import {boardMap, compareOutput, decode, identity, liveFrame, parseLog, poolMap} from './web/fin-mapping.js';

const directory = new URL('../docs/experiments/pool-20261215/forward60-reverse-recovery/ac276ed30abc-2252584166-1/', import.meta.url);
const motion = JSON.parse(fs.readFileSync(new URL('motion.json', directory), 'utf8'));
const frames = parseLog(fs.readFileSync(new URL('board-log.jsonl', directory), 'utf8'));
const preview = poolMap();

test('live decoder matches the C controller during hover, forward and yaw with trim', t => {
  const dir = fs.mkdtempSync(join(tmpdir(), 'r66-mapping-'));
  t.after(() => fs.rmSync(dir, {recursive:true, force:true}));
  const exe = join(dir,'mapping_trace.exe');
  const source = fileURLToPath(new URL('./tools/test_mapping_trace.c', import.meta.url));
  const wsl=process.platform==='win32' && process.env.R66_WSL_GCC==='1';
  const linux=path=>'/mnt/'+path[0].toLowerCase()+path.slice(2).replaceAll('\\','/');
  try {
    if(wsl) execFileSync('wsl.exe',['-e','env','TMPDIR='+linux(dir),'gcc','-std=c11','-O2',linux(source),'-o',linux(exe),'-lm']);
    else execFileSync(process.env.CC || 'cc', ['-std=c11','-O2',source,'-o',exe,'-lm']);
  } catch (e) {
    if (e.code === 'ENOENT' && !process.env.CC) return t.skip('No host C compiler');
    throw e;
  }
  const samples = execFileSync(wsl?'wsl.exe':exe,wsl?['-e',linux(exe)]:[],{encoding:'utf8'}).trim().split(/\r?\n/).map(line => JSON.parse(line));
  assert.equal(samples.length,1200);
  let maxDelta = 0;
  for (const [mode,ticks,ramp,phase,q,gait_angles_deg,logical_us,pulse_us] of samples) {
    const config = {...motion.config, direction:mode === 2 ? [-1,1,-1,1] : [-1,-1,-1,-1],
      trim_us:mode === 2 ? [14.5,7.25,0,29,21.75] : [0,0,0,0,0]};
    const m = {...motion,config,active:true,pwm_enabled:true,unified_active:true,session_id:mode+1,
      ticks,server_ms:ticks*5,updated_ms:ticks*5,ramp,gait_angles_deg,logical_us,pulse_us};
    const frame = liveFrame(m,identity(m));
    const angles = globalThis.UnifiedMotion.angles(q,phase);
    const checks = compareOutput(frame);
    assert.equal(checks.length,4);
    for (const [i,check] of checks.entries()) {
      assert.ok(Math.abs(frame.reference[i]-angles[i]*ramp) < .0001);
      assert.ok(check.ok,JSON.stringify({mode,ticks,check}));
      maxDelta = Math.max(maxDelta,Math.abs(check.delta));
    }
  }
  t.diagnostic('4,800 PWM comparisons, max error (us) ' + maxDelta.toFixed(6));
});

test('forward pool trace controller PWM matches independent same-sample gait reconstruction', () => {
  assert.equal(frames.length, 3000);
  const all = frames.flatMap(compareOutput);
  assert.equal(all.length, 12000);
  assert.equal(all.filter(row => !row.ok).length, 0);
  assert.ok(Math.max(...all.map(row => Math.abs(row.delta))) <= .501);
});

test('all five recovered pool sessions retain their original PWM discrepancies', () => {
  const dir = new URL('../../', directory);
  const logs = fs.readdirSync(dir, {recursive:true}).filter(path => /board-(movement|log)\.jsonl$/.test(path)).sort();
  const counts = [], failures = [];
  for (const file of logs) {
    const samples = parseLog(fs.readFileSync(new URL(file, dir), 'utf8'));
    const session = Math.max(...samples.map(f => f.session));
    const latest = samples.filter(f => f.session === session);
    counts.push(latest.length);
    for (const f of latest) {
      const checks = compareOutput(f);
      assert.equal(checks.length, 4);
      if (checks.some(c => !c.ok)) failures.push([file.split(/[/\\]/)[0],f.seq]);
    }
  }
  assert.deepEqual(counts, [2000,3000,5999,2999,3000]);
  assert.deepEqual(failures, [['hold60-yaw-recovery',356],['hold60-yaw-roll-recovery',1237]]);
});

test('live snapshot binds configuration, session, output angles and PWM together', () => {
  const row = frames[800];
  const rows = boardMap(motion.config);
  const logical = row.reference.map((angle, i) => angle * rows[i].span / rows[i].degrees);
  const m = {
    ...motion, protocol:'dumbo_motion_v1', device_id:motion.device_id, boot_id:motion.boot_id,
    session_id:motion.session_id, parameter_revision:motion.parameter_revision,
    active:true, pwm_enabled:true, unified_active:true, server_ms:5000,
    updated_ms:4999, ticks:row.seq, config:motion.config,
    gait_angles_deg:row.reference, ramp:1, logical_us:logical, pulse_us:row.pulses
  };
  const binding = [m.device_id,m.boot_id,m.session_id,m.parameter_revision,m.active,m.pwm_enabled].join('/');
  const frame = liveFrame(m,binding);
  assert.equal(frame.unknownReference, false);
  assert.equal(liveFrame({...m,motion_source_sha256:'unknown'},binding).unknownReference, true);
  const ramped = liveFrame({...m,ramp:.5,gait_angles_deg:row.reference.map(x => x*2)},binding);
  assert.deepEqual(ramped.reference, frame.reference);
  assert.ok(compareOutput(ramped).every(x => x.ok));
  assert.equal(compareOutput(frame).filter(x => !x.ok).length, 0);
  assert.throws(() => liveFrame({...m,session_id:2},binding), /失效/);
  assert.throws(() => liveFrame({...m,updated_ms:4800},binding), /100 ms/);
  assert.throws(() => liveFrame({...m,gait_angles_deg:null},binding), /步态角/);
  assert.throws(() => liveFrame({...m,pulse_us:[null]},binding), /PWM/);
  const pwmOff = {...m,pwm_enabled:false};
  assert.equal(liveFrame(pwmOff,[pwmOff.device_id,pwmOff.boot_id,pwmOff.session_id,pwmOff.parameter_revision,pwmOff.active,pwmOff.pwm_enabled].join('/')), null);
  const idle = {...m,active:false,unified_active:false};
  const manual = liveFrame(idle,[idle.device_id,idle.boot_id,idle.session_id,idle.parameter_revision,idle.active,idle.pwm_enabled].join('/'));
  assert.equal(manual.reference, undefined);
  assert.deepEqual(compareOutput(manual), []);
});

test('preview mapping inversion does not change controller baseline', () => {
  const row = frames[1760], nominal = compareOutput({...row, rows:preview});
  const reversed = preview.map(r => ({...r,sign:-r.sign}));
  const candidate = decode(row.pulses,preview);
  const inverted = decode(row.pulses,reversed);
  const after = compareOutput({...row, rows:preview});
  assert.deepEqual(after, nominal);
  assert.deepEqual(inverted,candidate.map(x => -x));
});

test('clamping and logical-to-angle disagreement are reported', () => {
  const row = frames[1760];
  const rows = preview.map(r => ({...r}));
  const checks = compareOutput({...row,rows,logical:[1e6,0,0,0],limits:[20,1000,1000,1000]});
  assert.equal(checks[0].clipped,true);
  assert.equal(checks[0].expected,rows[0].center+rows[0].sign*20);
  assert.equal(checks[0].mismatch,true);
  assert.equal(checks[0].ok,false);
});
