"""Offline S1 #15 and S2 #11 -> #16 command replay; no plant or hardware.

python -B replay_r66_maneuver.py --cc clang --output OUT --s1 S1.jsonl --s2 S2.jsonl
For the two pinned 1.6.0 exports use replay_r66_160.py instead.
"""
import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
from statistics import fmean
import subprocess


ROOT = Path(__file__).resolve().parents[1]
WINDOWS = [(25, 34), (60, 78), (86, 95)]
CONTRACT = ('water_protocol', 'water_clearance_sha256', 'model_reference_sha256',
            'geometry_inventory_sha256', 'motion_source_sha256')
# DML1 allocation_flags, motion_model.h. Do not confuse with sample.flags.
BITS = {'force_limited': 1024, 'yaw_residual': 16, 'forward_residual': 32,
        'pwm_clipped': 128, 'imu_held': 256, 'model_extrapolated': 1}


def build(cc, out):
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, TEMP=str(out), TMP=str(out), TMPDIR=str(out))
    if Path(cc).is_file():
        cc = Path(cc).resolve()
        env['PATH'] = str(cc.parent) + os.pathsep + env['PATH']
    exe = out / 'replay_r66_maneuver.exe'
    subprocess.run([cc, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I', ROOT / 'include', Path(__file__).with_suffix('.c'),
                    '-lm', '-o', exe], cwd=out, env=env, check=True)
    contract = subprocess.check_output([exe, '--contract'], env=env, text=True).splitlines()
    if contract[0] != 'r66-maneuver-v1':
        raise ValueError('wrong maneuver version')
    return exe, env, contract


def read_log(path, contract):
    digest = hashlib.sha256()
    samples, events = [], []
    header = None
    with path.open('rb') as f:
        for i, line in enumerate(f):
            digest.update(line)
            row = json.loads(line)
            if i == 0:
                if (row['type'] != 'header' or row['sample_hz'] != 50 or
                        [row[k] for k in CONTRACT] != contract[1:-1]):
                    raise ValueError(f'{path.name}: incompatible log header')
                header = row
            elif row['type'] == 'event':
                events.append(row)
            elif row['type'] == 'sample':
                samples.append(row)
    if not header:
        raise ValueError(f'{path.name}: missing header')
    return digest.hexdigest(), header, events, samples


def task_events(path, records, session, extra=()):
    events = {}
    actions = ('water_task', 'water_setup', 'motion_envelope', 'motion_mapping') + extra
    for row in records:
        if row['action'] in actions:
            event = dict(item.split('=', 1) for item in row['detail'].split())
            if event['session'] == str(session):
                if row['action'] in events or row['result']:
                    raise ValueError(f'{path.name}: ambiguous task metadata')
                events[row['action']] = event
    if events.keys() != set(actions):
        raise ValueError(f'{path.name}: missing task metadata for S{session}')
    return events


def task_config(path, events, first, session, trial, contract):
    t, setup, e = (events[k] for k in ('water_task', 'water_setup', 'motion_envelope'))
    mapping = events['motion_mapping']
    if (setup['proof'] != contract[-1] or setup['log'] != '1' or e['task'] != '1' or
            int(e['water']) != trial or setup['prior_mN'] != e['prior_mN'] or
            mapping['ch'] != '1/0/4/3' or mapping['dir'] != '-1/-1/-1/-1' or
            mapping['center'] != '1500/1500/0/1500/1500' or float(mapping['flap']) != 120 or
            mapping['span'] != '1000/1000/1000/1000'):
        raise ValueError(f'{path.name}: incompatible plan or installation')
    # Same order as WATER_TASK_FIELDS. Event values have the board's print precision.
    config = [first['uptime_ms'], session, int(setup['plan']), int(e['wrist']),
              int(e['prior_mN']), int(e['w4_extra_um']), int(setup['ballast_g']),
              int(t['wait']) / 1000, float(t['run'])]
    for name in ('hz', 'ab', 'z', 'yaw', 'fwd'):
        config.extend(map(float, t[name].split('/')))
    if len(config) != 21 or (trial == 11 and config[-1] <= 0):
        raise ValueError('invalid task or missing forward request')
    return ' '.join(map(str, config))


def sensor_line(s, n):
    # Repeated samples of one accepted conversion must have one timestamp.
    stamp = s['uptime_ms'] - int(s['depth_sample_age_ms'][0])
    data = [s['seq'], n, s['flags'], s['allocation_flags'], int(s['imu_age_ms'][0]),
            stamp, s['depth_rejections'], *s['rpy_deg'], *s['rate_dps'],
            *(s[k][0] for k in ('target_yaw_deg', 'depth_m', 'depth_target_m',
                                'depth_error_m', 'depth_rate_mps', 'depth_raw_m'))]
    if len(data) != 19 or not all(map(math.isfinite, data)):
        raise ValueError(f"invalid sensor frame {s['seq']}")
    return ' '.join(map(str, data))


def load(path, session, trial, contract):
    digest, _, records, rows = read_log(path, contract)
    samples = [s for s in rows if s['session'] == session]
    if not samples or samples[0]['control_ticks'] not in (1, 2):
        raise ValueError(f'{path.name}: missing session start')
    events = task_events(path, records, session)
    config = task_config(path, events, samples[0], session, trial, contract)
    e = events['motion_envelope']
    lines = []
    for i, s in enumerate(samples):
        n = samples[i+1]['control_ticks'] - s['control_ticks'] if i+1 < len(samples) else 1
        s['ms'] = 5 * (s['control_ticks'] - samples[0]['control_ticks'])
        skew = s['uptime_ms'] - samples[0]['uptime_ms'] - s['ms']
        # Enabled, active, IMU fresh, protection enabled/not latched and depth valid.
        # Bits 3 (saturation) and 7 (rejected conversion) are observations, not failures.
        if (s['water_id'] != trial or s['water_wrist'] != int(e['wrist']) or s['controller_id'] != 3 or
                s['seq'] != samples[0]['seq'] + i or s['revision'] != samples[0]['revision'] or
                s['flags'] & 0x77 != 0x67 or s['missed_deadlines'] or not 1 <= n <= 30 or abs(skew) > 5):
            raise ValueError(f"{path.name}: invalid timing, state or sequence at {s['seq']}")
        lines.append(sensor_line(s, n))
    meta = dict(sha256=digest, session=session, trial=trial, samples=len(samples),
                seq=[samples[0]['seq'], samples[-1]['seq']], task=events['water_task'], wrist=e['wrist'],
                first_tick=samples[0]['control_ticks'], last_tick=samples[-1]['control_ticks'],
                rejected_samples=sum(bool(s['flags'] & 128) for s in samples),
                depth_rejections=samples[-1]['depth_rejections'])
    return meta, samples, config + '\n' + '\n'.join(lines) + '\n'


def replay(exe, env, out, trial, maneuver, payload, samples, *, fast_stroke=False, pool=False, wrist_assist=False):
    if wrist_assist and (fast_stroke or not maneuver or trial != 16):
        raise ValueError('wrist replay needs normal-stroke #16 maneuver')
    mode = 'wrist_assist' if wrist_assist else 'fast_stroke' if fast_stroke else 'maneuver' if maneuver else 'ordinary'
    args = [exe]
    if wrist_assist:
        args.append('--wrist-assist')
    elif pool or fast_stroke:
        args.append('--fast-stroke' if fast_stroke else '--pool-160')
    result = subprocess.run(args, input=f'{trial} {int(maneuver)} {payload}', env=env,
                            stdout=subprocess.PIPE, text=True, check=True)
    rows = [{k: int(v) if k in ('ms', 'seq', 'flags', 'pwm_clip_mask') else float(v) for k, v in row.items()}
            for row in csv.DictReader(io.StringIO(result.stdout))]
    if (len(rows) != 1 + samples[-1]['ms'] // 5 or
            any(r['ms'] != i*5 or not all(map(math.isfinite, r.values())) for i, r in enumerate(rows)) or
            any(rows[s['ms']//5]['seq'] != s['seq'] for s in samples)):
        raise ValueError(f'#{trial}: invalid control trace')
    if out is not None:
        (out / f'{trial}_{mode}.csv').write_text(result.stdout, encoding='ascii')
    return rows


def stats(rows):
    def mean(key):
        return fmean(r[key] for r in rows)

    def span(key):
        values = [r[key] for r in rows]
        return [min(values), max(values)]

    return dict(n=len(rows), hz=mean('hz'), hz_range=span('hz'),
                pwm_a_peak_deg=.09*max(abs(r[k]-1500) for r in rows for k in ('pwm1_us', 'pwm4_us')),
                pwm_b_peak_deg=.06*max(abs(r[k]-1500) for r in rows for k in ('pwm0_us', 'pwm3_us')),
                abs_yaw_cmd=(fmean(abs(r['yaw_cmd']) for r in rows)
                             if all(r['yaw_cmd'] is not None for r in rows) else None),
                abs_eq_deg=fmean(abs(r['eq_deg']) for r in rows), warp=mean('warp'),
                a_deg=mean('a_deg'), b_deg=mean('b_deg'), trim_mn=mean('trim_mn'),
                trim_range_mn=span('trim_mn'), trim_end_mn=rows[-1]['trim_mn'],
                saturation_pct=100*mean('saturated'),
                **{f'{name}_pct': 100*fmean(bool(r['flags'] & bit) for r in rows)
                   for name, bit in BITS.items()})


def recorded(samples):
    # Original 50 Hz commands only. Depth and yaw are observations, not outcomes of replay.
    rows = []
    for s in samples:
        g = s['gait_parameters']
        rows.append(dict(hz=s['frequency_hz'], yaw_cmd=s.get('yaw_channel_command'), eq_deg=g[5],
                         warp=g[1], a_deg=g[8], b_deg=g[10], trim_mn=1000*s['depth_integral_force_n'][0],
                         saturated=bool(s['flags'] & 8), flags=s['allocation_flags'],
                         **{f'pwm{i}_us': s['pwm_us'][i] for i in (0, 1, 3, 4)}))
    return dict(**stats(rows), abs_yaw_error_deg=fmean(abs(s['yaw_error_deg'][0]) for s in samples),
                depth_error_cm=100*fmean(s['depth_error_m'][0] for s in samples))


def commands(rows, samples):
    limit = rows[0]['a_limit_deg']
    paired = [rows[(s['ms'] - rows[0]['ms'])//5]['hz'] - s['frequency_hz'] for s in samples]
    return dict(**stats(rows), paired_hz_delta=fmean(paired), paired_hz_mae=fmean(map(abs, paired)),
                a_limit_deg=limit, a_peak_deg=max(r['a_peak_deg'] for r in rows),
                b_peak_deg=max(r['b_peak_deg'] for r in rows),
                a_at_limit_pct=100*fmean(r['a_peak_deg'] >= limit-.0001 for r in rows),
                b_at_limit_pct=100*fmean(r['b_peak_deg'] >= 39.9999 for r in rows),
                turn_pct=100*fmean(r['turn'] for r in rows),
                yaw_bias_end_dps=rows[-1]['yaw_bias_dps'],
                yaw_lost_pct=100*fmean(r['yaw_lost'] for r in rows),
                forward_positive_pct=100*fmean(r['forward_target_n'] > 0 for r in rows),
                forward_fraction=fmean(r['forward_fraction'] for r in rows),
                forward_target_n=fmean(r['forward_target_n'] for r in rows))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--cc', required=True)
    for name in ('output', 's1', 's2'):
        p.add_argument('--' + name, type=Path, required=True)
    args = p.parse_args()
    out = args.output.resolve()
    exe, env, contract = build(args.cc, out)
    report = dict(protocol=contract[0], tick_ms=5,
                  method='Zero-order hold from first observed control tick through last, [start,end) s. '
                         'Recorded=50 Hz; replay=200 Hz; paired errors at log ticks only. '
                         'Peaks are command envelopes or rounded PWM equivalents, not measured angles. '
                         'Assumed successful writes. No simulated depth or attitude response.')
    print(report['method'])
    print('log window  source        Hz   |yaw|  |EQ|    W    sat%   trim_mN  peak_A/B_deg')
    for session, path, trial, proposed in ((1, args.s1, 15, 15), (2, args.s2, 11, 16)):
        meta, samples, payload = load(path, session, trial, contract)
        label = f'S{session}'
        report[label] = meta
        meta['windows'] = {}
        windows = [(0, None)] + (WINDOWS if session == 1 else [])
        for mode, task in (('recorded', trial), ('ordinary', trial), ('maneuver', proposed)):
            if mode != 'recorded':
                trace = replay(exe, env, out, task, mode == 'maneuver', payload, samples)
            for start, end in windows:
                name = f'{start}-{end}' if end else 'all'
                part = [s for s in samples if s['ms'] >= start*1000 and (not end or s['ms'] < end*1000)]
                if not part or (end and samples[-1]['ms'] < end*1000):
                    raise ValueError(f'{label}: incomplete window {name}')
                if mode == 'recorded':
                    v = recorded(part)
                    peak = '-'
                else:
                    v = commands(trace[start*200:end*200 if end else None], part)
                    peak = f"{v['a_peak_deg']:.2f}/{v['b_peak_deg']:.2f}"
                meta['windows'].setdefault(name, {})[f'{task}_{mode}'] = v
                yaw = '-' if v['abs_yaw_cmd'] is None else f"{v['abs_yaw_cmd']:.3f}"
                print(f"{label}  {name:5}  {task} {mode:8} {v['hz']:5.3f}  {yaw:>5}"
                      f"  {v['abs_eq_deg']:5.2f} {v['warp']:6.3f} {v['saturation_pct']:6.2f}"
                      f"  {v['trim_mn']:7.2f}   {peak}")
        # The measured response was to the original task. Keep any new sign-fault
        # latch intact and separate its impact from the earlier cruise commands.
        lost = next((r['ms'] for r in trace if r['yaw_lost']), None)
        meta['maneuver_yaw_lost_ms'] = lost
        if lost:
            before = [s for s in samples if s['ms'] < lost]
            prior = commands(trace[:lost//5], before)
            meta['windows']['before_yaw_lost'] = {
                f'{trial}_recorded': recorded(before), f'{proposed}_maneuver': prior}
            print(f"{label} #{proposed} yaw_lost at {lost} ms on fixed inputs; before latch: "
                  f"{prior['hz']:.3f} Hz, forward target > 0 on {prior['forward_positive_pct']:.1f}% of ticks")
    (out / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
