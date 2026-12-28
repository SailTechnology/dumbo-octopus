"""Replay 00617bc pool commands through the local controller, without device IO.

python -B -X utf8 replay_r66_160.py --cc clang --output OUT [--logs PATH_TO_1.6.0]
"""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
from statistics import fmean
import subprocess
import sys
from tempfile import TemporaryDirectory
from typing import NamedTuple

# The portable Windows runtime uses an isolated python312._pth.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import replay_r66_maneuver as host


LOGS = host.ROOT.parents[1] / 'docs/experiments/pool-20261221/1.6.0'
DEVICE = 'ac276ed30abc'
SHA256 = {
    114203392: '64ab3172527af2f2b76d4eda488d4c44deb23be21112c9483c9e1bf3ae1e240d',
    2914851463: 'bce03341cd857018972be7f8a300bc388aae5780b08a07e2611d1c96647bda8b',
}
TICK_MS = 5
HZ = 1000 // TICK_MS
FAST_STEP_DPS = 60 / .066
PLAN_EPS_DPS = .001
AXES = {'a': ((1, 4), .09), 'b': ((0, 3), .06)}  # channels, degrees/us
CHANNELS = (1, 4, 0, 3)
GAIT = ('hz', 'warp', 'br', 'dw', 'ar', 'eq_deg', 'rb_deg', 'fb_deg', 'a_deg', 'ap_deg', 'b_deg', 'da_deg')
ALLOCATION_HELD, ACTIVE, REVERSE = 2, 1 << 25, 1 << 30  # allocation_flags, not sample.flags


class Case(NamedTuple):
    boot: int
    session: int
    trial: int
    seq: tuple
    ticks: tuple
    forward: int
    stop: str
    windows: tuple

    @property
    def key(self):
        return f'{self.boot}_S{self.session}'

    @property
    def truncated(self):
        return self.boot == 2914851463 and self.session == 1


CASES = (
    Case(114203392, 2, 15, (176, 4567), (3, 17571), 100, 'manual_control_stop',
         ((11.7, 14.9), (20, 25), (56, 61))),
    Case(2914851463, 1, 16, (1342, 6908), (5369, 27633), 0, 'manual_control_stop',
         ((36.5, 43), (54.1, 56.5), (66.7, 72))),
    Case(2914851463, 2, 16, (6909, 9341), (3, 9735), 100, 'yaw_probe_power',
         ((5, 19), (30, 37.5))),
)
# Only the pinned exports may use these non-4-tick intervals (seq -> ticks, logger ms).
INTERVALS = {
    (114203392, 176): (7, 34), (114203392, 177): (5, 25),
    (114203392, 2691): (3, 22), (114203392, 2692): (5, 18),
    (2914851463, 6909): (8, 38),
}


def archive(folder, boot, contract):
    files = list(folder.glob(f'{DEVICE}_{boot}_*.jsonl'))
    if len(files) != 1:
        raise ValueError(f'{folder}: expected one export for boot {boot}')
    path = files[0]
    digest, h, records, samples = host.read_log(path, contract)
    if digest != SHA256[boot]:
        raise ValueError(f'{path.name}: unexpected SHA-256 {digest}')
    first, end = (1, 4567) if boot == 114203392 else (1342, 9341)
    if (h['device_id'] != DEVICE or h['boot_id'] != boot or h['sample_transfer'] != 'DML1' or
            h['pwm_semantics'] != 'commanded_pulse_us_not_measured_angle' or
            (h['sample_first'], h['sample_end']) != (first, end) or
            h['sample_capacity_wrapped'] != (first > 1) or
            [s['seq'] for s in samples] != list(range(first, end+1)) or
            [e['seq'] for e in records] != list(range(1, len(records)+1))):
        raise ValueError(f'{path.name}: invalid export or ring coverage')
    print(f'{path.name}  SHA-256 OK {digest}')
    return path, records, samples


def termination(case, records, last_ms):
    # State events have session IDs. The trial result has none; bind it to
    # the first motion-off event, not to a subsequent manual acknowledgement.
    stops = []
    for row in records:
        if row['action'] == 'state':
            e = dict(item.split('=', 1) for item in row['detail'].split())
            if (int(e['session']) == case.session and e['motion'] == e['pwm'] == '0' and
                    e['reason'] != 'pool_trial_wait_placement'):
                stops.append(dict(event_seq=row['seq'], uptime_ms=row['uptime_ms'], reason=e['reason']))
    if not stops or stops[0]['reason'] != case.stop or stops[0]['uptime_ms'] < last_ms:
        raise ValueError(f'{case.key}: inconsistent stop event')
    stop = stops[0]
    result = next(e for e in records if e['action'] == 'pool_trial' and e['seq'] > stop['event_seq'])
    detail = dict(item.split('=', 1) for item in result['detail'].split())
    fault = case.stop == 'yaw_probe_power'
    if (int(detail['trial']) != case.trial or detail['reason'] != case.stop or
            detail['state'] != ('4' if fault else '5') or result['result'] != (-1 if fault else 0)):
        raise ValueError(f'{case.key}: unexpected pool result')
    return dict(**stop, fault=fault, trial_result=result['result'], result_event_seq=result['seq'],
                ms_after_last_sample=stop['uptime_ms']-last_ms, later_stops=stops[1:])


def validate(case, rows, revision, wrist, limits):
    first, last = rows[0], rows[-1]
    if ((first['seq'], last['seq']) != case.seq or
            (first['control_ticks'], last['control_ticks']) != case.ticks):
        raise ValueError(f'{case.key}: incomplete or shifted session')
    intervals, skews, exceptions = Counter(), [], []
    max_imu = max_depth = previous_stamp = max_gap = 0
    lines = []
    for i, s in enumerate(rows):
        seq, tick = s['seq'], s['control_ticks']
        where = f'{case.key} seq={seq} tick={tick}'
        if (s['session'] != case.session or s['water_id'] != case.trial or s['water_wrist'] != wrist or
                s['controller_id'] != 3 or seq != case.seq[0]+i or s['revision'] != revision or
                s['flags'] & 0x77 != 0x67 or not s['allocation_flags'] & ACTIVE or
                s['missed_deadlines'] or s['imu_timing_errors'] or s['imu_invalid_frames']):
            raise ValueError(f'{where}: invalid controller, deadline, state or sequence')
        # ms is relative only for the host process. The window clock is tick/200,
        # even for the truncated ring where the first visible tick is 5369.
        s['ms'] = TICK_MS * (tick - case.ticks[0])
        skew = s['uptime_ms'] - first['uptime_ms'] - s['ms']
        skews.append(skew)
        if abs(skew) > 5 and (case.boot, seq, skew) != (114203392, 2692, 6):
            raise ValueError(f'{where}: unexplained logger skew {skew} ms')
        n = 1  # stop on the last sample, without a trailing nominal hold
        if i+1 < len(rows):
            following = rows[i+1]
            n = following['control_ticks'] - tick
            dt = following['uptime_ms'] - s['uptime_ms']
            expected = INTERVALS.get((case.boot, seq))
            valid_interval = (n, dt) == expected if expected else n == 4 and abs(dt-n*TICK_MS) <= 5
            if not 1 <= n <= 30 or not valid_interval:
                raise ValueError(f'{where}: unexpected interval {n} ticks / {dt} ms')
            max_gap = max(max_gap, dt)
            intervals[n] += 1
            if expected:
                exceptions.append(dict(seq=seq, ticks=n, uptime_delta_ms=dt, skew_ms=skew))
        imu, age = s['imu_age_ms'][0], s['depth_sample_age_ms'][0]
        stamp = s['uptime_ms'] - age
        held_ms = 0 if case.truncated else (n-1)*TICK_MS
        tick_age = age if case.truncated else age-skew
        # Check both the recorded age and the accepted conversion on the replay
        # clock. Never refresh a repeated/rejected pressure sample on a held tick.
        if (not imu.is_integer() or not age.is_integer() or min(imu, age, tick_age) < 0 or
                stamp < previous_stamp or imu+held_ms > limits['imu_ms'] or
                max(age, tick_age)+held_ms > limits['depth_ms']):
            raise ValueError(f'{where}: expired or invalid IMU/depth age {imu}/{age} ms, hold {held_ms} ms')
        max_imu = max(max_imu, imu+held_ms)
        max_depth = max(max_depth, max(age, tick_age)+held_ms)
        previous_stamp = stamp
        if not case.truncated:
            lines.append(host.sensor_line(s, n))
    timing = dict(interval_ticks=dict(intervals), skew_ms=[min(skews), max(skews)],
                  exceptional_intervals=exceptions, max_uptime_interval_ms=max_gap,
                  max_imu_age_ms=max_imu, max_depth_age_ms=max_depth,
                  missed_deadlines=0, depth_rejections=[first['depth_rejections'], last['depth_rejections']],
                  depth_rejected_seq=[s['seq'] for s in rows if s['flags'] & 128],
                  imu_held_seq=[s['seq'] for s in rows if s['allocation_flags'] & host.BITS['imu_held']])
    return timing, lines


def recorded(s):
    g = s['gait_parameters']  # U_F, U_W, U_BR, U_DW, U_AR, U_EQ, U_RB, U_FB, U_A, U_AP, U_B, U_DA
    if len(g) != 12 or g[0] != s['frequency_hz'] or not 0 <= s['phase_rad'] < math.tau:
        raise ValueError(f"invalid gait at seq={s['seq']}")
    return dict(control_ticks=s['control_ticks'], seq=s['seq'], phase_rad=s['phase_rad'],
                **dict(zip(GAIT, g)), stroke_ratio=0., lift_ratio=0., ratio_plus=1., ratio_minus=1.,
                saturated=int(bool(s['flags'] & 8)), flags=s['allocation_flags'],
                yaw_lost=int(s['yaw_lost']), **{f'pwm{j}_us': s['pwm_us'][j] for j in CHANNELS})


def speeds(rows, limits, fast):
    plan_limit = limits['plan_dps'][fast]
    step_limit = min(limits['step_dps'][fast], FAST_STEP_DPS)
    last = None
    for r in rows:
        tick = r['control_ticks']
        w, dw = r['warp'], r['dw']
        plus, minus = r['ratio_plus'], r['ratio_minus']
        if (r['stroke_ratio'] != limits['stroke_ratio'][fast] or abs(w) > .300001 or
                r['lift_ratio'] != limits['lift_ratio'][fast] or r['ar'] != r['br'] or
                not 0 <= r['ar'] <= min(.4, max(0, (r['lift_ratio']-1)/2)) + 1e-7 or
                not 1 <= min(plus, minus) <= max(plus, minus) <= (2 if fast else 1)):
            raise ValueError(f"invalid warp, timing or ratio at seq={r['seq']} tick={tick}")
        # Ratio belongs to the same side as W +/- DW. Do not multiply the
        # global maximum by a user setting that the current gait may not reach.
        base = math.tau * r['hz'] * max(r['a_deg'], r['b_deg'])
        r['abs_dw'], r['abs_w'] = abs(dw), abs(w)
        r['base_dps'] = base * (1 + abs(w) + abs(dw))
        retime = 2 * abs(r['ar'])
        r['plan_plus_dps'] = base * (1 + abs(w+dw) + retime) * plus
        r['plan_minus_dps'] = base * (1 + abs(w-dw) + retime) * minus
        r['planned_dps'] = max(r['plan_plus_dps'], r['plan_minus_dps'])
        r['plan_excess_dps'] = max(0., r['planned_dps'] - plan_limit)
        r['pwm_a_dps'] = r['pwm_b_dps'] = r['pwm_dps'] = None
        if last is not None:
            dt = tick - last['control_ticks']
            for axis, (channels, scale) in AXES.items():
                step = max(abs(r[f'pwm{j}_us']-last[f'pwm{j}_us']) for j in channels)
                r[f'pwm_{axis}_dps'] = step * (scale*HZ) / dt
            r['pwm_dps'] = max(r['pwm_a_dps'], r['pwm_b_dps'])
        # Float projection uses a 0.0001 degree tolerance in r66_coord.h.
        if (not math.isfinite(r['planned_dps']) or r['base_dps'] > limits['plan_dps'][0]+PLAN_EPS_DPS or
                r['plan_excess_dps'] > PLAN_EPS_DPS or
                (last is not None and r['pwm_dps'] > step_limit)):
            raise ValueError(f"speed envelope at seq={r['seq']} tick={tick}: "
                             f"plan={r['planned_dps']} PWM={r['pwm_dps']}")
        last = r


def direction(eq):
    if min(eq) < 0 < max(eq):
        return 'mixed'
    return '+' if max(eq) > 0 else '-' if min(eq) < 0 else '0'


def commands(rows):
    def mean(k):
        return fmean(r[k] for r in rows)

    def flag(bit):
        return 100*fmean(bool(r['flags'] & bit) for r in rows)

    # DML1 has only the allocation flag, not 5 ms pre-limit pulses.
    masks = [r['pwm_clip_mask'] for r in rows] if 'pwm_clip_mask' in rows[0] else None

    def clip_count(axis):
        if masks is None:
            return None
        return sum(bool(mask & (1 << ch)) for mask in masks for ch in AXES[axis][0])

    eq = [r['eq_deg'] for r in rows]
    return dict(n=len(rows), eq_direction=direction(eq), hz=mean('hz'), a_deg=mean('a_deg'),
                b_deg=mean('b_deg'), eq_deg=mean('eq_deg'), abs_eq_deg=fmean(map(abs, eq)),
                abs_dw=mean('abs_dw'), abs_w=mean('abs_w'), stroke_ratio=rows[0]['stroke_ratio'],
                lift_ratio=rows[0]['lift_ratio'], ar_mean=mean('ar'), br_mean=mean('br'),
                ar_peak=max(r['ar'] for r in rows), ar_nonzero=sum(r['ar'] != 0 for r in rows),
                ratio_plus_mean=mean('ratio_plus'), ratio_minus_mean=mean('ratio_minus'),
                ratio_peak=max(max(r['ratio_plus'], r['ratio_minus']) for r in rows),
                base_mean_dps=mean('base_dps'), base_peak_dps=max(r['base_dps'] for r in rows),
                planned_mean_dps=mean('planned_dps'),
                planned_peak_dps=max(r['planned_dps'] for r in rows),
                plan_excess_peak_dps=max(r['plan_excess_dps'] for r in rows),
                plan_above_nominal=sum(r['plan_excess_dps'] > 0 for r in rows),
                pwm_peak_dps=max(r['pwm_dps'] for r in rows[1:]),
                pwm_a_peak_dps=max(r['pwm_a_dps'] for r in rows[1:]),
                pwm_b_peak_dps=max(r['pwm_b_dps'] for r in rows[1:]),
                pwm_clip_ticks=sum(map(bool, masks)) if masks is not None else None,
                pwm_a_clip_count=clip_count('a'), pwm_b_clip_count=clip_count('b'),
                pwm_clipped_flags=sum(bool(r['flags'] & host.BITS['pwm_clipped']) for r in rows),
                pwm_clipped_pct=flag(host.BITS['pwm_clipped']), allocation_held_pct=flag(ALLOCATION_HELD),
                saturation_pct=100*mean('saturated'),
                reverse_pct=flag(REVERSE), yaw_lost_pct=100*mean('yaw_lost'))


def paired(record, trace, first_tick):
    # No upsampling of logged commands, and no pairing against the held seq alone.
    pairs = [(s, trace[s['control_ticks']-first_tick]) for s in record]
    if any(s['seq'] != r['seq'] or s['control_ticks'] != r['control_ticks'] for s, r in pairs):
        raise ValueError('misaligned paired commands')
    delta = {k: fmean(r[k]-s[k] for s, r in pairs)
             for k in ('hz', 'a_deg', 'b_deg', 'eq_deg', 'abs_dw', 'abs_w', 'base_dps', 'planned_dps')}
    pwm = [abs(r[f'pwm{j}_us'] - s[f'pwm{j}_us']) for s, r in pairs for j in CHANNELS]
    return dict(n=len(pairs), mean_delta=delta, pwm_mae_us=fmean(pwm), pwm_max_error_us=max(pwm))


def compare_gaits(normal, fast):
    # Equal model coordinates are a design intent, not an assumption: the
    # actual PWM slew gate may hold a candidate on one timeline only.
    peaks = {key: 0. for key in GAIT if key not in ('ar', 'br')}
    changed = 0
    first = last = first_trim = None
    for a, b in zip(normal, fast, strict=True):
        if first_trim is None and a['trim_mn'] != b['trim_mn']:
            first_trim = dict(tick=a['control_ticks'], maneuver_mn=a['trim_mn'], fast_mn=b['trim_mn'])
        different = False
        for key in peaks:
            delta = abs(a[key]-b[key])
            peaks[key] = max(peaks[key], delta)
            different |= delta > 0
        if different:
            changed += 1
            last = a['control_ticks']
            if first is None:
                first = last
    return dict(compared_ticks=len(normal), changed_ticks=changed, first_tick=first, last_tick=last,
                first_trim_difference=first_trim, peak_abs_delta=peaks)


def rotation(samples):
    # Only original, measured headings. Sum wrapped increments, including the
    # +180/-180 crossing in #16 S1, rather than using body gyro Z as yaw rate.
    yaw = [s['rpy_deg'][2] for s in samples]
    return math.fsum(math.remainder(y-x, 360) for x, y in zip(yaw, yaw[1:]))


def observations(samples, start, end):
    a, b = samples[start], samples[min(end, len(samples)-1)]
    delta = rotation(samples[start:end+1])
    seconds = (b['control_ticks'] - a['control_ticks']) / HZ
    depth = [100*s['depth_error_m'][0] for s in samples[start:end]]
    return dict(net_yaw_deg=delta, net_yaw_dps=delta/seconds,
                yaw_direction='+' if delta > 0 else '-' if delta < 0 else '0',
                depth_error_cm=fmean(depth), depth_mae_cm=fmean(map(abs, depth)),
                depth_range_cm=[min(depth), max(depth)])


def windows(case, samples):
    ticks = [s['control_ticks'] for s in samples]
    # 'all' includes startup, partial strokes and every retained anomaly.
    yield 'all', 0, len(samples), dict(ticks=[ticks[0], ticks[-1]+1])
    edges = [i for i in range(1, len(samples)) if samples[i]['phase_rad'] < samples[i-1]['phase_rad']]
    for left, right in case.windows:
        lo, hi = round(left*HZ), round(right*HZ)
        cuts = [i for i in edges if lo <= ticks[i] < hi]
        if lo < ticks[0] or hi > ticks[-1]+1 or len(cuts) < 2:
            raise ValueError(f'{case.key} {left}-{right}: insufficient whole beats')
        start, end = cuts[0], cuts[-1]
        # Count observed opposite rotation only on single-sign issued EQ
        # beats. This is descriptive, not the firmware's reverse latch test.
        single, opposed = 0, []
        for i, j in zip(cuts, cuts[1:]):
            sign = direction([s['gait_parameters'][5] for s in samples[i:j]])
            if sign in ('+', '-'):
                single += 1
                if rotation(samples[i:j+1]) * (1 if sign == '+' else -1) < 0:
                    opposed.append(samples[i]['seq'])
        yield f'{left}-{right}', start, end, dict(
            ticks=[ticks[start], ticks[end]], beats=len(cuts)-1, requested_s=[left, right],
            recorded_single_sign_beats=single, recorded_opposed_beat_seq=opposed,
            trimmed_ms=[(ticks[start]-lo)*TICK_MS, (hi-ticks[end])*TICK_MS],
            phase_edge_seq=[samples[i]['seq'] for i in cuts])


def summarize(case, samples, traces):
    results = {}
    for name, start, end, span in windows(case, samples):
        lo, hi = span['ticks']
        obs = observations(samples, start, end)
        record = traces['recorded'][start:end]
        modes = {'recorded': commands(record)}
        for mode, trace in traces.items():
            if mode == 'recorded':
                continue
            part = trace[lo-case.ticks[0]:hi-case.ticks[0]]
            modes[mode] = dict(**commands(part), paired_vs_160=paired(record, trace, case.ticks[0]))
        results[name] = dict(**span, observed_160=obs, commands=modes)
        label = 'all retained'
        if 'beats' in span:
            label = (f"{name}s {span['beats']} beats, 1.6.0 opposed/single-sign="
                     f"{len(span['recorded_opposed_beat_seq'])}/{span['recorded_single_sign_beats']}")
        print(f"  {label} ticks=[{lo},{hi})  1.6.0 only: yaw={obs['net_yaw_dps']:+.3f} deg/s"
              f"  depth err={obs['depth_error_cm']:+.2f} cm range=[{obs['depth_range_cm'][0]:+.2f},"
              f"{obs['depth_range_cm'][1]:+.2f}]")
        for mode, m in modes.items():
            clips = ('n/a' if m['pwm_clip_ticks'] is None else
                     f"{m['pwm_clip_ticks']}/{m['pwm_a_clip_count']}/{m['pwm_b_clip_count']}")
            print(f"    {mode:11} {m['eq_direction']:>5} {m['hz']:5.3f} {m['a_deg']:5.2f} {m['b_deg']:5.2f}"
                  f" {m['eq_deg']:+5.2f} {m['abs_dw']:5.3f} {m['abs_w']:5.3f}"
                  f" {m['ar_mean']:5.3f} {m['ratio_plus_mean']:4.2f}/{m['ratio_minus_mean']:4.2f}"
                  f" {m['planned_mean_dps']:6.1f} {m['planned_peak_dps']:6.1f}"
                  f" {m['pwm_a_peak_dps']:5.1f}/{m['pwm_b_peak_dps']:5.1f} {clips:>9}"
                  f" {m['pwm_clipped_pct']:6.2f} {m['allocation_held_pct']:6.2f}"
                  f" {m['saturation_pct']:6.2f} {m['reverse_pct']:6.2f} {m['yaw_lost_pct']:6.2f}")
    return results


def session(case, path, records, samples, contract, limits, exe, env, out, wrist_assist=False):
    events = host.task_events(path, records, case.session, ('motion_config', 'maneuver_cfd'))
    config = host.task_config(path, events, samples[0], case.session, case.trial, contract)
    setup, envelope = events['water_setup'], events['motion_envelope']
    if (setup['maneuver'] != '1' or setup['end'] != 'manual' or
            setup['strategy'] != contract[0] or envelope['map'] != contract[0] or
            events['maneuver_cfd']['paired_sha'] != limits['paired_sha'] or
            float(events['water_task']['fwd']) != case.forward or envelope['wrist'] != '2'):
        raise ValueError(f'{case.key}: incompatible maneuver task or CFD reference')
    timing, lines = validate(case, samples, int(events['motion_config']['rev']), int(envelope['wrist']), limits)
    stop = termination(case, records, samples[-1]['uptime_ms'])
    meta = dict(boot_id=case.boot, session=case.session, trial=case.trial, sha256=SHA256[case.boot],
                file=path.name, seq=case.seq, ticks=case.ticks, samples=len(samples), timing=timing,
                termination=stop, task=events['water_task'], setup=setup,
                replayed=not case.truncated, missing_seq=[1, 1341] if case.truncated else None,
                cold_start_tick=None if case.truncated else case.ticks[0])
    label = f'forward={case.forward}%' if case.trial == 16 else 'heading, ballast=40g'
    print(f"\n#{case.trial} {case.key} {label}  seq={case.seq} ticks={case.ticks} n={len(samples)}"
          f" stop={stop['reason']} at {stop['uptime_ms']}ms result={stop['trial_result']}")
    for e in stop['later_stops']:
        print(f"  Later event: {e['reason']} at {e['uptime_ms']}ms")
    print(f"  skew_ms={timing['skew_ms']} max gap={timing['max_uptime_interval_ms']}ms"
          f" IMU held={len(timing['imu_held_seq'])} pressure rejected={len(timing['depth_rejected_seq'])}")
    for e in timing['exceptional_intervals']:
        print(f"  seq={e['seq']}: {e['ticks']} ticks / {e['uptime_delta_ms']}ms, skew={e['skew_ms']}ms")
    traces = {'recorded': [recorded(s) for s in samples]}
    if case.truncated:
        print('  OBSERVATION ONLY: ring lost seq 1-1341. No reconstruction, no replay.')
    else:
        print(f'  Cold start at tick {case.ticks[0]}; no preceding ticks, no post-stop hold.')
        payload = '\n'.join([config, *lines]) + '\n'
        modes = ['maneuver', 'fast_stroke']
        if wrist_assist and case.trial == 16:
            modes.append('wrist_assist')
        for mode in modes:
            trace = host.replay(exe, env, None, case.trial, True, payload, samples,
                                pool=True, fast_stroke=mode == 'fast_stroke', wrist_assist=mode == 'wrist_assist')
            for i, r in enumerate(trace):
                r['control_ticks'] = case.ticks[0]+i
            traces[mode] = trace
        if 'wrist_assist' in traces:
            trace = traces['wrist_assist']
            starts = [r['control_ticks'] for a, r in zip(trace, trace[1:]) if r['pulses'] > a['pulses']]
            meta['virtual_wrist'] = dict(pulse_start_ticks=starts, end_phase=int(trace[-1]['assist_phase']),
                                         peak_up_eq_mn=max(r['up_eq_mn'] for r in trace),
                                         peak_gap_eq_mn=max(r['gap_eq_mn'] for r in trace))
            print('  Simulated empty wrist, no plant response:', meta['virtual_wrist'])
        diff = compare_gaits(traces['maneuver'], traces['fast_stroke'])
        meta['fast_vs_maneuver_q_excluding_ar_br'] = diff
        print(f"  q excluding AR/BR: {diff['changed_ticks']}/{diff['compared_ticks']} ticks differ"
              f" (first={diff['first_tick']}, last={diff['last_tick']})")
    for mode, trace in traces.items():
        fast = mode == 'fast_stroke'
        speeds(trace, limits, fast)
        with (out / f'{case.key}_{mode}.csv').open('w', newline='', encoding='ascii') as f:
            writer = csv.DictWriter(f, fieldnames=trace[0].keys())
            writer.writeheader()
            writer.writerows(trace)
    print('    source      EQdir    Hz     A     B    EQ  |DW|   |W| AR=BR  ratio+/-  planM  planP'
          '    PWMp A/B  clipT/A/B'
          '  clip%  held%   sat%   rev%  lost%')
    meta['windows'] = summarize(case, samples, traces)
    for mode, m in meta['windows']['all']['commands'].items():
        if m['plan_above_nominal']:
            print(f"  {mode}: {m['plan_above_nominal']} rows above nominal plan within float tolerance;"
                  f" max={m['planned_peak_dps']:.9f} deg/s, excess={m['plan_excess_peak_dps']:.9f}")
    return meta


METHOD = (
    'Session seconds = control_ticks/200. Exclude #15 boot short test seq 1-175. '
    'Trim partial beats to first logged frames after phase wraps; same [start,end) ticks for all '
    'commands; yaw uses both boundaries. All retains startup and faults. No gap filling or outlier removal. '
    'Only 1.6.0 measured yaw (unwrapped, positive=increasing) and depth (actual minus target). '
    'Replay holds each visible input until the next recorded control tick; assume successful writes, '
    'no plant response. No rejected conversion refresh. IMU/depth timeout, missed deadline or C error is fatal. '
    'EQdir = issued EQ sign, rev = WATER_M_REVERSE, clip = U_PWM_CLIPPED, held = U_ALLOCATION_HELD. '
    'Base = 2*pi*f*max(A,B)*(1+abs(W)+abs(DW)). Plan = max over both sides of '
    '2*pi*f*max(A,B)*(1+abs(W+/-DW)+2*abs(AR))*effective side ratio; AR=BR. '
    'Plan tolerance 0.001 deg/s. clipT/A/B = changed ticks / A and B channel changes, '
    'unobservable in DML1; clip% is the potentially persistent firmware flag. '
    'PWM peak = integer command differences only (logged intervals: lower bound, replay: 5 ms), '
    'not mechanical speed. Paired deltas = replay minus recorded at logged ticks.'
)


def maneuver_headers():
    names = ('water_task.h', 'r66_water.h', 'r66_coord.h', 'r66_maneuver.h', 'r66_maneuver_model.h',
             'motion_model.h', 'r66_feedback.h', 'r66_wrist_coord.h', 'r66_wrist_assist.h')
    return {name: hashlib.sha256((host.ROOT / 'include' / name).read_bytes()).hexdigest()
            for name in names}


def run(args, out):
    headers = maneuver_headers()
    exe, env, contract = host.build(args.cc, out)
    if headers != maneuver_headers():
        raise ValueError('maneuver headers changed during compilation; rerun')
    limits = json.loads(subprocess.check_output([exe, '--pool-contract'], env=env))
    if (limits['plan_dps'] != [450, 900] or limits['step_dps'][0] != 460 or
            not math.isclose(limits['step_dps'][1], FAST_STEP_DPS, rel_tol=1e-7) or
            limits['stroke_ratio'] != [0, 2] or limits['lift_ratio'] != [0, 1.5]):
        raise ValueError(f'wrong pool speed/ratio contract: {limits}')
    limits['fast_step_exact_dps'] = FAST_STEP_DPS
    limits['plan_float_tolerance_dps'] = PLAN_EPS_DPS
    report = dict(archive_commit='00617bcc5d28c53c731384eba3986760833efbe1', device_id=DEVICE,
                  maneuver_header_sha256=headers, protocol=contract[0], tick_ms=TICK_MS,
                  method=METHOD, contract=limits,
                  modes={'maneuver': dict(maneuver=True, fast_stroke=False, stroke_ratio=0, lift_ratio=0),
                         'fast_stroke': dict(maneuver=True, fast_stroke=True, stroke_ratio=2, lift_ratio=1.5)},
                  sessions={})
    if args.wrist_assist:
        report['modes']['wrist_assist'] = dict(maneuver=True, fast_stroke=False,
            scope='complete #16 only; virtual empty wrist, power and sweep permitted, no plant response')
    print(METHOD)
    print(f'Maneuver: stroke/lift=0/0 plan/step=450/460 deg/s; fast: stroke/lift=2/1.5 '
          f'plan/step=900/{FAST_STEP_DPS:.9f} deg/s, firmware step={limits["step_dps"][1]:.9f}')
    for boot in SHA256:
        path, records, samples = archive(args.logs, boot, contract)
        for case in CASES:
            if case.boot == boot:
                rows = [s for s in samples if s['session'] == case.session]
                report['sessions'][case.key] = session(
                    case, path, records, rows, contract, limits, exe, env, out, args.wrist_assist)
    (out / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--logs', type=Path, default=LOGS)
    parser.add_argument('--wrist-assist', action='store_true', help='also simulate an empty wrist on complete #16 runs')
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    # A failed second boot or C timeout must not mix partial CSVs with an earlier report.
    with TemporaryDirectory(dir=out) as tmp:
        stage = Path(tmp)
        run(args, stage)
        for trace in stage.glob('*.csv'):
            trace.replace(out / trace.name)
        (stage / 'summary.json').replace(out / 'summary.json')
    print(out / 'summary.json')


if __name__ == '__main__':
    main()
