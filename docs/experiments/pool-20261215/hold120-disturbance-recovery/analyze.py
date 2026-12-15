"""Analyze a recovered movement log or the pages downloaded so far."""
import argparse
import collections
import hashlib
import json
import math
import statistics
from pathlib import Path


def scalar(row, key):
    value = row[key]
    return value[0] if isinstance(value, list) else value


def describe(values):
    values = [v for v in values if v is not None and math.isfinite(v)]
    if not values:
        return None
    return dict(mean=statistics.mean(values), minimum=min(values), maximum=max(values),
                rms=math.sqrt(statistics.mean(v * v for v in values)))


def analyze(folder, plot=False):
    log = folder / 'board-log.jsonl'
    if log.exists():
        records = [json.loads(line) for line in log.read_text().splitlines()]
        rows = [r for r in records if r['type'] == 'sample']
        events = [r for r in records if r['type'] == 'event']
    else:
        pages = sorted(folder.glob('samples-*.json'), key=lambda p: int(p.stem.split('-')[1]))
        rows = [r for page in pages for r in json.loads(page.read_text())['rows']]
        events = json.loads((folder / 'events-0.json').read_text())['rows']
    if not rows:
        raise ValueError('No samples downloaded')
    assert [r['seq'] for r in rows] == list(range(rows[0]['seq'], rows[-1]['seq'] + 1))
    start = rows[0]['uptime_ms']
    times = [(r['uptime_ms'] - start) / 1000 for r in rows]
    errors = [100 * (scalar(r, 'depth_m') - scalar(r, 'depth_target_m')) for r in rows]
    yaw = [rows[0]['rpy_deg'][2]]
    for a, b in zip(rows, rows[1:]):
        yaw.append(yaw[-1] + math.remainder(b['rpy_deg'][2] - a['rpy_deg'][2], 360))
    intervals = collections.Counter(b['uptime_ms'] - a['uptime_ms'] for a, b in zip(rows, rows[1:]))
    summary = dict(
        complete=log.exists(), samples=len(rows), first=rows[0]['seq'], last=rows[-1]['seq'],
        span_s=times[-1], intervals_ms=dict(intervals),
        sessions=sorted(set(r['session'] for r in rows)),
        utc_first_ms=rows[0].get('utc_ms'), utc_last_ms=rows[-1].get('utc_ms'),
        depth_target_m=describe([scalar(r, 'depth_target_m') for r in rows]),
        depth_error_cm=describe(errors),
        depth_within_3cm_fraction=sum(abs(e) <= 3 for e in errors) / len(rows),
        yaw_error_deg=describe([scalar(r, 'yaw_error_deg') for r in rows]),
        heading_change_deg=yaw[-1] - yaw[0],
        frequency_hz=describe([r['frequency_hz'] for r in rows]),
        frequency_at_1_2_fraction=sum(r['frequency_hz'] >= 1.195 for r in rows) / len(rows),
        imu_age_ms=describe([scalar(r, 'imu_age_ms') for r in rows]),
        imu_dt_us=dict(collections.Counter(scalar(r, 'imu_dt_us') for r in rows)),
        depth_age_ms=describe([scalar(r, 'depth_sample_age_ms') for r in rows]),
        depth_rejections=rows[-1]['depth_rejections'],
        missed_deadlines=rows[-1]['missed_deadlines'],
        voltage_v=describe([scalar(r, 'voltage_v') for r in rows]),
        current_a=[describe([r['current_a'][i] for r in rows]) for i in range(5)],
        current_missing=[sum(r['current_a'][i] is None for r in rows) for i in range(5)],
        allocation_flag_fractions={str(1 << i): sum(bool(r['allocation_flags'] & (1 << i))
                                                   for r in rows) / len(rows) for i in range(14)},
        pwm_semantics='commands_only_no_measured_joint_angles',
        events=events, windows=[],
    )
    for first in range(0, 120, 5):
        window = [r for r, t in zip(rows, times) if first <= t < first + 5]
        if not window:
            continue
        avg = lambda values: statistics.mean(values)
        summary['windows'].append(dict(
            first_s=first, end_s=first + 5, samples=len(window),
            depth_error_cm=describe([100 * (scalar(r, 'depth_m') - scalar(r, 'depth_target_m'))
                                     for r in window]),
            depth_rate_mps=avg(scalar(r, 'depth_rate_mps') for r in window),
            yaw_error_deg=describe([scalar(r, 'yaw_error_deg') for r in window]),
            roll_deg=avg(r['rpy_deg'][0] for r in window),
            pitch_deg=avg(r['rpy_deg'][1] for r in window),
            gyro_z_dps=avg(r['rate_dps'][2] for r in window),
            frequency_hz=avg(r['frequency_hz'] for r in window),
            vertical_target_n=avg(r['target_wrench'][2] for r in window),
            vertical_residual_n=avg(r['allocation_residual'][2] for r in window),
            yaw_target_nm=avg(r['target_wrench'][3] for r in window),
            yaw_predicted_nm=avg(r['predicted_wrench'][5] for r in window),
            differential_warp=avg(r['gait_parameters'][3] for r in window),
            integral_force_n=avg(scalar(r, 'depth_integral_force_n') for r in window),
            force_limited_fraction=sum(bool(r['allocation_flags'] & 1024) for r in window) / len(window),
        ))
    if log.exists():
        summary['sha256'] = hashlib.sha256(log.read_bytes()).hexdigest()
        (folder / 'analysis.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items() if k != 'events'}, indent=2))
    if plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(5, 1, figsize=(12, 12), sharex=True, layout='constrained')
        axes[0].plot(times, errors, color='#166d8c', linewidth=1)
        axes[0].axhspan(-3, 3, color='#c9e5d5', alpha=.5)
        axes[0].axhline(0, color='#444444', linewidth=.6)
        axes[0].set_ylabel('Depth error (cm)')
        axes[1].plot(times, [scalar(r, 'yaw_error_deg') for r in rows], linewidth=.8,
                     color='#8b3e6c', label='Heading error')
        axes[1].plot(times, [v - yaw[0] for v in yaw], color='#747474', linewidth=.8,
                     label='Unwrapped heading change')
        axes[1].set_ylabel('Heading (deg)')
        axes[1].legend(loc='upper left', fontsize=8)
        axes[2].plot(times, [r['frequency_hz'] for r in rows], color='#166d8c', linewidth=1)
        axes[2].axhline(1.2, color='#ad462c', linestyle='--', linewidth=.8)
        axes[2].set_ylabel('Actual gait (Hz)')
        for index, title, field in [(3, 'Yaw moment (mNm)', 3), (4, 'World-up force (N)', 2)]:
            scale = 1000 if field == 3 else 1
            target = [r['target_wrench'][field] * scale for r in rows]
            predicted = [(r['target_wrench'][field] - r['allocation_residual'][field]) * scale
                         for r in rows]
            axes[index].plot(times, target, label='Requested', color='#166d8c', linewidth=.9)
            axes[index].plot(times, predicted, label='Model prediction', color='#ad462c', linewidth=.8)
            axes[index].set_ylabel(title)
            axes[index].legend(loc='upper left', fontsize=8)
        for ax in axes:
            ax.grid(alpha=.2)
            ax.set_xlim(0, 120)
        axes[-1].set_xlabel('Seconds after motion start')
        fig.suptitle('120 s pool trial | disturbance times unavailable | predicted forces are unmeasured', fontsize=12)
        fig.savefig(folder / 'overview.png', dpi=150)
        plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--plot', action='store_true')
    args = parser.parse_args()
    analyze(args.folder, args.plot)
