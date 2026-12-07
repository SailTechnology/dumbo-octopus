"""Read-only per-core/task CPU profiling. Does not enable sampling or motion.

Counters exclude each task's unfinished time slice and charge interrupts to the
interrupted task. Use >= 1 s windows and retain raw counters and capture costs.
The result measures CPU occupancy, not worst-case localization execution time.
"""
import argparse
import json
from pathlib import Path
import time
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, Request, build_opener


def cpu_window(before, after):
    for sample in (before, after):
        if (sample.get('schema') != 1 or not sample.get('available') or
                sample.get('clock') != 'esp_timer_us' or sample.get('counter_bits') != 64):
            raise ValueError('64-bit CPU runtime counters unavailable')
    if (before.get('device_id'), before.get('board_boot_id')) != (
            after.get('device_id'), after.get('board_boot_id')):
        raise ValueError('Device or boot changed during CPU window')
    duration = after['now_us'] - before['now_us']
    if duration < 500_000:
        raise ValueError('CPU window must be at least 0.5 s')

    def percentage(old, new):
        delta = new - old
        if delta < 0:
            raise ValueError('Runtime counter moved backwards')
        return delta * 100 / duration

    old_idle = {row['core']: row['runtime_us'] for row in before['idle']}
    new_idle = {row['core']: row['runtime_us'] for row in after['idle']}
    if set(old_idle) != {0, 1} or set(new_idle) != {0, 1}:
        raise ValueError('Both core idle counters are required')
    cores = []
    for core in (0, 1):
        idle = percentage(old_idle[core], new_idle[core])
        # A task slice may be charged after a snapshot boundary. Keep the raw
        # delta visible; an impossible window never becomes fake spare CPU.
        cores.append(dict(core=core, idle_pct=idle,
                          busy_pct=100-idle if idle <= 100 else None,
                          valid=idle <= 100))
    previous = {row['role']: row for row in before['tasks']}
    tasks = []
    for row in after['tasks']:
        old = previous.get(row['role'])
        same = old is not None and old['task_number'] == row['task_number'] and old['core'] == row['core']
        pct = percentage(old['runtime_us'], row['runtime_us']) if same else None
        tasks.append(dict(role=row['role'], core=row['core'], priority=row['priority'],
                          one_core_pct=pct, valid=pct is not None and pct <= 100))
    return dict(duration_s=duration/1e6, cores=cores, tasks=tasks,
                snapshot_max_us=max(before['snapshot_us'], after['snapshot_us']),
                task_pct_basis='one_core_100_percent',
                current_slices_included=False, interrupts_separately_accounted=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', required=True)
    parser.add_argument('--device-id', required=True)
    parser.add_argument('--duration', type=float, default=120)
    parser.add_argument('--interval', type=float, default=1)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    parsed = urlsplit(args.url)
    if parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username or parsed.password:
        parser.error('Use a plain HTTP(S) board URL without credentials')
    if not 1 <= args.interval <= 60 or not args.interval <= args.duration <= 600:
        parser.error('Use 1..60 s intervals and a duration up to 600 s')
    opener = build_opener(ProxyHandler({}))

    def read():
        request = Request(args.url.rstrip('/')+'/api/cpu', headers={'Cache-Control': 'no-cache'})
        with opener.open(request, timeout=3) as response:
            sample = json.load(response)
        if sample.get('device_id') != args.device_id:
            raise ValueError('Unexpected board identity')
        return sample

    windows = []
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output/'cpu_samples.jsonl').open('x', encoding='utf-8') as stream:
        previous = read()
        stream.write(json.dumps(previous)+'\n'); stream.flush()
        started = time.monotonic()
        due = started + args.interval
        while due <= started + args.duration:
            time.sleep(max(0, due-time.monotonic()))
            sample = read()
            stream.write(json.dumps(sample)+'\n'); stream.flush()
            windows.append(cpu_window(previous, sample))
            previous = sample
            due = max(due+args.interval, time.monotonic()+args.interval)
    summary = dict(device_id=args.device_id, board_boot_id=previous['board_boot_id'], windows=windows,
                   note='CPU occupancy only; localization execution time and sensor deadlines require joint acceptance')
    with (args.output/'cpu_summary.json').open('x', encoding='utf-8') as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
    print('CPU profile saved:', args.output)


if __name__ == '__main__':
    main()
