"""Record the local viewer's real-board health and raw frames without new board requests."""
import argparse
import http.client
import json
import statistics
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    conn = http.client.HTTPConnection('127.0.0.1', args.port, timeout=4)
    started = time.monotonic()
    records, frames, errors = [], [], []
    cursor = generation = 0
    with (args.output / 'trace.jsonl').open('w', encoding='utf-8') as out:
        while time.monotonic() - started < args.seconds:
            tick = time.monotonic()
            try:
                conn.request('GET', f'/api/live?after={cursor}&generation={generation}')
                response = conn.getresponse()
                data = json.loads(response.read())
                if response.status != 200:
                    raise RuntimeError(f'HTTP {response.status}')
                if data.get('board', {}).get('device_id') != 'ac276ed30abc':
                    raise RuntimeError('unexpected board identity')
                if generation and not data['reset']:
                    frames.extend(data['frames'])
                cursor, generation = data['cursor'], data['generation']
                record = {k: v for k, v in data.items() if k not in ('frames', 'reference')}
                record['elapsed_s'] = time.monotonic() - started
                record['host_epoch_s'] = time.time()
                records.append(record)
                out.write(json.dumps(record, ensure_ascii=False) + '\n')
                out.flush()
            except (OSError, ValueError, RuntimeError, http.client.HTTPException) as error:
                errors.append({'elapsed_s': time.monotonic()-started, 'error': str(error)})
                conn.close()
                conn = http.client.HTTPConnection('127.0.0.1', args.port, timeout=4)
            time.sleep(max(0, .5 - (time.monotonic()-tick)))
    conn.close()
    (args.output / 'frames.json').write_text(json.dumps(frames), encoding='utf-8')
    summary = {'duration_s': time.monotonic()-started, 'observations': len(records),
               'local_request_errors': errors, 'frames_received': len(frames)}
    if records:
        eyes = [r['eyes']['eyes'][0] for r in records]
        boards = [r['board'] for r in records]
        summary.update({
            'version': boards[-1]['version'],
            'boot_ids': sorted({r['eyes']['boot_id'] for r in records}),
            'uptime_ms_first_last': [boards[0]['uptime_ms'], boards[-1]['uptime_ms']],
            'offline_observations': sum(not e['online'] for e in eyes),
            'stale_observations': sum(not e['fresh'] for e in eyes),
            'transport_errors_first_last': [records[0]['transport_errors'], records[-1]['transport_errors']],
            'lost_first_last': [records[0]['lost'], records[-1]['lost']],
            'board_counters_first_last': {k: [boards[0].get(k), boards[-1].get(k)] for k in
                ('wifi_disconnects', 'reset_reason_name', 'internal_heap_min_bytes')},
            'eye_counters_first_last': {k: [eyes[0].get(k), eyes[-1].get(k)] for k in
                ('frames', 'timeouts', 'i2c_timeouts', 'conversion_timeouts', 'reconnects', 'crc_errors', 'sequence_errors', 'io_errors', 'io_calls', 'io_success_over_10ms', 'io_success_max_ms')},
            'last_fault': {k:v for k,v in eyes[-1].items() if k.startswith('last_fault')},
            'frame_hz_min_median_max': [min(e['frame_hz'] for e in eyes), statistics.median(e['frame_hz'] for e in eyes), max(e['frame_hz'] for e in eyes)],
            'rssi_dbm_min_max': [min(b['rssi_dbm'] for b in boards), max(b['rssi_dbm'] for b in boards)],
        })
    if frames:
        gaps = [(b['t_us']-a['t_us'])/1000 for a,b in zip(frames,frames[1:]) if a['eye']==b['eye'] and b['t_us']>a['t_us']]
        summary['voltage_abcd_mean_v'] = [statistics.mean(f['volts'][i] for f in frames) for i in range(4)]
        summary['voltage_abcd_min_v'] = [min(f['volts'][i] for f in frames) for i in range(4)]
        summary['voltage_abcd_max_v'] = [max(f['volts'][i] for f in frames) for i in range(4)]
        summary['frame_gap_ms_max'] = max(gaps, default=None)
    (args.output/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
