"""Read-only temperature trend observation through GET /api/status.

Does not start calibration/recording, alter configuration, classify the board
as stationary or estimate sensor noise from low-rate snapshots. Sensor/boot
identity, configuration and sample-error changes are recorded explicitly.
"""
from pathlib import Path
import argparse
import hashlib
import json
import statistics
import time
import urllib.request
from datetime import datetime


def configuration(status):
    nav = status['navigation']
    keys = ['filter_registers', 'config_registers', 'accel_bias_mps2', 'accel_scale',
            'accel_calibration_poses', 'accel_calibration_temperature_c']
    return {key: nav[key] for key in keys}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://172.20.10.11')
    parser.add_argument('--seconds', type=float, default=90.)
    parser.add_argument('--period', type=float, default=1.)
    parser.add_argument('--expected-device-id')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 5 <= args.seconds <= 600 or not .2 <= args.period <= 5:
        parser.error('seconds must be 5..600 and period 0.2..5')
    client = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    points, errors = [], []
    first, last = None, None
    start, deadline = time.monotonic(), time.monotonic()+args.seconds
    consecutive_errors = 0
    expected = args.expected_device_id
    complete = False
    while True:
        request_start = time.monotonic()
        try:
            request = urllib.request.Request(args.url.rstrip('/')+'/api/status', method='GET')
            with client.open(request, timeout=4) as response:
                status = json.load(response)
            if expected is None:
                expected = status['device_id']
            if status['device_id'] != expected:
                raise ValueError('device identity changed')
            nav = status['navigation']
            if first is not None and status['uptime_ms'] < last['uptime_ms']:
                raise ValueError('device reboot observed')
            if first is None:
                first = status
                print('observing', expected, status['version'], flush=True)
            last = status
            point = {key: nav[key] for key in ['updated_ms', 'samples', 'temperature_c',
                                              'temperature_high_resolution', 'recording', 'calibrating',
                                              'accel_calibrating', 'record_count', 'imu_quiet',
                                              'spi_errors', 'invalid_frames', 'timing_errors',
                                              'saturation_events', 'driver_error']}
            point.update({'request_elapsed_ms': (time.monotonic()-request_start)*1000,
                          'host_elapsed_s': request_start-start, 'uptime_ms': status['uptime_ms']})
            points.append(point)
            consecutive_errors = 0
        except Exception as error:
            errors.append({'elapsed_s': time.monotonic()-start, 'error': str(error)})
            consecutive_errors += 1
            if consecutive_errors >= 3:
                break
        if time.monotonic() >= deadline:
            complete = True
            break
        time.sleep(min(args.period, max(0., deadline-time.monotonic())))
    result = {'complete_duration': complete, 'requested_seconds': args.seconds, 'points': points,
              'errors': errors, 'device_id': expected, 'http_methods_used': ['GET'],
              'calibration_or_recording_requested': False, 'configuration_write_requested': False,
              'stationary_state_assumed_or_proven': False,
              'low_rate_snapshots_are_raw_high_rate_imu_data': False,
              'first_status': first, 'last_status': last,
              'recorded_at_local': datetime.now().astimezone().isoformat(),
              'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    if len(points) >= 5:
        times = [(v['updated_ms']-points[0]['updated_ms'])/1000 for v in points]
        temps = [v['temperature_c'] for v in points]
        tm, mean = statistics.mean(times), statistics.mean(temps)
        denominator = sum((v-tm)**2 for v in times)
        slope = sum((t-tm)*(v-mean) for t, v in zip(times, temps))/denominator if denominator else 0.
        result['summary'] = {'points': len(points), 'sensor_elapsed_s': times[-1],
                             'temperature_mean_c': mean, 'temperature_min_c': min(temps),
                             'temperature_max_c': max(temps), 'temperature_last_c': temps[-1],
                             'temperature_ols_slope_c_per_min': slope*60,
                             'temperature_ols_residual_rms_c': statistics.mean(
                                 (v-mean-slope*(t-tm))**2 for t, v in zip(times, temps))**.5,
                             'configuration_unchanged_at_end': configuration(first) == configuration(last),
                             'all_temperatures_high_resolution': all(v['temperature_high_resolution'] for v in points),
                             'motion_not_classified': True,
                             'position_accuracy_not_measured': True}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(result.get('summary', {'points': len(points), 'complete': complete}),
                     ensure_ascii=False, indent=2), flush=True)
    return 0 if complete and len(points) >= 5 else 2


if __name__ == '__main__':
    raise SystemExit(main())
