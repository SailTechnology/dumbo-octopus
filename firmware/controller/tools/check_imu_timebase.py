"""Read-only ODR diagnostic using sensor sample counts vs ESP32 timestamps.

Only HTTP GET is used. Does not start/stop recording, calibrate, reboot, flash,
change networking, or require the device to be stationary. The ESP32 crystal
is a relative reference, not an SI time standard. No correction is applied.
"""
from pathlib import Path
import argparse
import json
import time
import urllib.request
import numpy as np


def get_json(base, endpoint):
    request = urllib.request.Request(base.rstrip('/')+endpoint,
                                     headers={'Cache-Control': 'no-cache'})
    with urllib.request.urlopen(request, timeout=4.) as response:
        return json.load(response)


def slope(points):
    t = np.array([p['updated_ms'] for p in points], dtype=np.float64)/1000
    counts = np.array([p['unwrapped_seq'] for p in points], dtype=np.float64)
    x = t-t.mean(); y = counts-counts.mean()
    rate = float(x@y/(x@x))
    residual = y-rate*x
    return {'rate_hz_relative_to_esp32': rate, 'span_esp32_s': float(t[-1]-t[0]),
            'nominal_800hz_error_ppm': (rate/800-1)*1e6,
            'dt_scale_relative_to_nominal': 800/rate,
            'effective_period_us_relative_to_esp32': 1e6/rate,
            'fit_rms_residual_samples': float(np.sqrt(np.mean(residual**2))),
            'fit_max_abs_residual_samples': float(np.abs(residual).max()),
            'points': len(points)}


def measure(base, seconds, interval):
    before = get_json(base, '/api/status')
    start = time.monotonic(); points = []; failures = []
    epoch = 0; last_seq = None; last_stamp = None
    while time.monotonic()-start <= seconds:
        at = time.monotonic()
        try:
            data = get_json(base, '/api/imu')
            received = time.monotonic()
            point = {k: data[k] for k in ['seq', 'updated_ms', 'age_ms', 'fresh', 'odr_hz']}
            point.update({'request_start_monotonic_s': at-start,
                          'response_elapsed_ms': (received-at)*1000})
            if not point['fresh']:
                raise ValueError('stale IMU snapshot')
            if last_stamp is not None and point['updated_ms'] < last_stamp:
                raise RuntimeError('ESP32 timestamp reset during measurement')
            if last_seq is not None and point['seq'] < last_seq:
                if last_seq-point['seq'] > 2**31:
                    epoch += 2**32
                else:
                    raise RuntimeError('sample counter reset during measurement')
            point['unwrapped_seq'] = point['seq']+epoch
            if last_stamp is None or point['updated_ms'] > last_stamp:
                points.append(point)
            last_seq = point['seq']; last_stamp = point['updated_ms']
        except RuntimeError:
            raise
        except Exception as error:
            failures.append({'time_s': time.monotonic()-start, 'error': str(error)})
        # Short polling interval; the caller remains able to report progress.
        remaining = interval-(time.monotonic()-at)
        if remaining > 0:
            time.sleep(remaining)
    after = get_json(base, '/api/status')
    if len(points) < 20 or points[-1]['updated_ms']-points[0]['updated_ms'] < seconds*800:
        raise RuntimeError('insufficient fresh clock observations')
    fit = slope(points)
    blocks = []
    origin = points[0]['updated_ms']
    for index in range(int(fit['span_esp32_s']//15)):
        subset = [p for p in points if index*15000 <= p['updated_ms']-origin < (index+1)*15000]
        if len(subset) >= 10:
            blocks.append(slope(subset))
    check_keys = ['spi_errors', 'timing_errors', 'invalid_frames']
    a, b = before['navigation'], after['navigation']
    changes = {key: b[key]-a[key] for key in check_keys}
    valid = all(x == 0 for x in changes.values()) and before['version'] == after['version']
    return {'method': 'Least-squares sample count vs device-side ESP32 last-good-read timestamp; HTTP arrival time is not used for ODR',
        'diagnostic_valid': valid, 'fit': fit, 'fifteen_second_blocks': blocks,
        'error_counter_changes': changes, 'failures': failures,
        'before': {'version': before['version'], 'uptime_ms': before['uptime_ms'], 'navigation': a},
        'after': {'version': after['version'], 'uptime_ms': after['uptime_ms'], 'navigation': b},
        'points': points, 'nominal_sensor_timestamp_step_us_before_after': [a['last_dt_us'], b['last_dt_us']],
        'http_methods_used': ['GET'], 'device_configuration_changed': False,
        'stationary_assumption': False, 'navigation_accuracy_validated': False,
        'limitations': ['Only relative to ESP32 timer; no calibrated external frequency reference',
            'Last-good-read time follows FIFO delivery, not the analog sample aperture',
            'Latency changes, task scheduling and 1 ms timestamp rounding affect the fit',
            'Block spread is descriptive and not a full systematic confidence bound',
            'Does not identify gyro scale-factor dependence on the internal clock',
            'Does not measure relative accelerometer/gyro group delay']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://172.20.10.11')
    parser.add_argument('--seconds', type=float, default=90.)
    parser.add_argument('--interval', type=float, default=.5)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 15 <= args.seconds <= 600 or not .2 <= args.interval <= 2:
        parser.error('seconds must be 15..600 and interval 0.2..2')
    report = measure(args.url, args.seconds, args.interval)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({key: report[key] for key in ['diagnostic_valid', 'fit', 'error_counter_changes',
          'nominal_sensor_timestamp_step_us_before_after', 'device_configuration_changed']}, indent=2), flush=True)
    if not report['diagnostic_valid']:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
