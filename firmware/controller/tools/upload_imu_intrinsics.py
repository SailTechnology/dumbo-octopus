"""Validate an optional full IMU model; install only with explicit --apply.

Default is a non-mutating model check. --apply commits NVS and clears the RAM
record/startup alignment. --clear removes only the optional full model. A new
explicit fixed-board startup calibration is required after either change.
Never flashes, reboots, starts recording, moves servos or changes networking.
"""
from pathlib import Path
import argparse
import json
import math
import time
import urllib.request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, help='Candidate JSON with runtime_model, or a standalone runtime model')
    parser.add_argument('--url', default='http://172.20.10.11')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--apply', action='store_true', help='Commit the model; clears frozen RAM record and startup calibration')
    mode.add_argument('--clear', action='store_true', help='Remove full model; preserve legacy six-face NVS')
    args = parser.parse_args()
    if not args.clear and not args.input: parser.error('--input is required unless --clear is used')
    client = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    base = args.url.rstrip('/')

    def get_status():
        with client.open(base+'/api/status', timeout=5) as response: return json.load(response)

    model = None
    if not args.clear:
        candidate = json.loads(args.input.read_text(encoding='utf-8-sig'))
        if args.apply and (candidate.get('source_csv_is_temporary_synthetic_fixture') or
                           candidate.get('synthetic_validation_only')):
            raise ValueError('Synthetic fixtures are for validation only')
        model = candidate.get('runtime_model', candidate)
        if 'frame' not in model or model.get('time_reference') != 'esp32_relative':
            raise ValueError('No runtime model with explicit frame/clock metadata; fit with matching after_recording.json')
    before = get_status()
    if model and model['source_device_id'] != before.get('device_id'):
        raise ValueError('Model source device does not match the connected controller')
    action = 'clear' if args.clear else 'install' if args.apply else 'validate'
    payload = {'action': action}
    if model: payload['model'] = model
    request = urllib.request.Request(base+'/api/nav/intrinsics', json.dumps(payload, allow_nan=False).encode(),
        headers={'Content-Type': 'application/json'}, method='POST')
    with client.open(request, timeout=5) as response: accepted = json.load(response)
    if action == 'validate':
        assert accepted.get('valid') and not accepted.get('applied')
        print(json.dumps({'valid': True, 'applied': False, 'device_id': before['device_id']}, indent=2)); return
    assert accepted.get('accepted')
    prior_seq = before['navigation']['intrinsics']['update_seq']; start = time.monotonic()
    while time.monotonic()-start < 15:
        time.sleep(.2); after = get_status(); current = after['navigation']['intrinsics']
        if current['update_seq'] <= prior_seq: continue
        if current['last_error']: raise RuntimeError(f"NVS update failed: {current['last_error']}")
        if current['active'] != (action == 'install'): raise RuntimeError('Unexpected active model after update')
        if action == 'install':
            for key in ['accel_matrix', 'gyro_matrix', 'raw_accel_bias_mps2']:
                def flat(v):
                    return [x for row in v for x in row] if isinstance(v[0], list) else v
                if not all(math.isclose(x, y, rel_tol=1e-12, abs_tol=1e-12)
                           for x, y in zip(flat(current[key]), flat(model[key]))):
                    raise RuntimeError('Applied coefficients do not match request')
        print(json.dumps({'completed': True, 'active': current['active'], 'saved': current['saved'],
            'new_fixed_board_startup_calibration_required': True,
            'physical_navigation_accuracy_validated': False}, indent=2)); return
    raise TimeoutError('No confirmed completion; inspect navigation.intrinsics before retrying')


if __name__ == '__main__': main()
