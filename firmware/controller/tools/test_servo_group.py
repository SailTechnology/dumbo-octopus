"""Explicitly requested unloaded five-servo test, with firmware protection and a bounded lease."""
import argparse
from datetime import datetime, timezone
import http.client
import json
from pathlib import Path
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--host', default='172.20.10.11')
parser.add_argument('--device-id', default='ac276ed30abc')
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
connection = http.client.HTTPConnection(args.host, timeout=2)
result = {'started_utc': datetime.now(timezone.utc).isoformat(), 'completed': False,
          'scope': 'unloaded_all_five_1500_plus_minus_20_us', 'actual_angles_measured': False,
          'physical_stall_tested': False, 'samples': []}


def request(path, body=None):
    connection.request('GET' if body is None else 'POST', path,
        body=None if body is None else json.dumps(body),
        headers={'Content-Type': 'application/json', 'Connection': 'keep-alive'})
    response = connection.getresponse()
    data = json.loads(response.read())
    if path in ('/api/status', '/api/servos') and data.get('device_id') != args.device_id:
        raise RuntimeError('Device identity mismatch')
    if path == '/api/servos':
        result['samples'].append({'time_s': time.monotonic(), 'state': data})
    if response.status != 200 or (body is not None and data.get('accepted') is not True):
        raise RuntimeError(json.dumps(data, ensure_ascii=False))
    return data


def command(action, pulse=1500, lease=1200):
    body = {'action': action}
    if action in ('enable', 'move'):
        body.update(pulse_us=[pulse]*5, lease_ms=lease)
    data = request('/api/servos', body)
    if action in ('enable', 'move') and (not data['enabled'] or data['protection']['latched']):
        raise RuntimeError('PWM stopped: '+data['reason'])
    return data


try:
    before = request('/api/status')
    result['before'] = before
    ota = request('/api/ota')
    if before['version'] not in ('0.6.17-n8r8','0.6.18-n8r8','0.7.4-n8r8','0.7.5-n8r8') or not ota['boot_confirmed']:
        raise RuntimeError('Expected confirmed firmware with five-channel support')
    if before['servo_pwm_enabled'] or any(before['navigation'][k] for k in ('recording','calibrating','accel_calibrating')):
        raise RuntimeError('Another experiment is active')
    group = request('/api/servos')
    if not group['ready'] or group['protection']['latched']:
        raise RuntimeError('Protection is not ready: '+group['reason'])
    request('/api/servos', {'action':'configure','current_limit_a':[.6]*5,'hold_ms':200})
    command('enable')
    print('S0..S4 enabled at 1500 us with current protection', flush=True)
    for pulse in [1500]*5 + [1500+2*n for n in range(1,11)] + [1520-2*n for n in range(1,11)] + [1500-2*n for n in range(1,11)] + [1480+2*n for n in range(1,11)]:
        command('move', pulse)
        time.sleep(.1)
    command('stop')
    if request('/api/servos')['enabled']:
        raise RuntimeError('Manual group stop did not disable PWM')
    result['motion_commands_completed'] = True
    print('Five-servo +/-20 us trajectory and manual stop completed', flush=True)
    command('enable', lease=300)
    deadline = time.monotonic()+1.5
    while time.monotonic()<deadline:
        state = request('/api/servos')
        if not state['enabled']:
            if state['reason']!='connection_timeout' or state['protection']['latched']:
                raise RuntimeError('Unexpected watchdog result: '+state['reason'])
            result['watchdog_stop_verified']=True
            break
        time.sleep(.05)
    else:
        raise RuntimeError('Watchdog did not stop all outputs')
    result['completed']=True
except Exception as error:
    result['error']=str(error)
finally:
    try:
        connection.close()
        connection=http.client.HTTPConnection(args.host,timeout=2)
        command('stop')
        result['final']=request('/api/status')
    except Exception as error:
        result['stop_error']=str(error)
    connection.close()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
peaks=[max((abs(s['state']['channels'][i]['current_a']) for s in result['samples']),default=0) for i in range(5)]
print(json.dumps({'completed':result['completed'],'error':result.get('error'),
    'peak_current_a':peaks,'samples':len(result['samples']),
    'watchdog_stop_verified':result.get('watchdog_stop_verified',False),
    'final_pwm_enabled':result.get('final',{}).get('servo_pwm_enabled')},ensure_ascii=False))
if not result['completed']: raise SystemExit(1)
