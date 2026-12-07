"""Bounded S4-only PTK reads. Explicit actions never write parameters or start PWM."""
import argparse
import dataclasses
import datetime
import importlib.util
import json
from pathlib import Path
import sys
import urllib.error
import urllib.request

READ_REGISTERS = (0x38, 0x3d, 0x3f, 0x50, 0x51, 0x52, 0x53, 0x54)


def load_codec():
    path = Path(__file__).resolve().parents[3] / 'outputs/ptk_protocol_20261028/ptk_protocol.py'
    spec = importlib.util.spec_from_file_location('ptk_offline_codec', path)
    codec = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = codec
    spec.loader.exec_module(codec)
    return codec


def validate_probe(p, action, reg, window_ms, device_id, codec, stop_bits=1):
    """Independently validate actual TX, reply type/checksum and sequence pairing."""
    if p.get('device_id') != device_id or p.get('gpio') != 8 or p.get('servo') != 4:
        raise RuntimeError('Unexpected diagnostic target')
    if not p.get('read_only') or not p.get('accepted') or p.get('restore_error') != 'ESP_OK':
        raise RuntimeError('Probe rejected or GPIO not restored: '+p.get('reason', 'unknown'))
    if p.get('schema') != 2 or p.get('uart_sessions') != 1 or p.get('input_flushes') != 1:
        raise RuntimeError('Schema 2 with one UART session and one initial flush required')
    if not p.get('frame_error_monitor_enabled') or p.get('format') != f'8N{stop_bits}' or p.get('stop_bits') != stop_bits:
        raise RuntimeError('Expected UART format and enabled frame-error interrupt required')
    if action == 'listen':
        expected = [(b'', 'none', None, window_ms)]
    elif action == 'af':
        expected = [(codec.encode_af_request(reg), 'af', reg, window_ms)]
    else:
        expected = [(codec.BLOCK_READ_REQUEST, 'block', None, window_ms if action == 'block' else 100)]
        registers = READ_REGISTERS if action == 'scan' else (reg,) if action == 'session' else ()
        expected += [(codec.encode_af_request(r), 'af', r, window_ms) for r in registers]
    steps = p.get('steps', [])
    if not 1 <= len(steps) <= len(expected) or p['planned_steps'] != len(expected) or p['steps_run'] != len(steps):
        raise RuntimeError('Unexpected executed read plan')
    af_groups = {}
    block = None
    for index, step in enumerate(steps):
        tx, family, register, window = expected[index]
        if bytes.fromhex(step['tx_hex']) != tx or step['window_ms'] != window or step.get('register') != register:
            raise RuntimeError('Request differs from vendor-verified read plan')
        if tx and not step.get('tx_idle_completed'):
            raise RuntimeError('TX did not complete before GPIO release')
        raw = bytes.fromhex(step['rx_hex'])
        echo = len(tx) if tx and raw.startswith(tx) else 0
        if step['rx_bytes'] != len(raw) or step['echo_prefix_bytes'] != echo:
            raise RuntimeError('Inconsistent RX/echo accounting')
        chunks = step.get('rx_chunks', [])
        cursor = 0
        last_time = -1
        for chunk in chunks:
            if chunk['offset'] != cursor or chunk['observed_us'] < last_time:
                raise RuntimeError('RX chunk log lost ordering')
            cursor += chunk['size']
            last_time = chunk['observed_us']
        if not step.get('unlogged_chunks') and cursor != len(raw):
            raise RuntimeError('RX chunks do not preserve the raw stream')
        faults = ('framing_errors', 'parity_errors', 'break_events', 'overflow_errors',
                  'discarded_bytes', 'pending_fifo_bytes', 'pending_driver_bytes')
        if any(step.get(key, 0) for key in faults):
            raise RuntimeError('UART fault or pending RX; saved probe requires inspection before retry')
        if index and step['tx_start_us'] < steps[index-1]['receive_end_us']:
            raise RuntimeError('Requests overlap')
        if index == 1 and step['tx_start_us']-steps[0]['tx_release_us'] < 100000:
            raise RuntimeError('Missing 100 ms block prelude')
        if step['response_valid']:
            reply = bytes.fromhex(step['response_hex'])
            if family == 'none' or step['response_family'] != family or step['response_offset'] != echo or raw != tx[:echo]+reply:
                raise RuntimeError('Wrong reply family, partial echo, or extra bytes')
            decoded = codec.decode(reply)
            if decoded['family'] != family or (family == 'af' and decoded['kind'] != 'response'):
                raise RuntimeError('Request echo cannot validate a servo reply')
            step['decoded'] = decoded
            if family == 'block':
                block = decoded
            elif family == 'af':
                af_groups[register] = reply
        if family == 'af' and not step['response_valid'] and index != len(steps)-1:
            raise RuntimeError('Scan continued after an unpaired AF response')
    complete_af = action == 'scan' and set(af_groups) == set(READ_REGISTERS)
    if bool(p.get('af_scan_complete')) != complete_af:
        raise RuntimeError('AF completion flag differs from captured replies')
    complete = block is not None or complete_af
    if bool(p.get('parameters_complete')) != complete:
        raise RuntimeError('Parameter completion flag differs from captured replies')
    if len(steps) < len(expected) and steps[-1]['response_valid']:
        raise RuntimeError('Read plan ended early despite a valid AF reply')
    report = {'parameters_complete': complete, 'valid_af_registers': [f'{r:02X}' for r in af_groups]}
    if complete_af:
        report['af_parameters'] = dataclasses.asdict(codec.decode_af_groups(af_groups))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://172.20.10.11')
    parser.add_argument('--device-id', default='ac276ed30abc')
    parser.add_argument('--action', choices=['listen', 'block', 'af', 'session', 'scan'], default='listen')
    parser.add_argument('--reg', type=lambda x: int(x, 0), default=0x3d)
    parser.add_argument('--window-ms', type=int, default=500)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--stop-bits', type=int, choices=(1,2), default=1)
    parser.add_argument('--verify-guards', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 50 <= args.window_ms <= 1000 or not 1 <= args.repeat <= 5:
        parser.error('window must be 50..1000 ms; repeat must be 1..5')
    if args.action in ('af', 'session') and args.reg not in READ_REGISTERS:
        parser.error('only the eight known read registers are allowed')
    codec = load_codec()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    base = args.url.rstrip('/')
    result = {'started_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
              'device_id': args.device_id, 'parameter_writes': 0, 'position_pwm_commands': 0,
              'probes': [], 'guard_checks': [], 'completed': False}
    def call(path, body=None):
        request = urllib.request.Request(base+path, data=None if body is None else json.dumps(body).encode(),
                                         headers={} if body is None else {'Content-Type': 'application/json'})
        # The bounded nine-step scan can take just over 8 s at the longest window.
        with opener.open(request, timeout=15) as response:
            return json.load(response)
    def state():
        s = call('/api/status')
        if s['device_id'] != args.device_id:
            raise RuntimeError('Wrong controller identity')
        return s
    try:
        before = state(); result['before'] = before
        if before['servo_pwm_enabled']:
            raise RuntimeError('PWM is already active')
        nav = before['navigation']
        if nav['recording'] or nav['calibrating'] or nav['accel_calibrating']:
            raise RuntimeError('Another experiment is active')
        ota = call('/api/ota')
        if ota['device_id'] != args.device_id or ota['busy'] or not ota['boot_confirmed']:
            raise RuntimeError('Controller OTA/boot state is not ready')
        cap = call('/api/ptk'); result['capabilities'] = cap
        if (cap.get('schema') != 2 or not cap['read_only'] or not cap['codec_selftest_passed'] or
                cap['servo'] != 4 or cap['gpio'] != 8 or cap['device_id'] != args.device_id or
                not cap.get('frame_error_monitor_supported')):
            raise RuntimeError('Requires the 0.6.10/schema 2 read-only diagnostic with frame-error monitoring')
        if args.verify_guards:
            invalid = [
                {'servo': 0, 'action': 'block'},
                {'servo': 4, 'action': 'af', 'reg': 1},
                {'servo': 4, 'action': 'session', 'reg': 0x45},
                {'servo': 4, 'action': 'write'},
                {'servo': 4, 'action': 'listen', 'window_ms': 5000},
                {'servo': 4, 'action': 'session', 'reg': 61.5},
                {'servo': 4, 'action': 'block', 'stop_bits': 3},
                {'servo': 4, 'action': 'block', 'stop_bits': 1.5},
            ]
            count = cap['attempts']
            for body in invalid:
                try:
                    call('/api/ptk', body)
                except urllib.error.HTTPError as e:
                    result['guard_checks'].append({'body': body, 'http_status': e.code})
                    if e.code != 400: raise
                else:
                    raise RuntimeError('Unsafe request was not rejected')
            if call('/api/ptk')['attempts'] != count:
                raise RuntimeError('Rejected requests reached the hardware probe')
        for _ in range(args.repeat):
            body = {'servo': 4, 'action': args.action, 'window_ms': args.window_ms,'stop_bits':args.stop_bits}
            if args.action in ('af', 'session'): body['reg'] = args.reg
            p = call('/api/ptk', body)
            result['probes'].append(p)
            p['validation'] = validate_probe(p,args.action,args.reg,args.window_ms,args.device_id,codec,args.stop_bits)
            print(json.dumps({'reason':p['reason'], 'steps': [
                {k:s.get(k) for k in ('action','register','reason','rx_bytes','echo_prefix_bytes',
                                      'response_valid','candidate_length','candidate_bytes')}
                for s in p['steps']], **p['validation']}, ensure_ascii=False), flush=True)
            # Never retry automatically after a fault. Repeated no-response reads
            # are allowed only after the previous bounded session restored GPIO8.
        after = state(); result['after'] = after
        if after['uptime_ms'] < before['uptime_ms'] or after['servo_pwm_enabled'] or after['servo_test']['locked_out']:
            raise RuntimeError('Reset, active PWM or unfinished GPIO ownership after probe')
        result['response_received'] = any(s['response_valid'] for p in result['probes'] for s in p['steps'])
        result['parameters_complete'] = any(p['validation']['parameters_complete'] for p in result['probes'])
        if args.action == 'block' and args.repeat > 1:
            replies = [p['steps'][0] for p in result['probes']]
            result['repeated_block_identical'] = all(s['response_valid'] for s in replies) and len({s['response_hex'] for s in replies}) == 1
        result['completed'] = True
    except Exception as e:
        result['error'] = str(e)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({'completed':result['completed'], 'response_received':result['response_received'],
                      'parameters_complete':result['parameters_complete'], 'output':str(args.output.resolve())}, ensure_ascii=False))


if __name__ == '__main__':
    main()
