"""Compile/run production PTK code with host doubles; never contact hardware."""
import argparse
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

CONTROLLER = Path(__file__).resolve().parents[1]
ROOT = CONTROLLER.parents[1]


def load_client():
    spec = importlib.util.spec_from_file_location('ptk_readonly_client', CONTROLLER/'tools/test_ptk_servo5_readonly.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    fixtures = out/'offline_api'
    fixtures.mkdir(exist_ok=True)
    cjson = Path.home()/'.platformio/packages/framework-espidf/components/json/cJSON'
    executable = out/'test_ptk_readonly_runtime.exe'
    command = [str(args.cc), '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
               '-I'+str(CONTROLLER/'tests/ptk_sdk'), '-I'+str(CONTROLLER/'include'), '-I'+str(cjson),
               str(CONTROLLER/'tests/test_ptk_readonly_runtime.c'), str(cjson/'cJSON.c'), '-o', str(executable)]
    compile_result = subprocess.run(command, capture_output=True, text=True, check=True)
    (out/'host_compile.log').write_text(compile_result.stdout+compile_result.stderr, encoding='utf-8')
    # Relative ASCII fixture paths also work with the Windows C runtime.
    fixture_arg = str(fixtures.relative_to(ROOT)) if fixtures.is_relative_to(ROOT) else str(fixtures)
    run = subprocess.run([str(executable), fixture_arg], cwd=ROOT, capture_output=True, text=True, check=True)
    (out/'host_runtime.log').write_text(run.stdout+run.stderr, encoding='utf-8')
    runtime = json.loads(run.stdout)
    client = load_client()
    codec = client.load_codec()
    verified = []
    cases = {
        'session_success': 'session', 'session_partial_prelude': 'session',
        'session_af_only': 'session', 'session_late_tail': 'session',
        'scan_success': 'scan', 'scan_timeout': 'scan', 'scan_echo_only': 'scan', 'block_partial': 'block',
    }
    for name, action in cases.items():
        p = json.loads((fixtures/(name+'.json')).read_text(encoding='utf-8'))
        summary = client.validate_probe(p,action,0x3d,500,'ac276ed30abc',codec)
        verified.append({'fixture':name, **summary})
    one=json.loads((fixtures/'session_8n1_success.json').read_text(encoding='utf-8'))
    verified.append({'fixture':'session_8n1_success',**client.validate_probe(one,'session',0x3d,500,'ac276ed30abc',codec,1)})
    two=json.loads((fixtures/'session_8n2_control.json').read_text(encoding='utf-8'))
    verified.append({'fixture':'session_8n2_control',**client.validate_probe(two,'session',0x3d,500,'ac276ed30abc',codec,2)})
    good = json.loads((fixtures/'session_success.json').read_text(encoding='utf-8'))
    rejected = []
    def reject(name, change):
        p = copy.deepcopy(good)
        change(p)
        try:
            client.validate_probe(p,'session',0x3d,500,'ac276ed30abc',codec)
        except (RuntimeError, ValueError):
            rejected.append(name)
        else:
            raise AssertionError('Client accepted '+name)
    reject('wrong_device', lambda p:p.update(device_id='other'))
    reject('wrong_pin', lambda p:p.update(gpio=7))
    reject('missing_frame_monitor', lambda p:p.update(frame_error_monitor_enabled=False))
    reject('wrong_uart_format', lambda p:p.update(format='8N2',stop_bits=2))
    reject('missing_session', lambda p:p.update(uart_sessions=2))
    reject('mid_session_flush', lambda p:p.update(input_flushes=2))
    reject('request_changed', lambda p:p['steps'][1].update(tx_hex='AF FA 00 0A 01 00 00 00 00 0B'))
    reject('wrong_response_family', lambda p:p['steps'][1].update(response_family='block'))
    reject('missing_prelude_delay', lambda p:p['steps'][1].update(tx_start_us=p['steps'][0]['tx_release_us']+99000))
    reject('frame_error', lambda p:p['steps'][1].update(framing_errors=1))
    reject('pending_rx', lambda p:p['steps'][1].update(pending_fifo_bytes=1))
    reject('bad_chunk_offset', lambda p:p['steps'][1]['rx_chunks'][0].update(offset=1))
    reject('false_completion', lambda p:p.update(parameters_complete=False))
    def bad_checksum(p):
        s=p['steps'][1]
        response=bytearray.fromhex(s['response_hex']);response[-1]^=1
        s['response_hex']=response.hex(' ')
        s['rx_hex']=s['tx_hex']+' '+s['response_hex']
    reject('bad_checksum', bad_checksum)
    # Replay the actual 0.6.8 capture through the production C classifier above
    # and the independent passive Python decoder here. Missing bytes stay missing.
    bench = ROOT/'outputs/ptk_servo5_bench_20261028'
    historical = []
    for name in ('listen_first','block_first','af_3d_first'):
        path=bench/(name+'.json')
        p=json.loads(path.read_text(encoding='utf-8'))['probes'][0]
        tx=bytes.fromhex(p['tx_hex']);rx=bytes.fromhex(p['rx_hex'])
        echo=len(tx) if tx and rx.startswith(tx) else 0
        decoder=codec.StreamDecoder()
        frames=decoder.feed(rx[echo:])
        assert not any(frame.get('family')=='block' or frame.get('kind')=='response' for frame in frames)
        historical.append({'file':str(path.relative_to(ROOT)), 'source_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'rx_bytes':len(rx), 'echo_bytes':echo, 'extra_rx_bytes':len(rx)-echo,
            'decoded_responses':0, 'remaining_hex':decoder.buffer.hex(' ')})
    assert historical[1]['extra_rx_bytes']==29 and len(bytes.fromhex(historical[1]['remaining_hex']))==29
    assert historical[2]['extra_rx_bytes']==0
    write_spec=importlib.util.spec_from_file_location('ptk_write_client',CONTROLLER/'tools/test_ptk_servo5_write.py')
    write_client=importlib.util.module_from_spec(write_spec);write_spec.loader.exec_module(write_client)
    write_codec=write_client.codec_module()
    write_fixtures=[]
    for name,action,delta in (
        ('write_reapply','reapply',0),('write_neutral_cycle','neutral_cycle',8),('write_gain_cycle','gain_cycle',1),
        ('write_no_ack_restored','neutral_cycle',8),('write_mismatch_restored','neutral_cycle',8),
        ('write_restore_failed','neutral_cycle',8)):
        p=json.loads((fixtures/(name+'.json')).read_text(encoding='utf-8'))
        summary=write_client.validate_result(p,bytes.fromhex(p['original_hex']),action,delta,write_codec)
        write_fixtures.append({'fixture':name,**summary})
    p=json.loads((fixtures/'write_marker_retained.json').read_text(encoding='utf-8'))
    write_fixtures.append({'fixture':'write_marker_retained',**write_client.validate_result(
        p,bytes.fromhex(p['original_hex']),'neutral_cycle',8,write_codec)})
    result={'hardware_io':False,'energized_servo_validated':False,'runtime':runtime,
            'client_fixtures':verified,'client_rejections':rejected,'historical_replay':historical,
            'write_client_fixtures':write_fixtures}
    (out/'offline_verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({'runtime_checks':runtime['checks'], 'client_fixtures':len(verified),
                      'client_rejections':len(rejected),'write_client_fixtures':len(write_fixtures),
                      'historical_replays':len(historical),'hardware_io':False}))


if __name__=='__main__':
    main()
