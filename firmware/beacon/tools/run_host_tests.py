"""Compile/execute the real C core+JSON parser on WSL; no USB or hardware I/O."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import sys


def linux(path):
    path = Path(path).resolve()
    return '/mnt/' + path.drive[0].lower() + path.as_posix()[2:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--distro', default='ArduPilot-4.6.2')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    source = Path(__file__).resolve().parents[1]
    project = source.parents[1]
    output = (args.output or Path('H:/Temp/Codex/dumbo-beacon-mocap/host-tests')).resolve()
    output.mkdir(parents=True, exist_ok=True)
    cjson = Path.home() / '.platformio/packages/framework-espidf/components/json/cJSON'
    executable = output / 'core_tests'
    wave = output / 'waveform_8_13hz.csv'
    base = ['wsl.exe', '-d', args.distro, '--exec']
    build = base + ['/usr/bin/gcc', '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
        '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
        '-I' + linux(source / 'include'), '-I' + linux(cjson),
        linux(source / 'main/beacon_core.c'), linux(source / 'main/beacon_protocol.c'),
        linux(cjson / 'cJSON.c'), linux(source / 'tests/test_core.c'), '-lm', '-o', linux(executable)]
    subprocess.run(build, check=True)
    result = subprocess.run(base + [linux(executable), linux(wave)], capture_output=True, text=True, encoding='utf-8', errors='replace')
    (output / 'c_tests.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    print(result.stdout, end='')
    if result.returncode:
        print(result.stderr, file=sys.stderr)
        result.check_returncode()
    sys.path.insert(0, str(project / 'firmware/controller/tools/optical_eye_viewer'))
    from optical_codes import decode, QUADRANT_CHANNELS
    rows = list(csv.DictReader(wave.open(encoding='utf-8')))
    # Illustrative linear receiver: two first-order LPFs (154/48 Hz), followed
    # by 48 Hz staggered quadrant sampling. This is synthetic, not a bench fit.
    levels = [[0.0] * len(rows) for _ in range(2)]
    for ch in range(2):
        first = second = 0.
        a, b = math.exp(-2 * math.pi * 154 * .0005), math.exp(-2 * math.pi * 48 * .0005)
        for i, row in enumerate(rows):
            value = float(bool(int(row['light_mask']) & (1 << ch)))
            first = a * first + (1 - a) * value
            second = b * second + (1 - b) * first
            levels[ch][i] = second
    amplitudes = ((.004, .006, .009, .003), (.007, .003, .005, .009))
    frames = []
    for n in range(192):
        times = [round((2 + n / 48 + ch * .0044) * 1e6) for ch in range(4)]
        raw = []
        for ch, stamp in enumerate(times):
            index = min(len(rows) - 1, (stamp - 1000000) // 500)
            q = QUADRANT_CHANNELS.index(ch)
            volts = .9 - sum(amplitudes[lamp][q] * levels[lamp][index] for lamp in range(2))
            raw.append(round(volts * 8388608 / 2.8))
        frames.append({'eye': 0, 'seq': n + 1, 'boot_id': 1, 'raw': raw, 'read_us_ch': times})
    decoded = decode(frames, frequencies=(8, 13), window_s=.75)
    present = [item['frequency_hz'] for item in decoded.get('ids', []) if item['present']]
    (output / 'receiver_decode.json').write_text(json.dumps(decoded, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    if not decoded['valid'] or present != [8., 13.]:
        raise AssertionError(f'Existing receiver rejected C-generated waveform: {decoded}')
    print('PASS existing_receiver_detects_both_C_generated_8_13hz_waveforms_synthetic_only')
    summary = {'native_c_tests_passed': True, 'sanitizers': ['address', 'undefined'],
        'c_test_groups': result.stdout.count('PASS '), 'receiver_detected_hz': present,
        'physical_hardware_tested': False, 'receiver_model': 'synthetic 154Hz+48Hz LPF; 48Hz staggered ADC'}
    (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
