"""Inspect both compiled ESP images, IRAM placement and OTA partitions."""
import hashlib
import json
from pathlib import Path
import struct
import subprocess


def main():
    source = Path(__file__).resolve().parents[1]
    project = source.parents[1]
    build = Path.home() / '.cache/dumbo-beacon/build-ascii'
    stage = Path.home() / 'esp-projects/dumbo-beacon-build'
    objdump = Path.home() / '.platformio/packages/toolchain-xtensa-esp-elf/bin/xtensa-esp32s3-elf-objdump.exe'
    functions = ('beacon_core_tick', 'beacon_core_apply', 'beacon_core_stop', 'beacon_validate_channels',
                 'beacon_gpio_high_mask', 'on_tick', 'esp_timer_get_time')
    reports = []
    for environment, suffix, capacity in (('esp32s3_zero', '-fh4r2', 4 << 20), ('esp32s3_zero_n8r8', '-n8r8', 8 << 20)):
        folder = build / environment
        image = (folder / 'firmware.bin').read_bytes()
        assert image[0] == 0xE9 and struct.unpack_from('<H', image, 12)[0] == 9
        version = image[48:80].split(b'\0', 1)[0].decode('ascii')
        name = image[80:112].split(b'\0', 1)[0].decode('ascii')
        assert name == 'dumbo_beacon' and version.endswith(suffix)
        assert (source / 'main/web/index.html').read_bytes() in image
        for endpoint in (b'/api/status', b'/api/beacons', b'/api/ota'):
            assert endpoint in image
        symbols = subprocess.run([str(objdump), '-t', str(folder / 'firmware.elf')], capture_output=True, text=True, check=True).stdout
        located = {}
        for symbol in functions:
            lines = [line for line in symbols.splitlines() if line.split() and line.split()[-1] == symbol]
            assert len(lines) == 1 and '.iram0.text' in lines[0], (symbol, lines)
            located[symbol] = lines[0].strip()
        for symbol in ('s_core', 's_pending', 's_mux'):
            lines = [line for line in symbols.splitlines() if line.split() and line.split()[-1] == symbol]
            assert len(lines) == 1 and '.dram0.' in lines[0], (symbol, lines)
            located[symbol] = lines[0].strip()
        config = (stage / ('sdkconfig.' + environment)).read_text(encoding='utf-8')
        for required in ('CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y', 'CONFIG_GPTIMER_ISR_CACHE_SAFE=y',
                         'CONFIG_GPTIMER_ISR_HANDLER_IN_IRAM=y', 'CONFIG_GPTIMER_OBJ_CACHE_SAFE=y'):
            assert required in config
        partition_bytes = (folder / 'partitions.bin').read_bytes()
        partitions = []
        for pos in range(0, len(partition_bytes), 32):
            magic, kind, subtype, offset, size, label, flags = struct.unpack_from('<HBBII16sI', partition_bytes, pos)
            if magic != 0x50AA:
                break
            partitions.append({'name': label.split(b'\0', 1)[0].decode('ascii'), 'type': kind, 'subtype': subtype,
                               'offset': offset, 'size': size})
        apps = [p for p in partitions if p['type'] == 0]
        assert {p['subtype'] for p in apps} == {0x10, 0x11}
        assert any(p['type'] == 1 and p['subtype'] == 0 and p['size'] == 0x2000 for p in partitions)
        previous_end = 0x9000
        for part in sorted(partitions, key=lambda p: p['offset']):
            assert part['offset'] >= previous_end
            previous_end = part['offset'] + part['size']
            assert previous_end <= capacity
        assert all(len(image) <= p['size'] for p in apps)
        reports.append({'environment': environment, 'version': version, 'project': name,
            'firmware_path': str(folder / 'firmware.bin'), 'firmware_bytes': len(image),
            'firmware_sha256': hashlib.sha256(image).hexdigest(),
            'app_elf_sha256': image[176:208].hex(), 'partitions': partitions,
            'cache_safe_iram_and_dram_symbols': located, 'all_three_api_routes_embedded': True,
            'current_web_page_embedded': True, 'live_http_or_hardware_verified': False})
        print(f'PASS {environment}: {version}, {len(image)} bytes, two OTA slots, IRAM/DRAM, current web/API routes')
    # Build copies must contain the exact current implementation, never edited
    # business logic living only in the staging directory.
    for path in list((source / 'main').rglob('*')) + list((source / 'include').glob('*.h')):
        if path.is_file():
            assert path.read_bytes() == (stage / path.relative_to(source)).read_bytes(), str(path)
    assert not list(source.rglob('*.local.h'))
    output = project / 'outputs/beacon_control_20261024/build_verification.json'
    output.write_text(json.dumps({'builds': reports, 'authoritative_source_matches_stage': True,
        'private_headers_in_source': False}, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
