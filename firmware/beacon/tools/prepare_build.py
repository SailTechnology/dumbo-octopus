"""Stage authoritative sources in a dedicated ASCII build directory."""
import json
from pathlib import Path
import secrets
import shutil
import sys


def main():
    source = Path(__file__).resolve().parents[1]
    stage = Path(sys.argv[1]).absolute()
    expected = Path.home() / 'esp-projects/dumbo-beacon-build'
    if stage != expected or stage.resolve() != stage:
        raise RuntimeError('Use the dedicated real ASCII beacon build directory')
    stage.mkdir(parents=True, exist_ok=True)
    marker = stage / '.beacon-build-source.json'
    previous = json.loads(marker.read_text(encoding='utf-8')) if marker.exists() else {}
    if previous:
        if previous['source'] != str(source):
            raise RuntimeError('Build directory belongs to another project')
    elif any(stage.iterdir()):
        raise RuntimeError('Refusing an unmarked nonempty build directory')
    private = Path.home() / '.cache/dumbo-beacon/private'
    private.mkdir(parents=True, exist_ok=True)
    wifi = private / 'wifi_credentials.local.h'
    if not wifi.exists():
        existing = Path.home() / '.cache/dumbo-controller/private/wifi_credentials.local.h'
        if not existing.is_file():
            raise RuntimeError(f'Create {wifi} with DUMBO_WIFI_SSID / DUMBO_WIFI_PASSWORD first')
        shutil.copy2(existing, wifi)
    ota = private / 'ota_credentials.local.h'
    if not ota.exists():
        # Independent credential, never log it or copy it into repository sources.
        ota.write_text('#pragma once\n#define DUMBO_OTA_TOKEN "' + secrets.token_hex(32) + '"\n', encoding='ascii')
    files = []
    excluded = {'.pio', '.git', 'build', 'dist', '__pycache__', '.pytest_cache'}
    for path in source.rglob('*'):
        relative = path.relative_to(source)
        if not path.is_file() or any(part in excluded for part in relative.parts):
            continue
        if path.name.endswith('.local.h') or (path.name.startswith('sdkconfig') and not path.name.endswith('.defaults')):
            continue
        target = stage / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists() or target.read_bytes() != path.read_bytes():
            shutil.copy2(path, target)
        files.append(relative.as_posix())
    for name in ('wifi_credentials.local.h', 'ota_credentials.local.h'):
        target = stage / 'include' / name
        shutil.copy2(private / name, target)
        files.append('include/' + name)
    for name in set(previous.get('files', [])) - set(files):
        target = stage / name
        if not target.resolve().is_relative_to(stage):
            raise RuntimeError('Invalid staging manifest path')
        if target.is_file():
            target.unlink()
    marker.write_text(json.dumps({'source': str(source), 'files': files}, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print('Beacon build sources synchronized to ' + str(stage))


if __name__ == '__main__':
    main()
