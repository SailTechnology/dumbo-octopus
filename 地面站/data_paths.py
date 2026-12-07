"""Configuration lives outside release directories; old files are copied once."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys


def default_data_root():
    if os.name == 'nt':
        if not Path('H:/').is_dir():
            raise RuntimeError('AI Workshop H: 不可用，无法载入设备配置')
        return Path('H:/Projects/小飞象章鱼仿生/设备配置/地面站')
    if sys.platform == 'darwin':
        return Path.home()/'Library/Application Support/DumboGroundStation'
    return Path.home()/'.local/share/DumboGroundStation'


def prepare_data_root(source, target=None):
    source = Path(source)
    target = Path(target) if target is not None else default_data_root()
    marker = target/'configuration-migration.json'
    # Shipped historical records are copied only when absent. User-maintained
    # per-device records survive replacement of the application directory.
    def seed_baselines():
        for path in (source/'baselines').glob('*.json'):
            json.loads(path.read_text(encoding='utf-8'))
            destination = target/'installation_baselines'/path.name
            if not destination.exists():
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(path, destination)
    if marker.exists():
        seed_baselines()
        return target
    candidates = []
    legacy = source/'data'
    for path in legacy.glob('*.json'):
        candidates.append((path, target/path.name))
    for path in (legacy/'ptk_backups').glob('*.json'):
        candidates.append((path, target/'ptk_backups'/path.name))
    optical = legacy/'optical/workspace.json'
    if not optical.exists():
        optical = source.parent/'outputs/optical_ground_station_20261024/workspace.json'
    if optical.exists():
        candidates.append((optical, target/'optical/workspace.json'))
    # Validate every candidate before making any changes. An existing different
    # destination is a real conflict, not permission to pick factory defaults.
    for old, new in candidates:
        json.loads(old.read_text(encoding='utf-8'))
        if new.exists() and new.read_bytes() != old.read_bytes():
            raise RuntimeError(f'配置迁移冲突，保留两份文件，请核对：{old} 与 {new}')
    receipt = []
    for old, new in candidates:
        if old.resolve() != new.resolve() and not new.exists():
            new.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(old, new)
        receipt.append(dict(source=str(old), destination=str(new), sha256=hashlib.sha256(new.read_bytes()).hexdigest()))
    target.mkdir(parents=True, exist_ok=True)
    temp = marker.with_suffix('.tmp')
    temp.write_text(json.dumps(dict(schema_version=1, files=receipt), ensure_ascii=False, indent=2), encoding='utf-8')
    temp.replace(marker)
    seed_baselines()
    return target
