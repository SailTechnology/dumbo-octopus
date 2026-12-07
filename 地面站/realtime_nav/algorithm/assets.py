"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import json
import hashlib
from pathlib import Path
from functools import lru_cache


DATA = Path(__file__).resolve().parent/'data'
def verify_bundle():
    """Fail before acquisition when any shipped source or calibration has drifted."""
    root=DATA.parent
    manifest=json.loads((root/'manifest.json').read_text(encoding='utf8'))
    for relative, expected in manifest['files'].items():
        path=(root/relative).resolve()
        if not path.is_relative_to(root.resolve()):
            raise ValueError('algorithm manifest path outside package')
        if hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise ValueError('algorithm bundle SHA mismatch: '+relative)
    return manifest['algorithm_id']

@lru_cache(maxsize=8)
def read(name):
    return json.loads((DATA/name).read_text(encoding='utf8'))
CAL = read('runtime_calibration.json')
