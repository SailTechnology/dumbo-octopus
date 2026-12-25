"""Check the built Mac ZIP without claiming it executed on macOS."""
import ast
import importlib.util
import json
from pathlib import Path
import plistlib
import posixpath
import stat
import struct
import zipfile
HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('macbuild',HERE/'build_macos.py')
b=importlib.util.module_from_spec(s);s.loader.exec_module(b)
receipt=json.loads((b.DIST/'构建记录.json').read_text(encoding='utf-8'))
archive=Path(receipt['archive'])
prefix=b.NAME+'Mac版/'+b.NAME+'.app/Contents/'
runtime=prefix+'Resources/runtime/'
checks=[]
with zipfile.ZipFile(archive) as z:
    names=z.namelist()
    assert len(names)==len(set(names))
    for name in names:
        assert not name.startswith('/') and '..' not in Path(name).parts
    checks.append('zip_paths_unique_and_relative')
    for entry in z.infolist():
        mode=entry.external_attr>>16
        if stat.S_ISLNK(mode):
            target=z.read(entry).decode()
            resolved=posixpath.normpath(posixpath.join(posixpath.dirname(entry.filename),target))
            assert resolved.startswith(runtime) and resolved in names,(entry.filename,target)
    checks.append('runtime_symlinks_resolve_inside_bundle')
    executable=prefix+'MacOS/DumboStation'
    assert z.getinfo(executable).external_attr>>16 & stat.S_IXUSR
    assert z.getinfo(runtime+'bin/python3.12').external_attr>>16 & stat.S_IXUSR
    script=z.read(executable)
    assert script.startswith(b'#!/bin/sh\n') and b'\r' not in script
    checks.append('mac_launcher_has_unix_execute_bit_and_lf')
    info=plistlib.loads(z.read(prefix+'Info.plist'))
    assert info['CFBundleExecutable']=='DumboStation' and info['LSArchitecturePriority']==['arm64']
    binary=z.read(runtime+'bin/python3.12')
    magic,cpu,subtype=struct.unpack('<Iii',binary[:12])
    assert magic==0xfeedfacf and cpu==0x100000c,(hex(magic),hex(cpu))
    checks.append('python_is_arm64_macho')
    numpy_extensions=[n for n in names if '/site-packages/numpy/' in n and n.endswith('.so')]
    assert numpy_extensions
    for name in numpy_extensions:
        payload=z.read(name)
        magic,cpu,subtype=struct.unpack('<Iii',payload[:12])
        assert magic==0xfeedfacf and cpu==0x100000c,name
    checks.append('numpy_native_extensions_are_arm64_macho')
    assert not any('/project/地面站/data/' in n or ('/Resources/project/' in n and '/__pycache__/' in n) for n in names)
    assert any(n.endswith('/optical_eye_viewer/viewer.py') for n in names)
    assert any(n.endswith('/site-packages/numpy-2.3.5.dist-info/LICENSE.txt') for n in names)
    for name in names:
        if name.endswith('.py') and '/Resources/project/' in name:
            ast.parse(z.read(name).decode('utf-8-sig'),filename=name)
    ast.parse(z.read(prefix+'Resources/portable_launcher.py').decode())
    checks.append('python_sources_parse_and_no_personal_recordings')
    checks.append('numpy_license_included')
report={'archive':str(archive),'bytes':archive.stat().st_size,'checks':checks,
    'native_numpy_extensions':len(numpy_extensions),'mac_executed':False,'hardware_tested':False}
(b.DIST/'归档结构验证.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=False,indent=2))
