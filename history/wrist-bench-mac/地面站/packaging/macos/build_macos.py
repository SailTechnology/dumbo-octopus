"""Build a self-contained Apple Silicon macOS app from Windows or macOS."""
from __future__ import annotations
import argparse
import ast
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import plistlib
import re
import shutil
import stat
import struct
import tarfile
import zipfile
from datetime import datetime, timedelta, timezone

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[2]
STATION = PROJECT/'地面站'
OPTICAL = PROJECT/'firmware/controller/tools/optical_eye_viewer'
NAME = '章鱼地面站'
BUILD_DAY = datetime.now(timezone(timedelta(hours=8))).date()
BUILD_STAMP = BUILD_DAY.strftime('%Y%m%d')
VERSION = re.search(r"^VERSION = '([^']+)'", (STATION/'core.py').read_text(encoding='utf-8'), re.M).group(1)
STAGE = Path('H:/Temp/Codex/章鱼界面动效')/('stage_'+BUILD_STAMP+'_v'+VERSION)
DIST = STATION/('发布包/macOS-AppleSilicon-'+BUILD_STAMP+'-v'+VERSION)
PACKAGE = STAGE/(NAME+'Mac版')
APP = PACKAGE/(NAME+'.app')
RES = APP/'Contents/Resources'
BUNDLED_PROJECT = RES/'project'
METRICS = {
    'optical_pool_layout_search_20261029':['strict_fov_results.json'],
    'optical_pool_recovery_20261029':['heldout_results.json','pressure_feasibility_results.json'],
    'optical_surface_compensation_20261029':['heldout_results.json','control_results.json','physical_model_results.json'],
    'optical_pool_transport_20261028':[], 'optical_pool6_sim_20261028':[],
    'optical_polarization_check_20261029':[],
}
COPIED = {}


def sha(data): return hashlib.sha256(data).hexdigest()


def copy_source(source):
    relative = source.relative_to(PROJECT)
    target = BUNDLED_PROJECT/relative
    target.parent.mkdir(parents=True, exist_ok=True)
    data = source.read_bytes()
    target.write_bytes(data)
    COPIED[relative.as_posix()] = {'sha256':sha(data), 'bytes':len(data)}


def source_files():
    station = {p.stem:p for p in STATION.glob('*.py') if not p.name.startswith('test_')}
    optical = {p.stem:p for p in OPTICAL.glob('*.py') if not p.name.startswith('test_')}
    modules = {**optical, **station}
    queue = list(station)
    selected = {}
    external = set()
    import sys
    while queue:
        name = queue.pop()
        if name in selected: continue
        file = modules[name]
        selected[name] = file
        for node in ast.walk(ast.parse(file.read_text(encoding='utf-8-sig'))):
            imports = [a.name for a in node.names] if isinstance(node, ast.Import) else ([node.module] if isinstance(node, ast.ImportFrom) and node.module else [])
            for item in imports:
                module = item.split('.')[0]
                if module in modules:
                    queue.append(module)
                elif module not in sys.stdlib_module_names and module != '__future__':
                    external.add(module)
    if external != {'numpy'}:
        raise RuntimeError(f'Unexpected third-party dependencies: {external}')
    return selected.values()


def stage():
    RES.mkdir(parents=True, exist_ok=True)
    for file in source_files(): copy_source(file)
    for file in (STATION/'web').rglob('*'):
        if file.is_file(): copy_source(file)
    for name in ('control_schema.json','parameter_schema.json','README.md','README_运动试验.md','README_五路舵机与保护.md','ANIMATION_SOURCES.md'):
        copy_source(STATION/name)
    for file in OPTICAL.iterdir():
        if file.is_file() and file.suffix in ('.html','.js','.css','.json','.md'):
            copy_source(file)
    # Carry the registered summaries, reports and only the raw traces they use.
    # Do not include work logs, private settings, recordings, firmware secrets,
    # Blender projects, build outputs or unrelated engineering directories.
    for folder, names in METRICS.items():
        root = PROJECT/'outputs'/folder
        if not root.is_dir(): continue
        for file in root.iterdir():
            if file.is_file() and file.suffix.lower() in ('.html','.md','.svg','.png','.json','.csv','.css','.js'):
                copy_source(file)
        for name in names:
            for record in json.loads((root/name).read_text(encoding='utf-8')):
                normalized = record['trace_path'].replace('\\','/')
                marker = '/outputs/'+folder+'/'
                if normalized.count(marker) != 1:
                    raise RuntimeError('Unrecognized archived trace origin')
                tail = PurePosixPath(normalized.split(marker)[1])
                if '..' in tail.parts: raise RuntimeError('Invalid trace path')
                file = root.joinpath(*tail.parts)
                if file.suffix != '.npz' or not file.is_file():
                    raise RuntimeError(f'Missing archived trace: {file}')
                copy_source(file)
    # No user state is copied; first run starts disconnected with a fresh workspace.
    (RES/'portable_launcher.py').write_bytes((HERE/'portable_launcher.py').read_bytes())
    macos = APP/'Contents/MacOS'
    macos.mkdir(parents=True, exist_ok=True)
    (macos/'DumboStation').write_bytes((HERE/'DumboStation.sh').read_bytes())
    icon = (STATION/'web/dumbo.png').read_bytes()
    width, height = struct.unpack('>II', icon[16:24])
    icon_type = {128:b'ic07',256:b'ic08',512:b'ic09',1024:b'ic10'}.get(width)
    if width == height and icon_type:
        (RES/'DumboStation.icns').write_bytes(b'icns'+struct.pack('>I',len(icon)+16)+icon_type+struct.pack('>I',len(icon)+8)+icon)
    info = {'CFBundleName':NAME, 'CFBundleDisplayName':NAME, 'CFBundleExecutable':'DumboStation',
        'CFBundleIdentifier':'org.sail.dumbo.groundstation', 'CFBundlePackageType':'APPL',
        'CFBundleShortVersionString':VERSION, 'CFBundleVersion':VERSION+'.1', 'LSUIElement':True,
        'LSMinimumSystemVersion':'14.0', 'LSArchitecturePriority':['arm64'],
        'NSHighResolutionCapable':True, 'NSLocalNetworkUsageDescription':'连接同一局域网中的章鱼主控与独立信标，读取遥测并执行用户明确发起的调试操作。'}
    if (RES/'DumboStation.icns').is_file(): info['CFBundleIconFile']='DumboStation.icns'
    (APP/'Contents/Info.plist').write_bytes(plistlib.dumps(info))
    for name in ('使用说明.txt','诊断地面站.command','停止地面站.command'):
        (PACKAGE/name).write_bytes((HERE/name).read_bytes())
    manifest = {'schema':1,'version':VERSION,'architecture':'arm64','built':BUILD_DAY.isoformat(),
        'mac_tested':False,'hardware_tested':False,'sources':COPIED,
        'runtime':json.loads((HERE/'runtime-sources.json').read_text(encoding='utf-8'))}
    (RES/'package-manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    return manifest


def zip_info(name, mode=0o644, directory=False, link=False):
    z = zipfile.ZipInfo(name + ('/' if directory and not name.endswith('/') else ''), (*BUILD_DAY.timetuple()[:3],12,0,0))
    z.create_system = 3
    kind = stat.S_IFLNK if link else stat.S_IFDIR if directory else stat.S_IFREG
    z.external_attr = ((kind|mode) << 16) | (0x10 if directory else 0)
    z.compress_type = zipfile.ZIP_DEFLATED
    return z


def archive(manifest):
    spec = manifest['runtime']
    files = {k:Path(spec['download_dir'])/spec[k]['name'] for k in ('python','numpy')}
    for kind,file in files.items():
        if not file.is_file() or sha(file.read_bytes()) != spec[kind]['sha256']:
            raise RuntimeError(f'Missing or invalid {kind} runtime; run download_runtime.py first')
    DIST.mkdir(parents=True,exist_ok=True)
    target = DIST/(NAME+'_Mac_AppleSilicon_v'+VERSION+'_'+BUILD_STAMP+'.zip')
    temporary = target.with_suffix('.partial.zip')
    total = 0
    prefix = (NAME+'Mac版/'+NAME+'.app/Contents/Resources/runtime/')
    with zipfile.ZipFile(temporary,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6,allowZip64=True) as bundle:
        for file in sorted(STAGE.rglob('*')):
            if not file.is_file(): continue
            relative = file.relative_to(STAGE).as_posix()
            mode = 0o755 if file.suffix == '.command' or file.name == 'DumboStation' else 0o644
            bundle.writestr(zip_info(relative,mode),file.read_bytes())
            total += 1
        with tarfile.open(files['python'],'r:gz') as python:
            for member in python:
                parts = PurePosixPath(member.name).parts
                if not parts or parts[0] != 'python' or '..' in parts:
                    raise RuntimeError('Unexpected Python archive path')
                suffix = '/'.join(parts[1:])
                if not suffix: continue
                name = prefix+suffix
                if member.isdir():
                    bundle.writestr(zip_info(name,member.mode,directory=True),b'')
                elif member.issym():
                    if PurePosixPath(member.linkname).is_absolute():
                        raise RuntimeError('Absolute runtime symlink')
                    bundle.writestr(zip_info(name,member.mode,link=True),member.linkname.encode())
                elif member.isfile():
                    bundle.writestr(zip_info(name,member.mode),python.extractfile(member).read())
                else:
                    raise RuntimeError('Unsupported runtime archive entry')
                total += 1
        site = prefix+'lib/python3.12/site-packages/'
        with zipfile.ZipFile(files['numpy']) as wheel:
            for entry in wheel.infolist():
                p = PurePosixPath(entry.filename)
                if p.is_absolute() or '..' in p.parts: raise RuntimeError('Invalid wheel entry')
                if entry.is_dir(): continue
                mode = (entry.external_attr >> 16) & 0o777 or 0o644
                bundle.writestr(zip_info(site+entry.filename,mode),wheel.read(entry))
                total += 1
    with zipfile.ZipFile(temporary) as check:
        bad = check.testzip()
        if bad: raise RuntimeError('ZIP CRC failure: '+bad)
    temporary.replace(target)
    checksum = sha(target.read_bytes())
    (target.with_suffix('.zip.sha256')).write_text(checksum+'  '+target.name+'\n',encoding='utf-8')
    receipt = {'archive':str(target),'sha256':checksum,'bytes':target.stat().st_size,'entries':total,
               'mac_tested':False,'hardware_tested':False}
    (DIST/'构建记录.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(receipt,ensure_ascii=False,indent=2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--stage-only',action='store_true')
    args = p.parse_args()
    manifest = stage()
    print(json.dumps({'stage':str(PACKAGE),'sources':len(COPIED), 'source_bytes':sum(v['bytes'] for v in COPIED.values())},ensure_ascii=False),flush=True)
    if not args.stage_only: archive(manifest)

if __name__ == '__main__': main()
