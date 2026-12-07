"""Linux host: real recorder, R8 state machine and HTTP with in-memory NVS, no device I/O."""
import argparse
from ctypes.util import find_library
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--output',type=Path,required=True)
p.add_argument('--cjson',type=Path,required=True)
p.add_argument('--cc',default='gcc')
a=p.parse_args()
root=Path(__file__).resolve().parents[1];beacon=root.parent/'beacon';out=a.output.resolve();sdk=out/'sdk'
for name in ('esp_err.h','esp_http_server.h','esp_timer.h','nvs.h','freertos/FreeRTOS.h','freertos/semphr.h','mbedtls/base64.h'):
    f=sdk/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text('/* Host declarations supplied by test harness. */\n')
env=dict(os.environ,TMPDIR=str(out))
flags=[a.cc,'-std=gnu11','-O2','-Wall','-Wextra','-Werror','-I',root/'include','-I',sdk]
def build_run(name,sources,args=()):
    exe=out/name
    subprocess.run([*flags,*sources,'-lm','-o',exe],check=True,env=env)
    subprocess.run([exe,*args],check=True,env=env)
build_run('test_pool_sample_state',['-I',beacon/'include',root/'tests/test_pool_sample_state.c',beacon/'main/beacon_core.c'])
# Prefer the SDK already used for cJSON on macOS; no host package is required.
if sys.platform=='darwin' or os.name=='nt':
    mbed=a.cjson.resolve().parents[2]/'mbedtls'/'mbedtls'
    (sdk/'mbedtls/base64.h').write_text((mbed/'include/mbedtls/base64.h').read_text())
    base64_link=['-I',mbed/'include','-I',mbed/'library',mbed/'library/base64.c',
                 mbed/'library/constant_time.c','-ffunction-sections',
                 '-Wl,-dead_strip' if sys.platform=='darwin' else '-Wl,--gc-sections']
else:
    base64_link=['-l:'+find_library('mbedcrypto')]
with tempfile.TemporaryDirectory(dir=out,prefix='fake-board-') as temp:
    path=Path(temp);wire=path/'pages.jsonl'
    build_run('test_pool_sample_runtime',['-I',a.cjson.parent,root/'tests/test_pool_sample_runtime.c',a.cjson,*base64_link],[wire])
    sys.path[:0]=[str(root.parents[1]/'地面站'),str(root/'tools/optical_eye_viewer')]
    from pool_sample import IMU,EYE,DEPTH,export_session,verify_archive
    from pool_download import decode_binary_page
    with wire.open(encoding='ascii') as src:
        meta=json.loads(next(src));archive=path/'archive'
        dest,_=export_session(meta,lambda part,offset:json.loads(next(src)),archive)
        assert src.read()=='' and meta['state']=='failed' and meta['first_fault']=='eye_io_error'
    verify_archive(meta,archive)
    assert Path(dest).name=='incomplete.jsonl' and not (archive/'joint.jsonl').exists()
    raw=(archive/'imu.bin').read_bytes();assert len(raw)==48000*IMU.size
    bad=IMU.unpack_from(raw,2000*IMU.size);assert bad[1]==bad[4]==0 and bad[14]==2000.
    eyes=list(EYE.iter_unpack((archive/'eyes.bin').read_bytes()))
    assert len(eyes)==6200 and sum(row[9]==1 for row in eyes)==200 and eyes[-1][4]==5999
    print('PASS: production C HTTP pages -> station archive: 48000 IMU + 6000/200 eyes; invalid timebase preserved, no calibration file')

    full=path/'pages-250hz.jsonl'
    subprocess.run([out/'test_pool_sample_runtime','--250hz',full],check=True,env=env)
    with full.open(encoding='ascii') as src:
        meta=json.loads(next(src));archive=path/'archive-250hz'
        dest,_=export_session(meta,lambda part,offset:json.loads(next(src)),archive)
        assert src.read()=='' and meta['state']=='complete'
    verify_archive(meta,archive)
    assert Path(dest).name=='joint.jsonl'
    assert meta['depth_count']==1200 and (archive/'depth.bin').stat().st_size==1200*DEPTH.size
    with Path(dest).open() as log:
        depths=[v['data'] for line in log if (v:=json.loads(line))['type']=='depth_sample']
    assert len(depths)==1200 and depths[0]['depth_m']==0 and depths[-1]['pressure_pa']==101199
    assert all(b['board_time_us']-a['board_time_us']==50000 for a,b in zip(depths,depths[1:]))
    assert meta['imu_count']==48000 and meta['eye0_count']==meta['eye1_count']==15000
    assert meta['eye_capacity_shared']>=30000 and (archive/'eyes.bin').stat().st_size==30000*EYE.size
    eyes=list(EYE.iter_unpack((archive/'eyes.bin').read_bytes()))
    for e in (0,1):
        eye=[row for row in eyes if row[9]==e]
        assert len(eye)==15000 and all(all(b[j]-a[j]==4000 for j in range(4)) for a,b in zip(eye,eye[1:]))
    print('PASS: complete 48000 IMU + 15000/15000 eyes, all eight channel intervals 4 ms after wire-archive roundtrip')
    with Path(str(full)+'.binary').open('rb') as src:
        binary_meta=json.loads(src.readline());binary_archive=path/'archive-binary'
        def binary_page(part,offset):
            header=src.readline().decode('ascii').strip();size=int(src.readline())
            body=src.read(size);assert src.read(1)==b'\n'
            return decode_binary_page(body,header)
        binary_dest,_=export_session(binary_meta,binary_page,binary_archive)
        assert src.read()==b''
    verify_archive(binary_meta,binary_archive)
    for name in ('imu.bin','eyes.bin','depth.bin','raw_manifest.json','joint.jsonl'):
        assert (archive/name).read_bytes()==(binary_archive/name).read_bytes(),name
    assert Path(binary_dest).name=='joint.jsonl'
    print('PASS: production binary HTTP pages -> same raw files, SHA256 manifests and joint JSONL as legacy JSON')
