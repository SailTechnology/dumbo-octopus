"""Compile production protocol/decoder/strength/TX-to-RX model tests offline."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cc',required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    root=Path(__file__).resolve().parents[1];beacon=root.parent/'beacon'
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    decoder=[root/'main/optical_link_decoder.c',root/'main/optical_link_pool.c']
    suites={
        'decoder':[root/'tests/test_optical_link_decoder.c',*decoder],
        'decisions':[root/'tests/test_optical_pool_decisions.c',decoder[0]],
        'strength':[root/'tests/test_optical_link_strength.c',root/'main/optical_link_strength.c'],
        'end_to_end':[root/'tests/test_optical_link_end_to_end.c',beacon/'main/beacon_core.c',*decoder],
    }
    result={};hashes={}
    for name,sources in suites.items():
        exe=out/(name+('.exe' if os.name=='nt' else ''))
        command=[a.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',str(root/'include'),
                 '-I',str(beacon/'include'),*[str(s) for s in sources],'-o',str(exe)]
        if os.name!='nt':command.append('-lm')
        subprocess.run(command,check=True)
        completed=subprocess.run([str(exe)],check=True,capture_output=True,text=True)
        (out/(name+'.log')).write_text(completed.stdout+completed.stderr,encoding='utf-8')
        print(completed.stdout,end='',flush=True);result[name]='pass'
        for s in sources:hashes[str(s.relative_to(root.parent))]=hashlib.sha256(s.read_bytes()).hexdigest()
    for s in list((root/'include').glob('optical_link*.h'))+[beacon/'include/beacon_core.h',beacon/'include/optical_link_wire.h']:
        hashes[str(s.relative_to(root.parent))]=hashlib.sha256(s.read_bytes()).hexdigest()
    assert (root/'include/optical_link_wire.h').read_bytes()==(beacon/'include/optical_link_wire.h').read_bytes()
    (out/'validation.json').write_text(json.dumps(dict(suites=result,source_sha256=hashes,physical_test=False),indent=2),encoding='utf-8')

if __name__=='__main__':main()
