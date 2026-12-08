"""Independent CRC8 waveforms -> production streaming C decoder; no hardware.

Requires NumPy and a host C compiler. All generated data stays in --output.
With --data-root, also test measured background and old CRC16 recordings as
negative inputs for the explicitly selected CRC8 mode.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import numpy as np

RAW=np.dtype([('us','<u8'),('raw','<i4'),('eye','u1'),('channel','u1'),('counter','u1'),('flags','u1')])

def reference_crc(data):
    # Integer polynomial division, independent of the C shift-register code.
    dividend=int.from_bytes(data,'big')<<8
    while dividend.bit_length()>8:
        dividend^=0x107<<(dividend.bit_length()-9)
    return dividend

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--cc',required=True)
    p.add_argument('--data-root',type=Path)
    args=p.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    root=Path(__file__).resolve().parents[1];stage=out/'source';stage.mkdir(exist_ok=True)
    names=['tests/optical_pool_stream.c','main/optical_link_decoder.c','main/optical_link_pool.c',
           'include/optical_link_decoder.h','include/optical_link_pool.h','include/optical_link_wire.h']
    hashes={}
    for rel in names:
        src=root/rel;hashes[rel]=hashlib.sha256(src.read_bytes()).hexdigest();shutil.copyfile(src,stage/src.name)
    exe=stage/'stream.exe'
    subprocess.run([args.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror','optical_pool_stream.c',
                    'optical_link_decoder.c','optical_link_pool.c','-o',str(exe)],cwd=stage,check=True)
    def replay(path,skip=0):
        result=subprocess.run([str(exe),str(path),str(skip),'8'],check=True,text=True,capture_output=True)
        rows=[json.loads(x) for x in result.stdout.splitlines()]
        return rows[:-1],rows[-1]
    assert reference_crc(b'123456789')==0xf4
    rng=np.random.default_rng(1208);cases=[];failures=[]
    expected=[];symbols=[];bad_symbols=[];mixed_symbols=[]
    for i in range(400):
        x=int(rng.integers(0,10001));y=int(rng.integers(0,8001));test=i%2
        # Include exact pool limits and long equal-bit runs in the payload.
        if i%17==0:x,y=10000,8000
        if i%19==0:x,y=0,0
        packed=x|(y<<14)|((i%32)<<27)
        header=bytes([0x55,0xb7 if test else 0xb6])+packed.to_bytes(4,'little')
        crc=reference_crc(header[1:]);frame=header+bytes([crc])
        expected.append((i%32,x,y,test))
        bad=header+bytes([crc^0xa5])
        for destination,word in ((symbols,frame),(bad_symbols,bad),(mixed_symbols,bad if i%7==3 else frame)):
            bits=np.unpackbits(np.frombuffer(word,dtype=np.uint8))
            if bits.sum()>28:bits=1-bits
            destination.extend(bits.repeat(5));destination.extend([0]*48)
    def samples(bits,background=False,noise_only=False,drop=False):
        level=np.asarray(list(bits)+[0]*800,dtype=float)
        a=np.exp(-500/1034);b=np.exp(-500/3300);v1=v2=0.;filtered=np.empty(len(level))
        for i,u in enumerate(level):
            old=v1;v1=u+(v1-u)*a;v2=u+(v2-u)*b+(old-u)*1034/(1034-3300)*(a-b);filtered[i]=v2
        t=np.arange(len(level),dtype=np.int64)*500+1000000
        values=2700000-100000*filtered+rng.normal(0,12,len(level))
        if background:values+=142000*np.sin(t*2*np.pi/10000)+27000*np.sin(t*4*np.pi/10000)
        if noise_only:values=2700000+142000*np.sin(t*2*np.pi/10000)+rng.normal(0,9000,len(level))
        rows=np.zeros(len(level),dtype=RAW);rows['us']=t;rows['raw']=values.astype(np.int32)
        rows['counter']=np.arange(len(level),dtype=np.uint8)
        if drop:
            rows['us']+=rng.integers(0,100,len(rows),dtype=np.uint64)
            rows=rows[rng.uniform(size=len(rows))>.085]
        return rows
    for name,options,positive in [('clean',{},True),('background',{'background':True},True),
             ('background_read_gaps',{'background':True,'drop':True},True),
             ('mixed_bad_crc',{},True),('bad_crc',{},False),('noise',{'noise_only':True},False)]:
        rows=samples(bad_symbols if name=='bad_crc' else mixed_symbols if name=='mixed_bad_crc' else symbols,**options)
        path=out/(name+'.bin');rows.tofile(path)
        for skip in ([0,127,1024] if positive else [0]):
            packets,stats=replay(path,skip);wrong=[];last=-1;missing=0
            if positive:
                for packet in packets:
                    identity=(packet['sequence'],packet['x_mm'],packet['y_mm'],packet['test'])
                    # Duplicate payloads may recur, so compare within the
                    # frame slot inferred solely from its reported RX time.
                    frame=round((packet['end_us']-1140000)/164000)
                    if not 0<=frame<len(expected) or identity!=expected[frame] or frame<=last or (name=='mixed_bad_crc' and frame%7==3):
                        wrong.append(packet)
                    if last>=0:missing+=max(0,frame-last-1)
                    last=frame
                allowed_missing=58 if name=='mixed_bad_crc' else 0
                if wrong or len(packets)<len(expected)-8-allowed_missing or missing>allowed_missing:
                    failures.append({'name':name,'skip':skip,'wrong':wrong,'missing':missing,'count':len(packets)})
            elif packets:failures.append({'name':name,'packets':packets})
            cases.append(dict(name=name,skip=skip,samples=len(rows),positive=positive,wrong=len(wrong),missing=missing,**stats))
            print(cases[-1],flush=True)
    if args.data_root:
        # CRC16 real recordings are never presented as CRC8 hardware evidence.
        known=json.loads((args.data_root/'analysis/final_400bit_diagnosis.json').read_text(encoding='utf-8'))['cases']
        paths=[Path(c['run'])/'raw.bin' for c in known.values()]
        paths += [f for f in (args.data_root/'raw').rglob('raw.bin') if '背景记录' in str(f)]
        for i,src in enumerate(paths):
            if not src.exists():
                src=args.data_root/'raw'/src.relative_to(src.parents[3])
            if not src.stat().st_size:continue
            path=out/f'measured_negative_{i}.bin';shutil.copyfile(src,path)
            packets,stats=replay(path)
            cases.append(dict(name='measured_background' if '背景记录' in str(src) else 'legacy_crc16_mismatch',
                              source=str(src),sha256=hashlib.sha256(src.read_bytes()).hexdigest(),positive=False,**stats))
            if packets:failures.append({'source':str(src),'packets':packets})
            print(cases[-1],flush=True)
    result=dict(kind='crc8_stream_model_and_negative_validation',source_sha256=hashes,cases=cases,failures=failures,
                physical_crc8_test=False)
    (out/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    assert not failures,failures
    print('PASS CRC8 stream models, bad checksum/noise, measured background and selected-format isolation')

if __name__=='__main__':main()
