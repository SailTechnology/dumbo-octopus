"""Compile the production streaming decoder and replay immutable raw ADC data.

No hardware or network. NumPy is used for binary records and test stimuli only.
The C decoder receives samples in order; expected XY/sequence are never inputs.
"""
import argparse
import binascii
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import time
import numpy as np

RAW=np.dtype([('us','<u8'),('raw','<i4'),('eye','u1'),('channel','u1'),('counter','u1'),('flags','u1')])

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data-root',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--cc',required=True)
    args=ap.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    root=Path(__file__).resolve().parents[1]
    stage=out/'sources';stage.mkdir(exist_ok=True)
    sources=['main/optical_link_pool.c','main/optical_link_decoder.c','include/optical_link_pool.h',
             'include/optical_link_decoder.h','include/optical_link_wire.h','tests/optical_pool_stream.c']
    hashes={}
    for rel in sources:
        p=root/rel;hashes[rel]=hashlib.sha256(p.read_bytes()).hexdigest();shutil.copyfile(p,stage/p.name)
    exe=stage/'replay.exe'
    subprocess.run([args.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror',
        'optical_pool_stream.c','optical_link_decoder.c','optical_link_pool.c','-o',str(exe)],cwd=stage,check=True)
    def replay(raw,skip=0):
        p=subprocess.run([str(exe),str(raw),str(skip)],capture_output=True,text=True,check=True)
        rows=[json.loads(x) for x in p.stdout.splitlines()];return rows[:-1],rows[-1]
    cases=json.loads((args.data_root/'analysis/final_400bit_diagnosis.json').read_text(encoding='utf-8'))['cases']
    results={};failures=[]
    offsets=sorted(set([0,1,33,127,251,512,1024,2048,4096]+np.random.default_rng(20261208).integers(2,4096,32).tolist()))
    for name,cfg in cases.items():
        raw=Path(cfg['run'])/'raw.bin'
        if not raw.exists():raw=args.data_root/'raw'/Path(cfg['run']).relative_to(Path(cfg['run']).parents[2])/'raw.bin'
        local=out/(name+'.bin');shutil.copyfile(raw,local);samples=np.fromfile(local,dtype=RAW)
        input_path=raw.parent.parent/'输入坐标.jsonl'
        allowed=set();inputs=[]
        if input_path.exists():
            inputs=[json.loads(x) for x in input_path.read_text(encoding='utf-8').splitlines()]
            allowed={(j['x_mm'],j['y_mm']) for j in inputs}
        case_results=[]
        for skip in offsets:
            packets,stats=replay(local,skip)
            common=[p for p in packets if int(samples['us'][0])+5000000<=p['end_us']<=int(samples['us'][0])+55000000]
            dt=np.diff([p['end_us'] for p in common]);steps=np.diff([p['sequence'] for p in common])%32
            wrong=[p for p in common if ((p['x_mm'],p['y_mm']) not in allowed if allowed else
                not (p['test'] and p['y_mm']-p['x_mm']==1000 and (p['x_mm']-1000)%32==p['sequence']))]
            cursor=0;order_errors=0
            for packet in common if inputs else []:
                found=next((i for i in range(cursor,len(inputs)) if inputs[i]['x_mm']==packet['x_mm'] and inputs[i]['y_mm']==packet['y_mm']),None)
                if found is None:order_errors+=1
                else:cursor=found+1
            record=dict(skip=skip,common_packets=len(common),missing=int(np.maximum(steps-1,0).sum()),
                        duplicate_steps=int((steps==0).sum()),wrong_payloads=len(wrong),input_order_errors=order_errors,max_interval_us=int(dt.max()),**stats)
            case_results.append(record)
            if record['missing'] or record['wrong_payloads'] or record['duplicate_steps'] or order_errors:failures.append([name,record])
            if skip==0:(out/(name+'_packets.json')).write_text(json.dumps(packets,indent=2),encoding='utf-8')
        results[name]=dict(raw_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(),runs=case_results)
        print(name,'offsets',len(offsets),'missing',[r['missing'] for r in case_results],flush=True)
    negatives=[]
    for i,raw in enumerate((args.data_root/'raw').rglob('raw.bin')):
        if '背景记录' not in str(raw) or raw.stat().st_size==0:continue
        local=out/f'background_{i}.bin';shutil.copyfile(raw,local);packets,stats=replay(local)
        negatives.append(dict(name='measured_background',source=str(raw),samples=raw.stat().st_size//16,**stats))
        if packets:failures.append(['background',packets])
    rng=np.random.default_rng(51637)
    for kind in ('noise','bad_crc'):
        n=240000;rows=np.zeros(n,dtype=RAW);t=np.arange(n,dtype=np.int64)*500+1000000
        rows['us']=t;rows['counter']=np.arange(n,dtype=np.uint8)
        if kind=='noise':
            values=2700000+142000*np.sin(t*2*np.pi/10000)+9000*rng.standard_normal(n)
        else:
            bits=[]
            for i in range(660):
                xy=int(rng.integers(0,10001))|(int(rng.integers(0,8001))<<14)|((i%32)<<27)
                header=bytes([0x55,0xb4])+xy.to_bytes(4,'little')
                # Spread the intentional checksum corruption across 8 bits.
                # A one-bit waveform corruption can itself be reversed by
                # channel distortion; logical single-bit CRC rejection is
                # covered separately in the protocol unit test.
                crc=binascii.crc_hqx(header[1:],0xffff)^0xa5a5
                frame=header+crc.to_bytes(2,'little')
                bits.extend(np.unpackbits(np.frombuffer(frame,dtype=np.uint8)).repeat(5));bits.extend([0]*48)
            # Independent analog forward model; feeding ideal steps into an
            # inverse-RC equalizer would deliberately create artificial ISI.
            level=np.asarray(bits[:n],dtype=float);v1=v2=0.;filtered=np.empty(n)
            a=np.exp(-500/1034);b=np.exp(-500/3300)
            for i,u in enumerate(level):
                old=v1;v1=u+(v1-u)*a
                v2=u+(v2-u)*b+(old-u)*1034/(1034-3300)*(a-b);filtered[i]=v2
            values=2700000-100000*filtered+rng.normal(0,12,n)
        rows['raw']=values.astype(np.int32);path=out/(kind+'.bin');rows.tofile(path)
        packets,stats=replay(path);negatives.append(dict(name=kind,samples=n,**stats))
        if packets:failures.append([kind,packets])
    result=dict(kind='causal_streaming_offline_validation',source_sha256=hashes,offsets=offsets,
        comparison_window='first raw + 5 s to first raw + 55 s; identical for every start offset',
        cases=results,negative_controls=negatives,failures=failures)
    (out/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    print('negative_controls',[(x['name'],x['returned']) for x in negatives],flush=True)
    assert not failures,failures
    print('PASS: streamed real samples, varied initial states, correct payloads, negative controls')

if __name__=='__main__':main()
