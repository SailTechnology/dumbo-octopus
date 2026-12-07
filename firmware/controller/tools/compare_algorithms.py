"""Replay the SAME input through production algorithms; never connects to hardware.

CSV: time_s,roll_deg,pitch_deg,yaw_deg,roll_rate_dps,pitch_rate_dps,yaw_rate_dps,imu_valid
Use --config repeatedly for exported parameter files, or --smoke for a synthetic example.
"""
import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root.parents[1]/'地面站'))
from parameter_contract import defaults,validate,SCHEMA

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--cc',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--input',type=Path);p.add_argument('--config',type=Path,action='append',default=[])
    p.add_argument('--smoke',action='store_true');a=p.parse_args()
    if not a.smoke and (not a.input or not a.config):p.error('provide --input and --config, or --smoke')
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,PATH=str(a.cc.parent)+os.pathsep+os.environ.get('PATH',''))
    exe=out/'control_replay.exe'
    subprocess.run([str(a.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',str(root/'include'),str(root/'tools/control_replay.c'),'-o',str(exe)],check=True,env=env)
    cols='time_s roll_deg pitch_deg yaw_deg roll_rate_dps pitch_rate_dps yaw_rate_dps imu_valid'.split()
    if a.input:
        rows=list(csv.DictReader(a.input.open(encoding='utf-8-sig')))
        samples=[[float(row[k]) for k in cols] for row in rows]
    else:
        samples=[[i*.02,10*math.sin(i*.02),0,0,10*math.cos(i*.02),0,0,int(not 200<=i<210)] for i in range(501)]
    if not samples:raise ValueError('empty input')
    previous=-1
    for row in samples:
        if any(not math.isfinite(v) for v in row) or row[0]<=previous or row[0]<0 or row[-1] not in (0,1):raise ValueError('nonfinite value, nonmonotonic time or invalid IMU flag')
        previous=row[0]
    configs=[]
    for path in a.config:
        doc=json.loads(path.read_text(encoding='utf-8-sig'));configs.append((path.stem,validate(doc.get('config',doc))))
    if not configs:
        for mode in range(3):
            c=defaults();c.update(stabilize=True,controller_id=mode,rate_i=[.1]*3,rate_d=[.01]*3);configs.append((f'controller_{mode}',c))
    reports=[]
    inputs='\n'.join(' '.join(str(int(v)) if i==7 else str(v) for i,v in enumerate(row)) for row in samples)
    for index,(name,config) in enumerate(configs):
        values=[]
        for field in SCHEMA['parameters']:
            v=config[field['key']];values.extend(v if isinstance(v,list) else [v])
        wire=' '.join(str(int(v)) if isinstance(v,bool) else str(v) for v in values)+'\n'+inputs+'\n'
        result=subprocess.run([str(exe)],input=wire,capture_output=True,text=True,check=True,env=env)
        stem=f'{index:02d}_{name}';(out/(stem+'.csv')).write_text(result.stdout,encoding='utf-8')
        (out/(stem+'.parameters.json')).write_text(json.dumps(config,indent=2),encoding='utf-8')
        records=list(csv.DictReader(io.StringIO(result.stdout)))
        if len(records)!=len(samples):raise RuntimeError('replay sample loss')
        reports.append(dict(name=name,frames=len(records),saturated_frames=sum(int(r['saturated']) for r in records),max_roll_correction_us=max(abs(float(r['roll_us'])) for r in records)))
    report=dict(hardware_io=False,synthetic_input=not bool(a.input),evidence='open_loop_replay_not_closed_loop_plant_validation',input_sha256=hashlib.sha256(inputs.encode()).hexdigest(),algorithms=reports)
    (out/'comparison.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print(json.dumps(report))
if __name__=='__main__':main()
