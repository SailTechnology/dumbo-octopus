"""Whole-scene raw ADC equivalence and alternating local frontend timing."""
import argparse
import importlib.util
import json
import os
import sys
import time
from pathlib import Path
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key] = '1'
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
OPT = ROOT/'outputs/水池实测_Mac_20261202/多工况前向优化_20261204'
OLD = OPT/'上线前增量验证_20261204'
OUT = OPT/'实时接入改进_20261204/performance'
sys.path.insert(0,str(OLD))
from online_session import c
_entry = c.entry()
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from realtime_nav.fast_frontend import RawStream, warmup

def load_old():
    spec=importlib.util.spec_from_file_location('comparison_frontend',OLD/'frontend/incremental.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

def run(n):
    b=_entry.app.d.r.b
    meta=b.d.metadata(n)
    raw=np.fromfile(b.d.ROOT/b.d.SS[n]['raw_dir']/'eyes.bin',dtype=b.d.old.be.rf.fe.h.ex.EYE)
    old=load_old(); old.warmup(); warmup()
    a=old.RawStream(meta['boot_id'],meta['begin_us'],3)
    f=RawStream(meta['boot_id'],meta['begin_us'],3)
    end=raw['t'].max(axis=1).astype('i8')
    previous=0; i=0; timings=[[],[]]; counts=0; max_error=0.; columns=None
    last=int(end[-1]); watermark=int(meta['begin_us'])+750000
    while watermark<=last:
        ix=int(np.searchsorted(end,watermark,side='right'))
        batch=raw[previous:ix]; previous=ix
        results=[None,None]
        for k in ((0,1) if i%2==0 else (1,0)):
            t=time.perf_counter();results[k]=(a if k==0 else f).push(batch,meta['boot_id'],watermark)
            timings[k].append((time.perf_counter()-t)*1000)
        assert len(results[0])==len(results[1])
        for x,y in zip(*results):
            pd.testing.assert_frame_equal(x,y,check_exact=True)
            columns=list(x.columns);counts+=1
            numeric=x.select_dtypes(include=[np.number]).columns
            for col in numeric:
                xv=x[col].to_numpy(dtype=float);yv=y[col].to_numpy(dtype=float)
                valid=np.isfinite(xv)&np.isfinite(yv)
                if valid.any():max_error=max(max_error,float(np.max(np.abs(xv[valid]-yv[valid]))))
        i+=1;watermark+=250000
    def stats(v):return dict(p50=float(np.percentile(v,50)),p95=float(np.percentile(v,95)),max=float(max(v)))
    result=dict(scene=n,windows=counts,raw_records=previous,baseline_ms=stats(timings[0]),cached_ms=stats(timings[1]),
                exact_dataframe=True,max_numeric_abs_error=max_error,columns=columns,
                timing_scope='push only, structured ADC batch, includes frontend and buffer, excludes input conversion, navigation, transport and GUI',
                navigation_equivalence='not tested; exact feature frames only',whole_complete_windows=True)
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/f'frontend_scene_{n:02d}.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('scenes',nargs='+',type=int)
    for scene in parser.parse_args().scenes:run(scene)
