"""Read-only relative-clock observation, independent of physical stillness.

Polls a coherent /api/status snapshot and records counter/timebase statistics.
Never starts calibration, navigation recording, or changes a parameter. Host
timing includes FIFO/processing latency and millisecond publication rounding;
neither PC nor ESP32 is a calibrated SI-time reference here.
"""
from pathlib import Path
import argparse
from datetime import datetime
import json
import time
import urllib.request
import numpy as np


def regress(points):
    t=np.array([r['updated_ms'] for r in points],float)*.001
    count=np.array([r['unwrapped_samples'] for r in points],float)
    x=t-t.mean(); y=count-count.mean()
    rate=float(x@y/(x@x)); residual=y-rate*x
    return {'points':len(points),'span_s':float(t[-1]-t[0]),'observed_rate_hz':rate,
            'scale_relative_to_nominal_800':800/rate,
            'rms_residual_samples':float(np.sqrt(np.mean(residual**2))),
            'max_residual_samples':float(np.max(np.abs(residual)))}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://172.20.10.11')
    parser.add_argument('--seconds',type=float,default=120.)
    parser.add_argument('--interval',type=float,default=.5)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if not 30<=args.seconds<=600 or not .25<=args.interval<=2:
        parser.error('seconds 30..600 and interval .25..2 required')
    if args.output.exists():parser.error('output already exists; choose a new observation filename')
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    def get():
        with opener.open(args.url.rstrip('/')+'/api/status',timeout=4) as response:return json.load(response)
    started=time.monotonic(); before=get(); points=[]; failures=[]
    epoch=0; previous=None
    keys=['samples','updated_ms','age_ms','fresh','timebase_ready','timebase_estimated_scale',
          'timebase_applied_scale','record_timebase_scale','timebase_residual_rms_us',
          'timebase_residual_max_us','timebase_window_s','temperature_c','last_dt_us',
          'spi_errors','invalid_frames','timing_errors','saturation_events','driver_error',
          'fifo_high_water_frames','record_count','recording','calibrating','accel_calibrating']
    while time.monotonic()-started<=args.seconds:
        request_at=time.monotonic()
        try:
            current=get(); received=time.monotonic(); nav=current['navigation']
            if current['device_id']!=before['device_id'] or current['version']!=before['version']:
                raise RuntimeError('device identity or firmware changed')
            row={k:nav[k] for k in keys}
            if not row['fresh']:raise ValueError('stale snapshot')
            if previous and row['updated_ms']<previous['updated_ms']:raise RuntimeError('device timestamp reset')
            if previous and row['samples']<previous['samples']:
                if previous['samples']-row['samples']>2**31:epoch+=2**32
                else:raise RuntimeError('sample counter reset')
            row.update(unwrapped_samples=row['samples']+epoch,
                       request_start_s=request_at-started,response_end_s=received-started,
                       response_elapsed_ms=(received-request_at)*1000,uptime_ms=current['uptime_ms'])
            if not previous or row['updated_ms']>previous['updated_ms']:points.append(row)
            previous=row
        except RuntimeError:raise
        except (OSError,ValueError,KeyError) as error:
            failures.append({'at_s':time.monotonic()-started,'error':str(error)})
        delay=args.interval-(time.monotonic()-request_at)
        if delay>0:time.sleep(delay)
    after=get()
    if len(points)<30 or points[-1]['updated_ms']-points[0]['updated_ms']<args.seconds*800:
        raise RuntimeError('insufficient fresh relative-clock observations')
    global_fit=regress(points); origin=points[0]['updated_ms']; blocks=[]
    for width in [15,30,60]:
        for i in range(int(global_fit['span_s']//width)):
            part=[p for p in points if width*1000*i<=p['updated_ms']-origin<width*1000*(i+1)]
            if len(part)>=20:blocks.append({'block_width_s':width,'index':i,**regress(part)})
    error_keys=['spi_errors','invalid_frames','timing_errors','saturation_events','driver_error','temperature_read_errors']
    delta={k:after['navigation'][k]-before['navigation'][k] for k in error_keys}
    same_keys=['accel_bias_mps2','accel_scale','accel_calibration_poses','filter_registers','config_registers']
    preserved={k:before['navigation'][k]==after['navigation'][k] for k in same_keys}
    parameter_state_unchanged=all(preserved.values())
    result={'observed_at':datetime.now().astimezone().isoformat(),'device_id':before['device_id'],'version':before['version'],
            'points':points,'failures':failures,'global_count_fit':global_fit,'nonoverlapping_block_fits':blocks,
            'error_counter_delta':delta,'parameters_and_registers_unchanged':preserved,
            'relative_clock_observation_valid':all(v==0 for v in delta.values()) and parameter_state_unchanged,
            'before':before,'after':after,'http_methods_used':['GET'],'physical_stationarity_assumed':False,
            'device_commands_sent':False,'navigation_accuracy_validated':False,
            'limits':['Counter timestamp is read-completion time rounded to milliseconds, not analog sample time',
                      'Rolling clock estimates share data; spread is not independent statistical confidence',
                      'No calibrated absolute time, gyro scale or relative sensor phase is identified']}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:result[k] for k in ['device_id','version','global_count_fit','relative_clock_observation_valid','error_counter_delta']},indent=2),flush=True)


if __name__=='__main__':main()
