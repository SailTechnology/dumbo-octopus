"""Collect the bounded read-only 0.4.6 clock snapshots and replay their fits.

No navigation record, static calibration or parameter command is sent. The
exported clock pairs describe read completion, not analog aperture or SI time.
"""
from pathlib import Path
import argparse
from datetime import datetime
import json
import time
import urllib.request
import numpy as np


def fit_points(points):
    p=np.asarray(points,dtype=np.int64)
    x=(p[:,0]-p[0,0]).astype(float); y=(p[:,1]-p[0,1]).astype(float)
    x-=x.mean(); y-=y.mean()
    scale=float(x@y/(x@x)); residual=y-scale*x
    return {'scale':scale,'rms_us':float(np.sqrt(np.mean(residual**2))),
            'max_us':float(np.max(np.abs(residual))),
            'span_sensor_s':float((p[-1,0]-p[0,0])*1e-6),
            'span_host_s':float((p[-1,1]-p[0,1])*1e-6),'point_count':len(points)}


def validate(trace):
    count=trace['count']; points=trace['points']
    columns=trace['point_columns']
    if columns not in [
            ['sensor_nominal_us','esp_read_completion_us'],
            ['sensor_nominal_us','esp_fifo_read_completion_us','esp_frame_processing_us']]:
        raise ValueError('unknown clock point columns')
    if (type(count) is not int or not 0<=count<=121 or len(points)!=count
            or any(len(p)!=len(columns) or any(type(v) is not int or v<0 for v in p) for p in points)):
        raise ValueError('invalid clock snapshot shape or integer units')
    if any(points[i][0]<=points[i-1][0] or points[i][1]<=points[i-1][1]
           or points[i][0]-points[i-1][0]<250000 for i in range(1,count)):
        raise ValueError('nonmonotonic or insufficiently spaced clock pairs')
    if count and trace['published_host_us']<points[-1][1]:
        raise ValueError('publication precedes its newest clock observation')
    if len(columns)==3 and any(p[2]<p[1] or p[2]>trace['published_host_us'] for p in points):
        raise ValueError('FIFO/processing/publication timestamp order is inconsistent')
    if count<2:return None
    fit=fit_points(points)
    differences={key:abs(fit[key]-trace[field]) for key,field in [
        ('scale','estimated_scale'),('rms_us','residual_rms_us'),('max_us','residual_max_us'),('span_sensor_s','window_s')]}
    if (differences['scale']>1e-12 or differences['rms_us']>1e-4
            or differences['max_us']>1e-4 or differences['span_sensor_s']>1e-10):
        raise ValueError('exported points do not reproduce device fit: '+str(differences))
    expected=(count==121 and fit['span_sensor_s']>=30 and .95<=fit['scale']<=1.05
              and fit['rms_us']<=2000 and fit['max_us']<=6000)
    if trace['ready']!=expected:raise ValueError('readiness does not match exported fit')
    return differences


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://172.20.10.11')
    parser.add_argument('--seconds',type=float,default=120)
    parser.add_argument('--interval',type=float,default=1.)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if not 30<=args.seconds<=600 or not .25<=args.interval<=5:parser.error('seconds 30..600; interval .25..5')
    if args.output.exists():parser.error('output already exists')
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    def get(endpoint):
        with opener.open(args.url.rstrip('/')+endpoint,timeout=4) as response:return json.load(response)
    before=get('/api/status'); start=time.monotonic(); traces=[]; failures=[]; pairs={}; last=None; fatal=None
    for_device=before['device_id']; for_version=before['version']
    while time.monotonic()-start<=args.seconds:
        at=time.monotonic()
        try:
            trace=get('/api/imu/timebase'); received=time.monotonic()
            if trace['device_id']!=for_device or trace['version']!=for_version:
                raise RuntimeError('device identity or firmware changed')
            if last and (trace['generation']<last['generation'] or trace['published_host_us']<last['published_host_us']):
                raise RuntimeError('clock snapshot history reset')
            diff=validate(trace)
            for point in trace['points']:
                x=point[0]; clocks=tuple(point[1:])
                if x in pairs and pairs[x]!=clocks:raise RuntimeError('overlapping snapshots disagree on one observation')
                pairs[x]=clocks
            trace.update(request_start_s=at-start,response_end_s=received-start,
                         response_elapsed_ms=(received-at)*1000,fit_replay_differences=diff)
            traces.append(trace); last=trace
        except RuntimeError as error:
            fatal=str(error); break
        except (OSError,ValueError,KeyError) as error:
            failures.append({'at_s':time.monotonic()-start,'error':str(error)})
        delay=args.interval-(time.monotonic()-at)
        if delay>0:time.sleep(delay)
    try:after=get('/api/status')
    except (OSError,ValueError,KeyError) as error:
        after=None; fatal=fatal or 'Final status unavailable: '+str(error)
    if after and (after['device_id']!=for_device or after['version']!=for_version
                  or after['uptime_ms']<before['uptime_ms']):
        fatal=fatal or 'Device identity, firmware or uptime changed before final status'
    ordered=[[x,*clocks] for x,clocks in sorted(pairs.items())]
    if len(traces)<20 or len(ordered)<121:fatal=fatal or 'insufficient raw clock observations'
    counters=['spi_errors','invalid_frames','timing_errors','saturation_events','driver_error','temperature_read_errors']
    delta={k:after['navigation'][k]-before['navigation'][k] for k in counters} if after else {}
    model_keys=['accel_bias_mps2','accel_scale','accel_calibration_poses','accel_calibration_temperature_c','filter_registers','config_registers']
    unchanged={k:before['navigation'][k]==after['navigation'][k] for k in model_keys} if after else {}
    result={'captured_at':datetime.now().astimezone().isoformat(),'device_id':for_device,'version':for_version,
            'snapshots':traces,'failures':failures,'unique_points':ordered,
            'global_fit':fit_points(ordered) if len(ordered)>=2 else None,'error_counter_delta':delta,
            'processed_global_fit':fit_points([[p[0],p[2]] for p in ordered]) if ordered and len(ordered[0])==3 else None,
            'saved_parameters_unchanged':unchanged,'before':before,'after':after,
            'observed_copy_cost_us_range':[min(t['copy_cost_us'] for t in traces),max(t['copy_cost_us'] for t in traces)] if traces else None,
            'observed_http_stack_min_free_bytes':min(t['http_stack_min_free_bytes'] for t in traces) if traces else None,
            'snapshot_validation_passed':not fatal and not failures and bool(after) and all(v==0 for v in delta.values()) and all(unchanged.values()),
            'capture_error':fatal,'partial_observations_preserved':bool(fatal),
            'http_methods_used':['GET'],'physical_stationarity_assumed':False,
            'navigation_record_or_parameter_commands_sent':False,'navigation_accuracy_validated':False,
            'limits':['Exported clock pairs are read-completion observations, not a calibrated oscillator or aperture reference',
                      'Snapshot windows overlap; they are not independent trials',
                      'Observed copy/stack statistics do not prove worst-case timing or stack bounds']}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:result[k] for k in ['device_id','version','global_fit','observed_copy_cost_us_range',
          'observed_http_stack_min_free_bytes','snapshot_validation_passed','error_counter_delta']},indent=2),flush=True)
    return 0 if result['snapshot_validation_passed'] else 2


if __name__=='__main__':raise SystemExit(main())
