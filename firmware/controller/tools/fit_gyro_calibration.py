"""Fit a gyro correction matrix from static gravity directions and rotations.

Implements the multi-position calibration principle of Tedaldi et al., ICRA
2014, DOI 10.1109/ICRA.2014.6907297. This is an independent implementation.
Static intervals are calibration-protocol assumptions, never in-motion ZUPT.
The result is an offline candidate; this tool never writes device NVS.
Requires NumPy and SciPy. Accepts controller 0.4.3 and 0.4.4 CSV by column name.
0.4.4 time_s is already corrected; leave --time-scale at its default of 1.
"""
from pathlib import Path
import argparse
import hashlib
import json
import numpy as np
from scipy.optimize import least_squares


def read_csv(path):
    with Path(path).open(encoding='utf-8-sig') as stream:
        header=stream.readline().strip().split(',')
        data=np.loadtxt(stream,delimiter=',')
    if data.ndim!=2:raise ValueError('incomplete IMU CSV')
    names=['time_s','ax_mps2','ay_mps2','az_mps2','gx_rps','gy_rps','gz_rps']
    values=data[:,[header.index(k) for k in names]]
    if not np.isfinite(values).all():raise ValueError('non-finite IMU data')
    t=values[:,0];dt=np.diff(t)
    if len(t)<100 or np.any(dt<=0) or np.max(dt)/np.median(dt)>1.5:
        raise ValueError('insufficient samples or a timestamp gap')
    return t,values[:,1:4],values[:,4:7]


def candidate_static_intervals(t,acc,gyro):
    """Find quiet intervals only within an explicitly static/move protocol."""
    rate=1/np.median(np.diff(t));first=t<=t[0]+2
    if first.sum()<rate or np.max(np.std(acc[first],axis=0))>.03 or np.max(np.std(gyro[first],axis=0))>.003:
        raise ValueError('first two seconds must be a fixed-board calibration interval')
    bias=gyro[first].mean(0);block=max(2,round(rate*.5));flags=[]
    for start in range(0,len(t),block):
        stop=min(start+block,len(t));a=acc[start:stop];w=gyro[start:stop]
        quiet=(len(a)>=block and np.max(np.std(a,axis=0))<.03
               and np.max(np.std(w,axis=0))<.003
               and np.linalg.norm(w.mean(0)-bias)<.02
               and abs(np.linalg.norm(a.mean(0))-9.80665)<.35)
        flags.append((start,stop,quiet))
    intervals=[];begin=None
    for start,stop,quiet in flags+[(len(t),len(t),False)]:
        if quiet and begin is None:begin=start
        if not quiet and begin is not None:
            guard=round(rate*.1);left=begin+guard;right=start-guard
            if right-left>=rate:intervals.append((left,right))
            begin=None
    return intervals


def normalize(v):
    return v/np.linalg.norm(v,axis=-1,keepdims=True)


def multiply(a,b):
    aw,av=a[:,:1],a[:,1:];bw,bv=b[:,:1],b[:,1:]
    return np.column_stack([(aw*bw-np.sum(av*bv,axis=1,keepdims=True))[:,0],
                            aw*bv+bw*av+np.cross(av,bv)])


def rotate(q,v):
    x=2*np.cross(q[:,1:],v)
    return v+q[:,:1]*x+np.cross(q[:,1:],x)


def prepare_pairs(t,acc,gyro,intervals):
    if len(intervals)<12:raise ValueError('need at least twelve distinct static poses separated by rotations')
    directions=normalize(np.array([acc[start:stop].mean(0) for start,stop in intervals]))
    coverage=np.linalg.eigvalsh(np.cov(directions.T))
    if coverage[0]<.04:raise ValueError('gravity directions do not sufficiently cover three dimensions')
    static_gyro=np.concatenate([gyro[start:stop] for start,stop in intervals])
    bias=static_gyro.mean(0)
    pairs=[]
    for i in range(len(intervals)-1):
        if np.dot(directions[i],directions[i+1])>np.cos(np.deg2rad(12)):continue
        start=intervals[i][1]-1;stop=intervals[i+1][0]
        pairs.append({'gyro':gyro[start:stop+1]-bias,'dt':np.diff(t[start:stop+1]),
                      'start':directions[i],'end':directions[i+1],
                      'interval_indices':[i,i+1]})
    if len(pairs)<10:raise ValueError('need ten or more excited orientation transitions')
    return pairs,bias,coverage


def packed(pairs):
    size=max(len(p['dt']) for p in pairs);count=len(pairs)
    gyro=np.zeros((count,size+1,3));dt=np.zeros((count,size))
    for i,p in enumerate(pairs):
        n=len(p['dt']);gyro[i,:n+1]=p['gyro'];dt[i,:n]=p['dt']
    return gyro,dt,np.array([p['start'] for p in pairs]),np.array([p['end'] for p in pairs])


def endpoint_directions(matrix,pack):
    gyro,dt,start,_=pack;w=gyro@matrix.T
    q=np.tile([1.,0.,0.,0.],(len(w),1))
    for step in range(dt.shape[1]):
        h=dt[:,step:step+1];a=w[:,step];b=w[:,step+1]
        rv=.5*(a+b)*h+np.cross(a,b)*h*h/12
        angle=np.linalg.norm(rv,axis=1,keepdims=True)
        factor=.5*np.sinc(angle/(2*np.pi))
        dq=np.column_stack([np.cos(angle[:,0]/2),rv*factor])
        q=normalize(multiply(q,dq))
    conjugate=q.copy();conjugate[:,1:]*=-1
    return rotate(conjugate,start)


def angular_errors(matrix,pack):
    predicted=endpoint_directions(matrix,pack);truth=pack[3]
    return np.rad2deg(np.arctan2(np.linalg.norm(np.cross(predicted,truth),axis=1),
                                np.sum(predicted*truth,axis=1)))


def fit_arrays(t,acc,gyro,intervals=None,*,time_scale=1.):
    """Return a numerical candidate or a rejection, never physical acceptance."""
    try:
        if not np.isfinite(time_scale) or not .95 <= time_scale <= 1.05:
            raise ValueError('time scale must be finite and within 0.95..1.05')
        csv_t=np.asarray(t,dtype=float)
        t=csv_t[0]+(csv_t-csv_t[0])*time_scale
        if intervals is None:intervals=candidate_static_intervals(t,acc,gyro)
        if any(a<0 or b>len(t) or a>=b for a,b in intervals):raise ValueError('invalid static interval bounds')
        if any(intervals[i][1]>intervals[i+1][0] for i in range(len(intervals)-1)):
            raise ValueError('static intervals must be ordered and disjoint')
        pairs,bias,coverage=prepare_pairs(t,acc,gyro,intervals)
        train=[p for i,p in enumerate(pairs) if i%4!=3]
        validation=[p for i,p in enumerate(pairs) if i%4==3]
        training_pack=packed(train);validation_pack=packed(validation)
        lower=np.full((3,3),-.1);upper=np.full((3,3),.1)
        np.fill_diagonal(lower,.9);np.fill_diagonal(upper,1.1)
        def residual(x):
            return (endpoint_directions(x.reshape(3,3),training_pack)-training_pack[3]).ravel()
        result=least_squares(residual,np.eye(3).ravel(),bounds=(lower.ravel(),upper.ravel()),
                             xtol=1e-10,ftol=1e-10,gtol=1e-10,max_nfev=50)
        matrix=result.x.reshape(3,3);singular=np.linalg.svd(result.jac,compute_uv=False)
        rank=int(np.sum(singular>singular[0]*1e-6));condition=float(singular[0]/max(singular[-1],1e-30))
        train_errors=angular_errors(matrix,training_pack)
        val_errors=angular_errors(matrix,validation_pack)
        baseline_val=angular_errors(np.eye(3),validation_pack)
        passed=bool(result.success and rank==9 and condition<1e5 and val_errors.max()<.2
                    and np.mean(val_errors**2)<np.mean(baseline_val**2)
                    and np.linalg.norm(matrix-np.eye(3),ord=2)<.1)
        return {'status':'candidate' if passed else 'rejected','numeric_fit_quality_passed':passed,
                'reason':None if passed else 'rank, conditioning, held transitions or matrix plausibility failed',
                'correction_matrix':matrix.tolist(),'formula':'corrected_gyro = matrix @ (measured_gyro - fresh_stationary_bias)',
                'fitted_dt_scale_from_csv':float(time_scale),
                'timebase_contract':'Use the same dt scale as fitting; changing only the runtime dt scale requires matrix_runtime = matrix_fit * fitted_dt_scale / runtime_dt_scale',
                'timebase_conversion_limit':'Conversion preserves integrated angles only if the gyro signal model itself is unchanged; no automatic temperature or clock-sensitivity compensation',
                'calibration_dataset_mean_bias_rps':bias.tolist(),
                'bias_must_be_reestimated_at_mission_start':True,
                'static_interval_count':len(intervals),'static_intervals_s':[[float(t[a]),float(t[b-1])] for a,b in intervals],
                'static_intervals_csv_s':[[float(csv_t[a]),float(csv_t[b-1])] for a,b in intervals],
                'transition_count':len(pairs),'training_transition_count':len(train),'validation_transition_count':len(validation),
                'training_endpoint_errors_deg':train_errors.tolist(),'validation_endpoint_errors_deg':val_errors.tolist(),
                'baseline_validation_endpoint_errors_deg':baseline_val.tolist(),
                'jacobian_singular_values':singular.tolist(),'jacobian_rank':rank,'jacobian_condition':condition,
                'gravity_coverage_eigenvalues':coverage.tolist(),'optimizer_success':bool(result.success),
                'static_intervals_are_protocol_assumptions':True,
                'physical_parameters_validated':False,'navigation_accuracy_validated':False,'device_nvs_written':False}
    except ValueError as error:
        return {'status':'rejected','numeric_fit_quality_passed':False,'reason':str(error),
                'physical_parameters_validated':False,'navigation_accuracy_validated':False,'device_nvs_written':False}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--intervals',type=Path,help='Optional JSON [[start_s,end_s],...] from the static/move protocol')
    parser.add_argument('--time-scale',type=float,default=1.,help='Physical/CSV delta-time ratio measured for this calibration session; default preserves CSV time')
    args=parser.parse_args();t,a,w=read_csv(args.input);intervals=None
    if args.intervals:
        entries=json.loads(args.intervals.read_text(encoding='utf-8-sig'))
        intervals=[(int(np.searchsorted(t,left)),int(np.searchsorted(t,right,side='right'))) for left,right in entries]
    report=fit_arrays(t,a,w,intervals,time_scale=args.time_scale)
    report.update({'method':'multi-position gravity endpoint gyro matrix fit; held transitions, no yaw reference',
                   'source_csv':str(args.input.resolve()),'source_csv_sha256':hashlib.sha256(args.input.read_bytes()).hexdigest(),
                   'script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()})
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
