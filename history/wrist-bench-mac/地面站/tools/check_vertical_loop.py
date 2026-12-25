"""Synthetic six-lamp pool test. The heave plant and horizontal eye poses are invented."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import app  # Use the same optics implementation as the station.
from fusion_observations import example_config, synthetic_decoded
from fusion_runtime import FusionRuntime
from pool_test import Z_REFERENCE, profile
from vertical_hold import VerticalPID, vertical_observation


def fixture(y=1.15,attitude_mode='imu_relative'):
    lamps=profile()['beacons']
    cfg=example_config('moving_eyes',synthetic=True)
    cfg['initial_state'].update(p_m=[2.35,y,.55],covariance_std=[.015]*15)
    cfg['fusion'].update(attitude_mode=attitude_mode,
        beacons={b['id']:{'position_world_m':b['position_m']} for b in lamps})
    cfg['optical']['decoder'].update(source='configured_beacons',frequencies_hz=[b['frequency_hz'] for b in lamps])
    for eye_id,sign in (('eye0',1),('eye1',-1)):
        cfg['fusion']['eyes'][eye_id].update(p_body_m=[0.,-.03*sign,0.],
            q_body_eye_wxyz=[math.sqrt(.5),sign*math.sqrt(.5),0,0])
        cfg['optical']['eyes'][eye_id]['id_mapping']={str(j+1):b['id'] for j,b in enumerate(lamps)}
    runtime=FusionRuntime(None,offline=True)
    runtime.initialize_synthetic(cfg)
    return runtime,lamps


def light_windows(runtime,lamps,t,center_z):
    # Each eye sees one of the two central lights. Slot 5 is physical ID6.
    for i,(slot,sign) in enumerate(((2,1),(5,-1))):
        lamp=lamps[slot-1]
        dy=abs(lamp['position_m'][1]-(runtime.config['initial_state']['p_m'][1]-.03*sign))
        v=-sign*(lamp['position_m'][2]-center_z)/dy/.8
        dec=synthetic_decoded(0.,v,t-.75)
        entry=dec['ids'][0]
        entry.update(id=slot,frequency_hz=lamp['frequency_hz'])
        dec['ids']=[entry]
        runtime.decoded(dec,i,9)


def scenario(target_z_m,*,blackout=False,y=1.15,ideal_state=False,attitude_mode='imu_relative'):
    runtime,lamps=fixture(y,attitude_mode)
    pid=VerticalPID(target_z_m)
    meta=dict(supported=True,boot_id=9,epoch='synthetic_epoch',
              diagnostics={'fusion_ready':True,'sample_age_s':0.,'timing_uncertainty_s':.001})
    def imu(n,acc):
        return dict(sequence=n,time_s=n*.01,epoch='synthetic_epoch',valid=True,
                    accel_mps2=[0,0,9.80665+acc+.001],gyro_rps=[0,0,0])
    runtime.ingest({**meta,'samples':[imu(0,0)]})
    z,velocity,hz=.55,0.,pid.trim
    history=[z];samples=[];commands=[];last_sent=-10.;latched=None;first_fix=None;reason=None
    for n in range(1,3001):
        t=n*.01
        if t-last_sent>=1.:hz=pid.trim
        # This is not a thrust identification or 6-DOF model.
        acc=.60*(hz-pid.trim)-.65*velocity
        z+=.01*velocity+.00005*acc
        velocity+=.01*acc
        history.append(z);samples.append(imu(n,acc))
        if n%20:continue
        if n%80==0 and (not blackout or n<240):
            light_windows(runtime,lamps,t,(history[n-37]+history[n-38])*.5)
        runtime.ingest({**meta,'samples':samples});samples=[]
        if latched is not None:continue
        try:
            obs=(dict(z_m=z,vz_mps=velocity,optical_time_s=t) if ideal_state else
                 vertical_observation(runtime.snapshot()))
        except ValueError as exc:
            if commands:latched=round(t,3);reason=str(exc)
            continue
        if first_fix is None:first_fix=obs['optical_time_s']
        if obs['optical_time_s']-first_fix<.75:continue
        decision=pid.step(t,obs['z_m'],obs['vz_mps'])
        hz=decision['hz'];last_sent=t;commands.append(hz)
    if not commands:raise AssertionError('no post-warmup control decision')
    return dict(input='ideal_state_PID_only' if ideal_state else 'two_eye_ESKF',z_reference=Z_REFERENCE,
                attitude_mode=None if ideal_state else attitude_mode,target_z_m=round(pid.target_z,4),
                initial_z_m=.55,y_m=y,final_truth_z_m=round(z,5),
                final_error_mm=round(1000*(pid.target_z-z),2),minimum_hz=round(min(commands),4),
                maximum_hz=round(max(commands),4),last_applied_hz=round(hz,4),
                decisions=len(commands),blackout_from_s=2.4 if blackout else None,latched_at_s=latched,reason=reason)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    up=scenario(.60,ideal_state=True);down=scenario(.50,ideal_state=True)
    fused=[scenario(.60),scenario(.50),scenario(.60,y=.70)]
    joint=[scenario(z,attitude_mode='joint') for z in (.60,.50)]
    lost=scenario(.60,blackout=True,attitude_mode='joint')
    assert up['maximum_hz']>.75 and down['minimum_hz']<.75
    assert all(abs(r['final_error_mm'])<10 and r['latched_at_s'] is None for r in (up,down))
    assert fused[0]['maximum_hz']>.75 and fused[1]['minimum_hz']<.75
    assert all(r['latched_at_s'] is None and abs(r['final_error_mm'])<10 for r in joint)
    assert 2.4<=lost['latched_at_s']<4 and lost['last_applied_hz']==.75
    report=dict(evidence='synthetic decoded bearings + IMU, production delayed fusion/PID, invented 1-D plant; no hardware/CFD',
                duration_s=30,imu_hz=100,optical_window_s=.75,nonoverlap_interval_s=.80,
                scenarios=[up,down,*fused,*joint,lost])
    text=json.dumps(report,indent=2,ensure_ascii=False)
    if args.output:args.output.write_text(text+'\n',encoding='utf-8')
    print(text)


if __name__=='__main__':main()
