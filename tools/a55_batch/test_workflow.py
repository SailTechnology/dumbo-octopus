"""Synthetic end-to-end force/clock tests over logs emitted by production C host test."""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np
from batch import read, save, csv_write, bundle, synthetic_release, compile_condition, conditions, verify_plan, PLAN
from analysis import format_template, analyze_batch, fit_clock, integrate

def test(root):
    root=Path(root);m,r=bundle(root);board=read(root/'collected/board.json')
    p=read(PLAN);verify_plan(p)
    assert set(x['recipe']['law']['frequency_Hz'] for x in p['conditions'])=={.75,1,1.25,1.5}
    assert p['sequence'][81]['condition_id']=='C001'
    slope=1.00012;offset=103.4567
    # 100Hz original force clock. Known DC load, oscillation and slow zero drift.
    b0=board['armed_us']/1e6;b1=board['group_records'][-1][5]/1e6+10
    ts=np.arange((b0-offset)/slope,(b1-offset)/slope,.01);bt=ts*slope+offset
    zero=.7+bt*.0002;fx=zero.copy();fy=zero*.2;fz=zero*.4
    expected={}
    for g,row in zip(m['groups'],board['group_records']):
        a,z=row[4]/1e6,row[5]/1e6;mask=(bt>=a)&(bt<=z)
        net=0. if g['condition_id']=='Z000' else 10+g['condition']*.1
        if net:fx[mask]+=net+30*np.sin(2*np.pi*g['frequency_hz']*(bt[mask]-a))
        expected[g['index']+1]=net
    marker=np.zeros(len(ts));marks=np.asarray(board['marker_us'])/1e6
    for mark in marks:marker[(bt>=mark)&(bt<mark+.4)]=1
    force=root/'synthetic_force.csv';fmt_file=root/'synthetic_format.json';anchors=root/'synthetic_anchors.csv'
    csv_write(force,['Time','Fx','Fy','Fz','Marker'],((float(t),float(x/1000),float(y/1000),float(z/1000),float(mark)) for t,x,y,z,mark in zip(ts,fx,fy,fz,marker)))
    fmt=format_template();fmt.update(verified=True,marker='Marker',threshold=.5,note='synthetic only');fmt['sync']={'mode':'markers'};save(fmt_file,fmt)
    csv_write(anchors,['marker_id','force_clock_s','source'],((i,float((t-offset)/slope),'synthetic_same_force_clock') for i,t in enumerate(marks)))
    summary=analyze_batch(root,force,fmt_file,anchors);result=read(root/'analysis/results.json')
    assert len(result['rows'])==83
    assert abs(result['clock']['ppm']-120)<.0001
    assert max(abs(row['Fx_mN']-expected[row['group']]) for row in result['rows'])<.04
    if m['dt_ms']==5:  # Host harness injects one interval overrun into group 2.
        late=result['rows'][1];assert late['pwm_overdue_frames']>0
        assert late['issues']==['pwm_frame_interval_overrun'] and late['Jpos_mNs'] is None
    assert all(row['qualified'] for i,row in enumerate(result['rows']) if m['dt_ms']!=5 or i!=1)
    unaffected=next(row for row in result['rows'][1:] if row['qualified'])
    assert unaffected['Jpos_mNs']>0 and unaffected['Jneg_mNs']<0
    assert result['rows'][81]['condition']=='C001'
    # Parse sampled marker edges as used when a manufacturer file includes a marker channel.
    from measure import parse_force
    _,_,edges=parse_force(force,fmt,None);clock=fit_clock(marks,edges,fmt['quality'])
    assert len(edges)==85 and clock['max_residual_s']<.011
    # Incorrect/missing clock evidence must not silently become phase-aligned output.
    for source in (np.asarray(edges)+np.sin(np.arange(85))*.2,np.asarray(edges[:-1])):
        try:fit_clock(marks,source,fmt['quality'])
        except (ValueError,AssertionError):pass
        else:raise AssertionError('bad clock accepted')
    pos,neg=integrate(np.array([0.,1.]),np.array([-2.,2.]));assert abs(pos-.5)<1e-12 and abs(neg+.5)<1e-12
    invalid=synthetic_release();invalid['calibration']['A1']['q_geometry_deg']=[-10,0,10]
    try:compile_condition(conditions(p)['C001'],invalid,invalid['config'])
    except ValueError:pass
    else:raise AssertionError('calibration extrapolation accepted')
    from batch import upload
    try:upload(root,'http://127.0.0.1:1')
    except ValueError as e:assert '合成' in str(e)
    else:raise AssertionError('synthetic upload accepted')
    save(root/'workflow_test_result.json',dict(passed=True,physical_experiment=False,groups=83,
        exact_clock_ppm=result['clock']['ppm'],sampled_clock_max_residual_s=clock['max_residual_s'],
        max_mean_error_mN=max(abs(row['Fx_mN']-expected[row['group']]) for row in result['rows']),
        checks=['all 83 force means','85 optical edges','120ppm correction','DC preserved','zero crossings',
                'bad/missing clock refused','calibration extrapolation refused','synthetic network refused']))
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();print(json.dumps(test(a.root),ensure_ascii=False,indent=2))
