"""Checks the ordinary CSV path and one-shot POST behavior, without a device."""
import argparse, copy, shutil
from pathlib import Path
from batch import read,save,bundle,api_packet
from analysis import analyze_batch

def test(source,out):
    out.mkdir(parents=True,exist_ok=False)
    for name in ('manifest.json','release.json','plan.json','wave.u16le'):shutil.copy2(source/name,out/name)
    if (source/'side_view.json').is_file():shutil.copy2(source/'side_view.json',out/'side_view.json')
    shutil.copytree(source/'collected',out/'collected')
    board=read(out/'collected/board.json');fmt=read(source/'synthetic_format.json')
    fmt['sync']=dict(mode='coarse',anchor_group=2,anchor_start_force_s=(board['group_records'][1][4]/1e6-103.4567)/1.00012,uncertainty_s=.5)
    save(out/'coarse_format.json',fmt)
    result=analyze_batch(out,source/'synthetic_force.csv',out/'coarse_format.json')
    rows=read(out/'analysis/results.json')['rows']
    assert result['qualified']==0 and len(rows)==83
    assert all('coarse_time_alignment' in r['issues'] and r['Jpos_mNs'] is None and r['Jneg_mNs'] is None for r in rows)
    class LostAck:
        count=0
        def request(self,path,p=None):
            if p is None:return dict(protocol='fin_batch_v1',device_id='SIM',boot_id=17,control_revision=9)
            self.count+=1;raise TimeoutError('synthetic ARM ACK lost')
    transport=LostAck()
    try:api_packet(transport,dict(device_id='SIM',run_id='0'*32),'arm')
    except TimeoutError:pass
    else:raise AssertionError('lost ACK swallowed')
    assert transport.count==1
    save(out/'test_result.json',dict(passed=True,physical_experiment=False,groups=83,
        coarse_alignment='all provisional, no per-stroke impulse',lost_arm_ack_posts=1))
    print('PASS: ordinary manufacturer CSV coarse alignment, all 83 provisional labels, no invented phase/impulse, lost ARM acknowledgement submitted exactly once')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',required=True,type=Path);p.add_argument('--out',required=True,type=Path);a=p.parse_args();test(a.source,a.out)
