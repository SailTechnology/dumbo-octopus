"""Compile the production CPU endpoint and check host interpretation offline."""
import argparse
import copy
import json
from pathlib import Path
import subprocess
from profile_cpu import cpu_window


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    out=args.output.resolve(); sdk=out/'sdk'
    for name in ('esp_err.h','esp_http_server.h','esp_timer.h','freertos/FreeRTOS.h','freertos/task.h'):
        path=sdk/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text('/* host harness */\n')
    results={}
    for enabled in (True,False):
        executable=out/('cpu_enabled' if enabled else 'cpu_disabled')
        flags=[] if enabled else ['-DDISABLE_CPU_STATS']
        subprocess.run([str(args.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror',*flags,
                        '-I',str(sdk),'-I',str(root/'include'),str(root/'tests/test_cpu_load.c'),
                        '-o',str(executable)],check=True)
        run=subprocess.run([str(executable)],capture_output=True,text=True,check=True)
        samples=[json.loads(line) for line in run.stdout.splitlines()]
        if not enabled:
            assert samples==[{'schema':1,'available':False}]*2
            continue
        window=cpu_window(*samples)
        assert [row['busy_pct'] for row in window['cores']]==[30.,95.]
        assert window['tasks'][0]['one_core_pct']==90.
        for key,value in [('board_boot_id',999),('device_id','wrong'),('counter_bits',32),('now_us',1_000_001)]:
            changed=copy.deepcopy(samples[1]);changed[key]=value
            try: cpu_window(samples[0],changed)
            except ValueError: pass
            else: raise AssertionError('accepted invalid CPU window: '+key)
        changed=copy.deepcopy(samples[1]);changed['idle'][0]['runtime_us']=0
        try: cpu_window(samples[0],changed)
        except ValueError: pass
        else: raise AssertionError('counter reset accepted')
        changed=copy.deepcopy(samples[1]);changed['idle'][0]['runtime_us']=3_000_000
        invalid=cpu_window(samples[0],changed)
        assert invalid['cores'][0]['busy_pct'] is None and not invalid['cores'][0]['valid']
        changed=copy.deepcopy(samples[1]);changed['tasks'][0]['task_number']+=100
        assert cpu_window(samples[0],changed)['tasks'][0]['one_core_pct'] is None
        results={'samples':samples,'window':window,'scope':'host model; no measured board CPU utilization'}
    (out/'result.json').write_text(json.dumps(results,indent=2)+'\n')
    print('PASS CPU endpoint -> Python: per-core idle, task identity, boot/reset rejection, disabled stats and slice-boundary handling')


if __name__=='__main__': main()
