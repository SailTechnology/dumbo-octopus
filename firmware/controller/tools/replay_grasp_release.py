"""Offline, same logged requests, not a simulation of the vehicle under a new policy."""
import argparse
import json
from pathlib import Path
from statistics import mean
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
POOL = ROOT.parents[1] / 'docs/experiments/pool-20261231'
PROBE = r"""
#include <stdio.h>
#include "r66_water.h"
int main(void) {
    float x,z,m;
    while(scanf("%f%f%f",&x,&z,&m)==3){
        for(int wide=0;wide<=1;wide++)for(int k=0;k<=2;k++){
            c4_goal_t v;
            float f[3],beta=.5f*k;
            if(wide){
                if(!c5_inverse(x,z,m,beta,&v.q) || !c5_forward(&v.q,f))return 1;
            }else if(!c4_allocate(x,z,m,0,beta,&v) || !c4_forward(&v.q,false,f))return 1;
            printf("%.5f %.4f %.4f %.3f %.4f\n",v.q.f,v.q.a,v.q.b,f[1],f[2]);
        }
    }
    return 0;
}
"""


def evaluate(cc, requests):
    with tempfile.TemporaryDirectory() as build:
        exe = str(Path(build) / 'evaluate.exe')
        subprocess.run([cc, '-std=c11', '-O2', '-I', str(ROOT / 'include'), '-x', 'c', '-',
                        '-lm', '-o', exe], input=PROBE, text=True, check=True)
        lines = ''.join(f'{x:.5f} {z:.5f} {m:.5f}\n' for x, z, m in requests)
        results = subprocess.check_output([exe], input=lines, text=True).splitlines()
    assert len(results) == 6 * len(requests)
    return [list(map(float, line.split())) for line in results]


def scalar(x):
    return x[0] if isinstance(x, list) else x


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', default='cc')
    args = parser.parse_args()
    with zipfile.ZipFile(POOL / 'records/1.9.6-2866266831-S3-best.zip') as package:
        rows = [json.loads(line) for line in package.open('S3.jsonl')]
    samples = [r for r in rows if r['type'] == 'sample']
    assert [r['seq'] for r in samples] == list(range(6852, 10749))
    t = lambda r: (r['uptime_ms'] - 814666) / 1000
    print('seconds n depth_cm rate_cm_s Hz Roll Flap request_mN proxy_mN trim_mN yaw_mNm fin_A')
    for lo, hi in [(34,39.08),(39.08,40.28),(40.28,43),(43,49),(49,52),(53.5,78)]:
        s = [r for r in samples if lo <= t(r) < hi]
        data = [(100*scalar(r['depth_m']), 100*scalar(r['depth_rate_mps']), r['frequency_hz'],
                 r['gait_parameters'][8],r['gait_parameters'][10], 1000*r['target_wrench'][2],
                 1000*r['predicted_wrench'][2], 1000*scalar(r['depth_integral_force_n']),
                 1000*r['target_wrench'][3], sum(r['current_a'])-r['current_a'][2]) for r in s]
        print(lo, hi, len(s), *(round(mean(col),3) for col in zip(*data)))

    s = [r for r in samples if 43 <= t(r) < 49]
    assert all(r['pwm_us'][2] == 500 for r in s)
    requests = [[1000*r['target_wrench'][i] for i in (4,2,3)] for r in s]
    print('43-49s, target gait means: model beta Hz Roll Flap proxy_mN proxy_mNm')
    data = evaluate(args.cc, requests)
    for i in range(6):
        print(('C4','W480')[i//3],50*(i%3),*(round(mean(c),3) for c in zip(*data[i::6])))
    levels = [0,10,30,50,70,100,150,200,250,320]
    values = evaluate(args.cc, [(0,z,0) for z in levels])
    print('pure lift mN: C4 and W480, beta 50%, each Hz Roll Flap proxy_mN')
    for i,z in enumerate(levels):
        print(z,*values[6*i+1][:4],*values[6*i+4][:4])


if __name__ == '__main__':
    main()
