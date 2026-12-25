"""Score one stationary shadow trial against an independent pool-bottom ruler."""
import argparse
import json
import math
from pathlib import Path
import statistics


def score(rows,ruler_z_m,settled_after_s=0.):
    if not rows or rows[0].get('kind')!='start' or rows[-1].get('kind')!='end':
        raise ValueError('需要含开始与结束记录的完整试验日志')
    if rows[0].get('delivery')!='shadow' or rows[-1].get('applied')!=0:
        raise ValueError('静态水尺只对固定机身、只读观察的记录有效')
    if not math.isfinite(ruler_z_m) or ruler_z_m<0:
        raise ValueError('水尺数值应为池底至 IMU 参考点的实测高度（米）')
    if not math.isfinite(settled_after_s) or settled_after_s<0:
        raise ValueError('截取起点无效')
    seen=[r for r in rows if r['kind'] in ('rejected','acquiring','decision') and r['elapsed_s']>=settled_after_s]
    good=[r for r in seen if r['kind']!='rejected' and math.isfinite(r['z_m'])]
    errors=[1000*(r['z_m']-ruler_z_m) for r in good]
    stamps=[r['elapsed_s'] for r in seen]
    gaps=[b-a for a,b in zip(stamps,stamps[1:])]
    if any(not math.isfinite(t) for t in stamps) or any(dt<0 for dt in gaps):
        raise ValueError('日志单调时钟无效或倒退')
    def observed_run(predicate):
        # Only count the span between observed bad samples, never a silent interval.
        if not seen:return None
        start=last=None
        longest=0.
        for r in seen:
            t=r['elapsed_s']
            if not predicate(r):
                start=last=None
                continue
            if last is None or t-last>.65:start=t
            longest=max(longest,t-start)
            last=t
        return round(longest,4)
    def p95(values):
        return sorted(values)[math.ceil(.95*len(values))-1] if values else None
    return dict(ruler_z_m=ruler_z_m,valid_rows=len(good),rejected_rows=len(seen)-len(good),
                valid_row_fraction=len(good)/len(seen) if seen else None,
                bias_mm=statistics.fmean(errors) if errors else None,
                rms_mm=math.sqrt(statistics.fmean(x*x for x in errors)) if errors else None,
                max_abs_mm=max(map(abs,errors)) if errors else None,
                optical_age_p95_s=p95([r['optical_age_s'] for r in good]),
                longest_rejection_observed_s=observed_run(lambda r:r['kind']=='rejected'),
                longest_prediction_only_observed_s=observed_run(
                    lambda r:r['kind']=='rejected' and r.get('prediction_only') is True),
                max_status_gap_s=round(max(gaps),4) if gaps else None,
                note='偏差只用过门的静态行；连续时长是观测下界，超过0.65秒的记录间隙不计入。仅惯性预测不等于灯熄灭；光学窗龄不是执行器延迟。')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial',type=Path)
    parser.add_argument('--ruler-z-m',required=True,type=float)
    parser.add_argument('--settled-after-s',default=0.,type=float)
    args=parser.parse_args()
    rows=[json.loads(line) for line in args.trial.read_text(encoding='utf8').splitlines() if line.strip()]
    print(json.dumps(score(rows,args.ruler_z_m,args.settled_after_s),indent=2,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':main()
