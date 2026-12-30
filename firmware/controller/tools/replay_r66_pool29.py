"""Compare replay_r66_pool29 executables on Dec 29 CSV exports, not a plant simulation."""
import argparse
import csv
from pathlib import Path
from statistics import median
import subprocess

# D2 starts with an already closed wrist. C3 uses a different direction.
ASSIST = ('C1', 'C2')
GRASP = ('D1', 'D3', 'D4', 'D5', 'D6')


def select(name, rows):
    if any(int(b['seq']) != int(a['seq'])+1 or
           not 0 < int(b['uptime_ms'])-int(a['uptime_ms']) <= 50
           for a, b in zip(rows, rows[1:])):
        raise ValueError(f'{name}: discontinuous log')
    first = next(i for i, row in enumerate(rows) if int(row['S2_us']) > 500)
    if name in ASSIST:
        return float(rows[first]['t_s']), [r for r in rows if float(r['t_s']) < 36]
    # The frame before the first nonzero travel contains the contact depth.
    close = first-1
    if close < 1 or rows[close]['depth_target_m'] == rows[close-1]['depth_target_m']:
        raise ValueError(f'{name}: missing closure event')
    lift = next(float(r['t_s']) for r in rows[first:] if abs(float(r['depth_target_m'])-.2)<.001)
    return lift, [r for r in rows[close:] if float(r['t_s']) < lift+3]


def replay(exe, name, rows):
    packet = []
    prev = rows[0]['depth_rejections']
    # Round absolute times to 200 Hz to avoid accumulating timestamp jitter.
    stamps = [int(row['uptime_ms'])-int(rows[0]['uptime_ms']) for row in rows]
    ticks = [(stamp+2)//5 for stamp in stamps]
    ticks.append(ticks[-1]+4)
    for i, row in enumerate(rows):
        fields = [row[k] for k in ('depth_m','depth_rate_mps','yaw_channel_command',
                                    'depth_integral_force_n','depth_target_m','depth_sample_age_ms')]
        fields.extend((str(int(row['depth_rejections'] != prev)), str(stamps[i]),
                       str(ticks[i+1]-ticks[i])))
        packet.append(' '.join(fields))
        prev = row['depth_rejections']
    data = subprocess.run([exe, name],input='\n'.join(packet)+'\n',text=True,
                          check=True,capture_output=True).stdout
    return [tuple(map(float, line.split())) for line in data.splitlines()]


def summarize(name, source, rows, values, start, check=False):
    frames = list(zip(rows, values, strict=True))
    if name in ASSIST:
        peak = min((p for p in frames if start <= float(p[0]['t_s']) < start+1),
                   key=lambda p: float(p[0]['depth_rate_mps']))
        for end in (start+16,36):
            crop = [v for r,v in frames if start <= float(r['t_s']) < end]
            durations = [min(end,float(b['t_s']))-float(a['t_s'])
                         for a,b in zip(rows,rows[1:]) if start <= float(a['t_s']) < end]
            if len(durations)<len(crop):
                durations.append(end-float(rows[-1]['t_s']))
            active = [p[0]>500 for p in crop]
            count = sum(b and not a for a,b in zip([False]+active,active))
            engaged = sum(dt for dt,on in zip(durations,active,strict=True) if on)
            reverse = sum(dt for dt,x in zip(durations,crop,strict=True) if x[2]<0)
            print(f'{name} {source} to {end:.1f}s: pulls={count} '
                  f'active={engaged/(end-start):.1%} negative_A={reverse:.2f}s '
                  f'first_peak_request={peak[1][1]*1000:.1f}mN')
            if check and (reverse or min(x[1] for x in crop)<0 or
                          not 0<count<(8 if end<36 else 13) or peak[1][1]>.071):
                raise ValueError(f'{name}: unexpected impulse response')
    else:
        closing = [v[1] for r,v in frames if float(r['t_s']) < start-.05]
        window = [v for r,v in frames if .6999 <= float(r['t_s'])-start < 2.8999]
        _,_,a,d,fz,mz = zip(*window)
        print(f'{name} {source} close_min={min(closing)*1000:.1f}mN '
              f'A={median(a):.2f} D={median(map(abs,d)):.2f} '
              f'Fz={1000*median(fz):.2f}mN Mz={1000*median(map(abs,mz)):.3f}mNm')
        if check and (min(closing)<0 or median(fz)<.24 or any(abs(x[2])+abs(x[3])>42 for x in values)):
            raise ValueError(f'{name}: unexpected lift or sweep')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('data',type=Path)
    p.add_argument('executables',nargs='+',type=Path)
    p.add_argument('--check',action='store_true',help='check the final candidate only')
    args = p.parse_args()
    for name in (*ASSIST,*GRASP):
        with (args.data / (name+'.csv')).open(encoding='utf-8-sig',newline='') as f:
            start,rows = select(name,list(csv.DictReader(f)))
        keys = ('S2_us','Fz_request_N','A_deg','D_deg','Fz_model_N','Mz_model_Nm')
        summarize(name,'log',rows,[tuple(float(r[k]) for k in keys) for r in rows],start)
        for i,exe in enumerate(args.executables):
            summarize(name,exe.stem,rows,replay(exe.resolve(),name,rows),start,
                      check=args.check and i==len(args.executables)-1)


if __name__ == '__main__':
    main()
