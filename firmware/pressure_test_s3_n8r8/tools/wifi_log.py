"""通过原有热点读Zero日志，并采集主机单调时钟对照。不会自动校正板上时钟。"""
import argparse
import ctypes
import json
import platform
import statistics
import time
from pathlib import Path
from urllib.request import Request, urlopen
from urllib.error import URLError
from read_log import analyze, decode

def get_json(url):
    with urlopen(Request(url,headers={'Cache-Control':'no-cache'}),timeout=8) as r:
        return json.load(r)

def control(url,action):
    req=Request(url+'/api/pressure/control',data=action.encode('ascii'),
                headers={'X-Pressure-Control':action},method='POST')
    with urlopen(req,timeout=60) as r: return r.read().decode()

def host_identity():
    info={'host':platform.node(),'platform':platform.system()}
    if platform.system()=='Windows':
        tick=ctypes.windll.kernel32.GetTickCount64
        tick.restype=ctypes.c_uint64
        info['boot_epoch_estimate_s']=time.time()-tick()/1000
    else:
        boot=Path('/proc/sys/kernel/random/boot_id')
        info['os_boot_id']=boot.read_text().strip() if boot.exists() else None
    return info

def anchor(url,count=20):
    readings=[]
    for _ in range(count):
        t1=time.perf_counter_ns(); d=get_json(url+'/api/pressure/clock'); t4=time.perf_counter_ns()
        if d['tx_us']<d['rx_us']: raise ValueError('device timestamps reversed')
        readings.append({'host_mid_ns':(t1+t4)//2,'host_rtt_ns':t4-t1,
                         'device_mid_us':(d['rx_us']+d['tx_us'])/2,**d})
        time.sleep(.05)
    if len({(d['mac'],d['boot_id']) for d in readings})!=1:
        raise ValueError('device changed/rebooted while sampling')
    return {'schema':1,'host_identity':host_identity(),'host_utc_ns':time.time_ns(),
            'selected':min(readings,key=lambda r:r['host_rtt_ns']), 'readings':readings,
            'meaning':'PC monotonic reference, not traceable absolute time; no clock correction applied'}

def compare_anchors(a,b):
    x,y=a['selected'],b['selected']; ha,hb=a['host_identity'],b['host_identity']
    if (x['mac'],x['boot_id'])!=(y['mac'],y['boot_id']):
        raise ValueError('不是同一块板的连续启动区间，不能计算全程晶振累计偏差')
    if ha['host']!=hb['host'] or ha['platform']!=hb['platform']:
        raise ValueError('必须使用同一台参考电脑')
    if ha.get('os_boot_id')!=hb.get('os_boot_id'):
        raise ValueError('参考电脑已重启')
    if 'boot_epoch_estimate_s' in ha and abs(ha['boot_epoch_estimate_s']-hb['boot_epoch_estimate_s'])>2:
        raise ValueError('参考电脑可能重启或系统时间明显跳变，请人工核对，不自动判定')
    if ha.get('os_boot_id') is None and 'boot_epoch_estimate_s' not in ha:
        raise ValueError('本平台未取得启动身份，不能自动核实参考时钟连续性')
    host_s=(y['host_mid_ns']-x['host_mid_ns'])/1e9
    device_s=(y['device_mid_us']-x['device_mid_us'])/1e6
    if host_s<=0 or device_s<=0: raise ValueError('时间区间无效')
    # Conservative communication bound: endpoint timestamp may lie anywhere within its RTT.
    bound=(x['host_rtt_ns']+y['host_rtt_ns'])/2e9
    if host_s<=bound: raise ValueError('时间区间比通信不确定度还小')
    return {'host_elapsed_s':host_s,'device_elapsed_s':device_s,
            'device_minus_host_s':device_s-host_s,'relative_ppm':(device_s/host_s-1)*1e6,
            'network_only_interval_ppm':[(device_s/(host_s+bound)-1)*1e6,
                                         (device_s/(host_s-bound)-1)*1e6],
            'network_only_time_bound_s':bound,
            'limitation':'未包含电脑本身的频率误差；只能表示两锚点之间累计偏差，不能排除高压期间漂移后抵消。'}

def ratio_report(binary,t0,t1):
    rows,invalid=decode(binary.read_bytes())
    if invalid: raise ValueError('日志含损坏记录，先检查原始数据')
    rows=[r for r in rows if r['kind']==2 and r['xtal_over_rc_slow'] is not None]
    base=[r for r in rows if t0<=r['uptime_s']<=t1]
    if len(base)<6: raise ValueError('指定常压基线窗口不足6条有效时钟记录')
    if len({r['boot_id'] for r in rows})!=1: raise ValueError('多个启动区间不能混作同一频率基线')
    fields=['xtal_over_rc_slow','xtal_over_rc_fast_div256','rc_fast_over_rc_slow']
    summary={}
    for key in fields:
        med=statistics.median(r[key] for r in base)
        mad=statistics.median(abs(r[key]/med-1)*1e6 for r in base)
        changes=[(r[key]/med-1)*1e6 for r in rows]
        summary[key]={'baseline_median':med,'baseline_mad_ppm':mad,
                      'all_recorded_min_relative_ppm':min(changes),'all_recorded_max_relative_ppm':max(changes)}
    return {'baseline_uptime_s':[t0,t1],'baseline_samples':len(base),'ratios':summary,
            'interpretation':'这是相对频率变化，不是晶振绝对ppm误差。两路RC同向漂移也可能模拟晶振偏移；未自动给出合格阈值。'}

def save_new(path,obj):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x',encoding='utf-8') as f: json.dump(obj,f,ensure_ascii=False,indent=2)
    print(json.dumps(obj,ensure_ascii=False,indent=2))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--url',help='样板本次DHCP地址，例如 http://172.20.10.11')
    sub=p.add_subparsers(dest='action',required=True)
    sub.add_parser('status'); sub.add_parser('stop')
    for name in ('start','prepare'):
        a=sub.add_parser(name); a.add_argument('--erase-logs',action='store_true',required=True)
    a=sub.add_parser('dump'); a.add_argument('--out',type=Path,required=True)
    a.add_argument('--expected-retrieval-power-cycle',action='store_true')
    a=sub.add_parser('anchor'); a.add_argument('--out',type=Path,required=True)
    a=sub.add_parser('compare'); a.add_argument('before',type=Path); a.add_argument('after',type=Path)
    a.add_argument('--out',type=Path,required=True)
    a=sub.add_parser('ratios'); a.add_argument('binary',type=Path)
    a.add_argument('--baseline-start-s',type=float,required=True); a.add_argument('--baseline-end-s',type=float,required=True)
    a.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    if a.action=='compare':
        save_new(a.out,compare_anchors(json.loads(a.before.read_text()),json.loads(a.after.read_text()))); return 0
    if a.action=='ratios': save_new(a.out,ratio_report(a.binary,a.baseline_start_s,a.baseline_end_s)); return 0
    if not a.url: p.error('此操作需要 --url')
    url=a.url.rstrip('/')
    if a.action=='status': print(json.dumps(get_json(url+'/api/pressure/status'),ensure_ascii=False,indent=2))
    elif a.action=='stop': print(control(url,'STOP'))
    elif a.action=='prepare': print(control(url,'ERASE_AND_ARM_NEXT_BOOT'))
    elif a.action=='start':
        old=get_json(url+'/api/pressure/status')['boot_id']
        print(control(url,'ERASE_AND_START_NOW'))
        for _ in range(30):
            time.sleep(1)
            try: s=get_json(url+'/api/pressure/status')
            except (URLError,TimeoutError,OSError): continue
            if s['boot_id']!=old and s['running']:
                print(json.dumps(s)); return 0
        raise RuntimeError('未确认新测试已启动；查询设备状态或热点DHCP地址，不重复擦除')
    elif a.action=='anchor': save_new(a.out,anchor(url))
    elif a.action=='dump':
        print(control(url,'STOP'))
        a.out.mkdir(parents=True,exist_ok=True); dest=a.out/'testlog.bin'
        with urlopen(url+'/api/pressure/log',timeout=15) as r, dest.open('xb') as f:
            expected=int(r.headers['X-Record-Count'])*256; actual=0
            while True:
                block=r.read(4096)
                if not block: break
                f.write(block); actual+=len(block)
        if actual!=expected: raise RuntimeError('导出不完整，保留部分文件；换新目录重新导出')
        return analyze(dest,a.out,a.expected_retrieval_power_cycle)
    return 0

if __name__=='__main__': raise SystemExit(main())
