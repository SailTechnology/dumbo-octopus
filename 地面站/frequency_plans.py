"""Manual optical carriers and advisory sampling diagnostics; no preset whitelist."""
import copy
import math
import statistics
import time

# Kept as an empty compatibility field for older API readers; there are no presets.
PLANS = {}


def infer_plan(rows, decoder=None):
    active = [row for row in rows if row.get('enabled') is True]
    frequencies = [row.get('frequency_hz') for row in active]
    if any(type(f) not in (int,float) or not math.isfinite(f) or not 1 <= f <= 100 for f in frequencies):
        raise ValueError('当前信标接口支持 1～100 Hz，按通道填写频率')
    decoder = decoder or {}
    return {'id':'manual','label':'逐路手动设置','frequencies_hz':list(dict.fromkeys(frequencies)),
        'window_s':decoder.get('window_s',.75),'update_interval_ms':decoder.get('update_interval_ms',100),
        'minimum_eye_rate_hz':2*max(frequencies,default=0),
        'duplicate_frequencies_hz':sorted({f for f in frequencies if frequencies.count(f)>1})}


def validate_draft(data):
    decoder=data['decoder']
    for key,low,high in [('window_s',.1,10),('update_interval_ms',50,2000)]:
        value=decoder.get(key)
        if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:
            raise ValueError('解调窗口应为 0.1～10 秒，更新间隔为 50～2000 ms')
    return infer_plan(data['beacons'],decoder)


def validate_decoder(decoder):
    if not isinstance(decoder,dict) or not isinstance(decoder.get('frequencies_hz'),list):
        raise ValueError('融合配置缺少频率列表')
    rows=[{'enabled':True,'frequency_hz':f} for f in decoder['frequencies_hz']]
    return validate_draft({'beacons':rows,'decoder':decoder})


def inspect_sampling(monitor, rows, *, now=None, decoder=None):
    """Cross-channel carrier / PWM harmonics and measured sampling aliases.

    A low-order advisory check does not block lamp control or claim zero
    optical/electrical crosstalk. Existing decoder residual and freshness gates
    continue to reject invalid measured windows.
    """
    plan=infer_plan(rows,decoder);now=time.monotonic() if now is None else now
    with monitor.lock:
        frames=list(monitor.frames)[-2000:]
        last=list(monitor.last_frame_by_eye)
    active=[r for r in rows if r.get('enabled')]
    guard=1/plan['window_s'];rates=[];issues=[]
    if not active:issues.append('全部通道已关闭；接收端暂停解调')
    if plan['duplicate_frequencies_hz']:issues.append('同频灯可以点亮，但接收端不能分别辨认：'+str(plan['duplicate_frequencies_hz']))
    for eye in range(2):
        ticks=[f['t_us'] for f in frames if f.get('eye')==eye][-128:]
        deltas=[(b-a)/1e6 for a,b in zip(ticks,ticks[1:]) if b>a]
        fresh=bool(last[eye] and now-last[eye]<1.5)
        rate=1/statistics.median(deltas) if fresh and len(deltas)>=15 else None
        rates.append({'eye':eye,'rate_hz':rate,'fresh':fresh,'minimum_hz':plan['minimum_eye_rate_hz']})
        if rate is None:continue
        if rate<plan['minimum_eye_rate_hz']:
            issues.append(f'眼板 0x{0x44+eye:02X} 实际 {rate:.1f} Hz，奈奎斯特条件至少需要 {plan["minimum_eye_rate_hz"]} Hz')
        for source in active:
            duty=source.get('duty',.25);fundamental=source['frequency_hz']
            for harmonic in range(2,10):
                relative=abs(math.sin(math.pi*harmonic*duty))/(harmonic*abs(math.sin(math.pi*duty)))
                if relative<.02:continue  # Known PWM zero or negligible term.
                frequency=fundamental*harmonic
                alias=abs((frequency+rate/2)%rate-rate/2)
                for target in active:
                    if target['channel']==source['channel']:continue
                    if abs(frequency-target['frequency_hz'])<guard or abs(alias-target['frequency_hz'])<guard:
                        issues.append(f'眼板 0x{0x44+eye:02X}：H{source["channel"]} 的 {harmonic} 次谐波/混叠接近 H{target["channel"]}，可能发生串扰（仅提示，不阻止控灯）')
    if not any(r['rate_hz'] is not None for r in rates):issues.append('尚无新鲜光学采样，请先连接机器人并取得光学眼数据')
    return {'plan':plan,'eyes':rates,'ready':not issues,'issues':list(dict.fromkeys(issues)),
            'imu_odr_hz':800,'harmonics_checked':9,'separation_guard_hz':guard,
            'note':'检查同频、前九次PWM谐波及其采样混叠；实际串扰仍以原始信号和解调残差为准'}
