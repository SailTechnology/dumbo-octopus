"""Start once, then read an immutable board recording after reconnection."""
import base64
import collections
import json
import math
from pathlib import Path
import struct
import threading
import time
import uuid

from optical_codes import decode
from pool_test import LAMP_IDS, PROFILE_ID

ENDPOINT='/api/pool-sample'
IMU=struct.Struct('<3Q2I16f')
EYE=struct.Struct('<4Q4iIB4B7x')
KEY=('device_id','boot_id','session_id')
RECEIPT=('beacon_device_id','beacon_command_id','beacon_phase_start_us')
LIVE=('countdown','starting','recording')
FROZEN=('complete','cancelled','failed')


def _dump(stream, kind, data, t):
    # No live host arrival times were observed during disconnected capture.
    stream.write(json.dumps(dict(type=kind,data=data,host_monotonic_s=t),
                            ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')


def export_session(meta,get_page,directory,progress=lambda n,total:None):
    """Accept only matching frozen pages. Publish joint.jsonl only after verification."""
    path=Path(directory); path.mkdir(parents=True,exist_ok=False)
    partial=path/'joint.partial.jsonl'; dest=path/'joint.jsonl'
    device,boot,sid=meta['device_id'],meta['boot_id'],meta['session_id']
    epoch=f"{boot}:{meta['clock_epoch']}:{meta['calibration_revision']}"
    imu_count=meta['imu_count']; eye_counts=[meta['eye0_count'],meta['eye1_count']]
    complete=meta['state']=='complete'
    if meta['state'] not in ('complete','failed','cancelled') or (complete and not all([imu_count,*eye_counts])):
        raise ValueError('板载记录尚未冻结或来源不完整')
    f=meta['frequencies_hz']
    if len(f)!=6 or len(set(f))!=6 or any(not math.isfinite(v) or not 1<=v<=100 for v in f):
        raise ValueError('冻结的六灯载频表无效')
    total=imu_count+sum(eye_counts); first=meta['begin_us']; end=meta['end_us']
    done=0; observed=[0,0]; valid_windows=[0,0]
    tails=[first,first,first]; counters=[None,None]
    seen=[dict.fromkeys(LAMP_IDS,0) for _ in range(2)]
    rejected=[collections.Counter(),collections.Counter()]
    with partial.open('x',encoding='utf-8',newline='\n') as stream:
        _dump(stream,'header',{'schema_version':2,'device_id':device,'config':None,'config_hash':None,
              'source':'onboard_pool_sample_v1','capture_state':meta['state'],'session_id':sid,'frequencies_hz':f,
              'host_timing':'offline_export_board_time_not_network_arrival','z_reference':'pool_floor_z_up',
              'begin_us':first,'end_us':end,'reason':meta['reason'],'lamp_ids':LAMP_IDS,
              'beacon_gpio_receipt':{k:meta[k] for k in RECEIPT} if all(k in meta for k in RECEIPT) else None},first/1e6)
        _dump(stream,'eye_metadata',{'board_boot_id':boot,'boot_id':meta['eye_boot_id'],'eyes':meta['eyes']},first/1e6)
        for part,layout,limit in [('imu',IMU,imu_count),('eye',EYE,sum(eye_counts))]:
            offset=0; prev=None; buf=collections.deque(); next_decode=first+750000
            while offset<limit:
                page=get_page(part,offset)
                if ([page.get(k) for k in ('device_id','boot_id','session_id','part','offset')]!=[device,boot,sid,part,offset]
                        or type(page.get('count')) is not int or not 1<=page['count']<=min(128,limit-offset)):
                    raise ValueError('板载数据分页身份、位置或长度变化')
                raw=base64.b64decode(page['data'],validate=True)
                if len(raw)!=layout.size*page['count']:raise ValueError('板载二进制数据长度不符')
                batch=[]
                for row in layout.iter_unpack(raw):
                    if part=='imu':
                        seq,t,sensor,dt,flags=row[:5]; v=row[5:]
                        if not (first<=t<end and flags&1 and not flags&2 and dt>0 and all(map(math.isfinite,v))
                                and 0<=t-tails[0]<=20000
                                and (prev is None or (seq==prev[0]+1 and 0<t-prev[1]<=20000 and sensor==prev[2]+dt))):
                            raise ValueError('IMU 记录时基、连续性或数值不符')
                        tails[0]=t
                        batch.append(dict(sequence=seq,epoch=epoch,time_s=t/1e6,board_time_us=t,sensor_time_us=sensor,
                            dt_us=dt,valid=True,saturated=False,timebase_ready=True,flags=flags,accel_mps2=v[:3],
                            gyro_rps=v[3:6],raw_accel_mps2=v[6:9],raw_gyro_rps=v[9:12],attitude_quaternion=v[12:]))
                        prev=(seq,t,sensor)
                    else:
                        times=row[:4]; seq,e=row[8:10]
                        counts=row[10:14]
                        if not(first<=times[0]<times[1]<times[2]<times[3]<end and e in (0,1) and
                               0<times[3]-tails[e+1]<=150000 and all((b-a)%256==1 for a,b in zip(counts,counts[1:])) and
                               (counters[e] is None or (counts[0]-counters[e])%256==1) and
                               (prev is None or seq==prev+1)):raise ValueError('双眼 ADC 时间或序号不符')
                        tails[e+1]=times[3];counters[e]=counts[-1]
                        prev=seq; observed[e]+=1
                        frame=dict(eye=e,seq=seq,board_boot_id=boot,boot_id=meta['eye_boot_id'],raw=row[4:8],
                                   counter_ch=row[10:14],read_us_ch=times,t_us=times[3])
                        _dump(stream,'eye_frame',frame,times[3]/1e6);buf.append(frame)
                        while buf and buf[0]['read_us_ch'][-1]<times[3]-850000:buf.popleft()
                        if times[3]>=next_decode:
                            for index in (0,1):
                                decoded=decode(buf,index,.75,frequencies=f)
                                valid_windows[index]+=bool(decoded['valid'])
                                if decoded['valid']:
                                    for item in decoded['ids']:
                                        if item['present']:seen[index][LAMP_IDS[item['id']-1]]+=1
                                else:rejected[index][decoded['reason']]+=1
                                _dump(stream,'optical_decode',dict(eye_id=index,board_boot_id=boot,decoded=decoded),times[3]/1e6)
                            next_decode=times[3]+800000
                if batch:_dump(stream,'imu_samples',batch,batch[-1]['time_s'])
                offset+=page['count'];done+=page['count'];progress(done,total)
        if observed!=eye_counts:raise ValueError('双眼实际帧数与冻结清单不符')
        if complete and any(end-t>gap for t,gap in zip(tails,[20000,150000,150000])):
            raise ValueError('三路记录未覆盖冻结窗口末端')
        _dump(stream,'footer',{'capture_state':meta['state'],'imu_count':imu_count,'eye_counts':observed,
                               'valid_decode_windows':valid_windows,'detected_windows_by_lamp':seen,
                               'invalid_windows':rejected,'complete':complete},end/1e6)
    # Incomplete evidence is useful for diagnosis but is not a calibration run.
    if not complete:dest=path/'incomplete.jsonl'
    partial.rename(dest)
    return str(dest),dict(valid_windows=valid_windows,detected_windows_by_lamp=seen,invalid_windows=rejected)


class BoardSampler:
    def __init__(self,app):
        self.app=app;self.lock=threading.Lock();self.job={'state':'idle'}
    def read(self,url,device):
        s=self.app.transport(url,ENDPOINT)
        if s.get('protocol')!='pool_sample_v1' or s.get('device_id')!=device:
            raise RuntimeError('主板采样协议或设备身份不匹配')
        return s
    def snapshot(self):
        a=self.app
        with self.lock: job=dict(self.job)
        b=a.beacon.snapshot()
        r8=dict(device_id=b['target'].get('device_id'),connected=b['connected'],error=b['error'],
                readback={k:b['status'].get(k) for k in ('mode','running','timing_fault','last_stop','applied_command_id','lease_remaining_ms','identify_remaining_ms')},
                channels=[{k:c.get(k) for k in ('channel','frequency_hz','enabled')} for c in b['status'].get('channels',[])])
        local=dict(job=job,beacon=r8)
        if a.source!='live' or (a.board or {}).get('pool_sample_protocol')!='pool_sample_v1':
            return dict(available=False,reason='未连接支持板载采样的固件',**local)
        try: return dict(available=True,**local,**self.read(a.server.monitor.url,a.device_id))
        except Exception as e:return dict(available=False,reason='无法回读主板：'+str(e),**local)

    def _lamps(self):
        a=self.app;station=a.server.station
        a.busy();station.busy()
        with station.lock:
            if station.capture.get('state')=='running':raise RuntimeError('请先结束标定采点')
            lights=[x for x in station.draft['beacons'] if x['enabled']]
            if ((station.draft.get('pool') or {}).get('id')!=PROFILE_ID or
                station.draft['decoder']['source']!='configured_beacons' or
                [(x['channel'],x['id']) for x in lights]!=[(i,'beacon'+str(i)) for i in LAMP_IDS] or
                len({x['frequency_hz'] for x in lights})!=6):
                raise RuntimeError('请载入 123 / 567 两长边布置，给六路设置不同载频')
            return a.beacon.plan()

    def _start(self,url,s,key,body,epoch):
        a=self.app
        if s['state']!='idle':raise RuntimeError('主板非待机；上一轮数据不会被覆盖')
        if s.get('beacon_receipt_version')!=1 or (s.get('delay_ms'),s.get('duration_ms'))!=(30000,60000):
            raise RuntimeError('主板不支持本轮六灯回执或 30＋60 秒时序')
        expected={**key,'session_id':key['session_id']+1}
        span=s['delay_ms']+s['duration_ms']
        receipt,fs,deadline=a.beacon.start_pool_encoding(body.get('beacon_device_id'),self._lamps(),span+15000,span+7000,epoch,expected)
        payload={**key,**receipt,'action':'start','frequencies_hz':fs}
        def matches(r):
            return (all(r.get(k)==v for k,v in {**expected,**receipt}.items()) and
                    r.get('frequencies_hz')==fs and r.get('state') in LIVE+FROZEN)
        if epoch!=a.server.stop_epoch or (deadline-time.monotonic())*1000<span+6500:
            stop=a.beacon.finish_sample(receipt)
            raise RuntimeError('启动被停止请求或通信延时取消；未启动主板；'+stop)
        try:
            r=a.transport(url,ENDPOINT,payload)
            if not matches(r):raise RuntimeError('主板回执不匹配')
        except Exception as exc:
            # A lost reply does not imply a lost start. Read once, never re-arm.
            try: r=self.read(url,key['device_id'])
            except Exception: r={}
            if not matches(r):
                if all(r.get(k)==v for k,v in key.items()) and r.get('state')=='idle':
                    stop=a.beacon.finish_sample(receipt)
                    raise RuntimeError(f'主板未启动：{exc}；{stop}') from exc
                raise RuntimeError(f'主板启动状态不明：{exc}；不重发、不截断可能正在采样的有限灯光租约，请重连回读') from exc
        if epoch!=a.server.stop_epoch and r['state'] in LIVE:
            self._cancel(expected)
            raise RuntimeError('已按较新的停止请求取消本轮')
        a.workspace.event('六灯与板载采样已联动',detail=f'R8 {receipt["beacon_command_id"]} · 主板会话 {r["session_id"]} · 不续租')
        return r

    def _cancel(self,key):
        a=self.app
        bound=a.beacon.sample_run
        receipt=bound if all(bound.get(k)==v for k,v in key.items()) else None
        failures=[];r=None
        try:
            url=a.require_live();s=self.read(url,key['device_id'])
            if any(s.get(k)!=v for k,v in key.items()):raise RuntimeError('主板会话已改变')
            if all(k in s for k in RECEIPT):receipt={k:s[k] for k in RECEIPT}
            if s['state'] not in LIVE:raise RuntimeError('没有正在采样的会话')
            r=a.transport(url,ENDPOINT,{**key,'action':'cancel'})
            if r.get('state')!='cancelled' or any(r.get(k)!=v for k,v in key.items()):
                raise RuntimeError('未回读到本轮已取消')
        except Exception as e:failures.append('主板取消未确认：'+str(e))
        if receipt:
            try:message=a.beacon.finish_sample(receipt)
            except Exception as e:failures.append('信标关闭未确认：'+str(e))
            else:
                if failures:failures.append(message)
        if failures:raise RuntimeError('；'.join(failures))
        return r

    def command(self,body,epoch=None):
        action=body.get('action')
        if action in ('identify','probe') and (self.app.source=='replay' or
                (self.app.source!='live' and not self.app.beacon.control_enabled)):
            raise RuntimeError('回放中不发灯光命令；独立调灯请先连接实际 R8')
        if action=='probe':
            a=self.app
            receipt,fs,_=a.beacon.start_pool_encoding(body.get('beacon_device_id'),self._lamps(),10000,1000,
                                                      a.server.stop_epoch if epoch is None else epoch)
            return dict(receipt=receipt,frequencies_hz=fs,lease_ms=10000)
        if action in ('identify','off'):
            a=self.app;b=a.beacon;b.sync_target();target=dict(b.target)
            if not target.get('device_id') or target['device_id']!=body.get('beacon_device_id') or target['device_id']==a.device_id:
                raise RuntimeError('信标身份改变，请重新连接')
            if action=='off':
                b.continuous=False
                r=b.post({'action':'off'},target=target)
                if r.get('active') is not False:raise RuntimeError('信标关闭未确认')
                return r
            station=a.server.station;station.busy()
            ch=body.get('channel')
            if type(ch) is not int or ch not in LAMP_IDS:raise ValueError('只能辨认两条长边的六灯')
            cap=b.verify(target)
            if station.capture.get('state')=='running' or cap.get('active') is not False or b.continuous:
                raise RuntimeError('请先结束当前采点、编码或辨认')
            r=b.post({'action':'identify','channel':ch,'lease_ms':5000},epoch,target=target,
                     require=lambda c:c.get('active') is False and c.get('applied_command_id')==cap['applied_command_id'])
            if r.get('mode')!='identify' or [c['channel'] for c in r.get('channels',[]) if c.get('enabled')]!=[ch]:
                raise RuntimeError('单灯辨认未回读到指定通道，不自动重发')
            return r
        if action=='cancel':
            key={k:body[k] for k in KEY}
            if not key['device_id'] or any(type(key[k]) is not int for k in KEY[1:]):
                raise ValueError('缺少待取消的主板会话')
            return self._cancel(key)
        a=self.app;url=a.require_live(); device=a.device_id
        s=self.read(url,device); key={k:s[k] for k in KEY}
        if any(body.get(k)!=val for k,val in key.items()):raise RuntimeError('主板或采样会话已改变，请刷新后重试')
        with self.lock:
            if self.job['state']=='running':raise RuntimeError('正在取回记录')
        if action=='export':
            if s['state'] not in FROZEN:raise RuntimeError('采样尚未结束')
            with self.lock:
                self.job=dict(state='running',progress=0,**key)
            threading.Thread(target=self._export,args=(url,s,key),name='pool-sample-export',daemon=True).start()
            return {'accepted':True}
        if action=='start':
            return self._start(url,s,key,body,a.server.stop_epoch if epoch is None else epoch)
        if action!='release':raise ValueError('未知板载采样命令')
        if s['state'] not in FROZEN or body.get('confirm_release') is not True:
            raise ValueError('只能明确确认后释放已结束的板上记录')
        r=a.transport(url,ENDPOINT,{**key,'action':action})
        if r.get('state')!='idle' or any(r.get(k)!=v for k,v in key.items()):
            raise RuntimeError('受理回读不匹配，不自动重发')
        return r
    def _export(self,url,s,key):
        def get(part,offset):
            if self.app.source!='live' or self.app.device_id!=key['device_id'] or self.app.server.monitor.url!=url:
                raise RuntimeError('主板连接已切换；板上记录未释放')
            return self.app.transport(url,f"{ENDPOINT}?part={part}&offset={offset}&boot_id={key['boot_id']}&session_id={key['session_id']}")
        def progress(n,t):
            with self.lock:self.job['progress']=int(n*100/max(t,1))
        path=self.app.workspace.store.root/'pool_samples'/(time.strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8])
        try:
            file,stats=export_session(s,get,path,progress)
            result=dict(state='done',file=file,**stats,**key)
        except Exception as e:result=dict(state='error',reason=str(e),**key)
        with self.lock:self.job=result
