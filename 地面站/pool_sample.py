"""Start once, then read an immutable board recording after reconnection."""
import base64
import collections
import hashlib
import http.client
import json
import math
import os
from pathlib import Path
import re
import struct
import threading
import time
import uuid

from optical_codes import decode
from pool_test import LAMP_IDS, PROFILE_ID
import movement_logs
from device_transport import DeviceTransport
from pool_download import BINARY_PAGE_MAX

ENDPOINT='/api/pool-sample'
IMU=struct.Struct('<3Q2I16f')
EYE=struct.Struct('<4q4iIB4B7x')
KEY=('device_id','boot_id','session_id')
RECEIPT=('beacon_device_id','beacon_command_id','beacon_phase_start_us')
LIVE=('countdown','starting','recording','diagnostic')
FROZEN=('complete','cancelled','failed')
DEPTH=struct.Struct('<QIiiIII')
PARTS={'imu':('imu.bin',IMU),'eye':('eyes.bin',EYE),'depth':('depth.bin',DEPTH)}


def _binary_page_size(meta):
    size=meta.get('binary_page_max')
    return min(size,BINARY_PAGE_MAX) if meta.get('binary_page_version')==1 and type(size) is int and size>0 else 0


def _dump(stream, kind, data, t):
    # No live host arrival times were observed during disconnected capture.
    stream.write(json.dumps(dict(type=kind,data=data,host_monotonic_s=t),
                            ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')


def _identity(meta):
    key={k:meta[k] for k in KEY}
    if (not isinstance(key['device_id'],str) or not re.fullmatch('[0-9a-f]{12}',key['device_id'])
            or any(type(key[k]) is not int or not 0<key[k]<=0xffffffff for k in KEY[1:])):
        raise ValueError('无效的冻结记录身份')
    return key

def _json_file(path,data):
    tmp=path.with_suffix(path.suffix+'.'+uuid.uuid4().hex+'.tmp')
    with tmp.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.flush();os.fsync(f.fileno())
    tmp.replace(path)

def _json_read(path):
    return json.loads(path.read_text('utf-8'))

def _limits(meta):
    rows=[meta[k] for k in ('imu_count','eye0_count','eye1_count')]
    if any(type(n) is not int or not 0<=n<=131072 for n in rows):raise ValueError('无效的冻结帧数')
    limits={'imu':rows[0],'eye':sum(rows[1:])}
    if meta.get('capture_schema',1)>=2:
        n=meta['depth_count']
        if type(n) is not int or not 0<=n<=131072:raise ValueError('无效的深度帧数')
        limits['depth']=n
    return limits

def _hash_prefix(f,n):
    h=hashlib.sha256()
    while n:
        chunk=f.read(min(n,256*1024))
        if not chunk:raise ValueError('本地原始文件比已确认前缀短')
        h.update(chunk);n-=len(chunk)
    return h

def _fetch_part(meta,part,limit,path,get_page,progress):
    """Resume only a hashed prefix of this session; recompare any uncommitted tail."""
    name,layout=PARTS[part];file=path/name;checkpoint=path/(part+'.checkpoint.json')
    key=_identity(meta);offset=0
    with file.open('r+b' if file.exists() else 'x+b') as f:
        c=_json_read(checkpoint) if checkpoint.exists() else None
        if c:
            if (any(c.get(k)!=v for k,v in key.items()) or c.get('part')!=part or type(c.get('rows')) is not int
                    or not 0<=c['rows']<=limit):raise ValueError('本地分页检查点身份或帧数不符')
            offset=c['rows']
        digest=_hash_prefix(f,offset*layout.size)
        if c and digest.hexdigest()!=c['sha256']:raise ValueError('本地原始前缀校验失败，保留现场')
        def checkpoint_now():
            f.flush();os.fsync(f.fileno())
            _json_file(checkpoint,{**key,'part':part,'rows':offset,'sha256':digest.hexdigest()})
        pages=0
        try:
            progress(offset)
            while offset<limit:
                page=get_page(part,offset)
                binary=isinstance(page.get('data'),bytes)
                max_rows=_binary_page_size(meta) if binary else 128
                if (any(type(page.get(k)) is not int for k in ('boot_id','session_id','offset')) or
                    [page.get(k) for k in (*KEY,'part','offset')]!=[*(key[k] for k in KEY),part,offset]
                    or type(page.get('count')) is not int or not 1<=page['count']<=min(max_rows,limit-offset)):
                    raise ValueError('板载数据分页身份、位置或长度变化')
                raw=page['data'] if binary else base64.b64decode(page['data'],validate=True)
                if len(raw)!=layout.size*page['count']:raise ValueError('板载二进制数据长度不符')
                existing=f.read(len(raw))
                if not raw.startswith(existing):raise ValueError('本地未确认尾部与设备数据不符，未覆盖')
                f.write(raw[len(existing):]);digest.update(raw);offset+=page['count'];pages+=1
                progress(offset)
                if pages%16==0:checkpoint_now()
            if f.read(1):raise ValueError('本地原始文件超过冻结帧数')
        finally:
            checkpoint_now()
    return dict(rows=offset,bytes=offset*layout.size,sha256=digest.hexdigest(),file=name)

def verify_archive(meta,path):
    key=_identity(meta);limits=_limits(meta);m=_json_read(path/'raw_manifest.json')
    if m.get('raw_complete') is not True or any(m.get(k)!=v for k,v in key.items()) or m.get('state')!=meta['state']:
        raise ValueError('本轮原始归档不完整')
    frozen=_json_read(path/'session.json')
    if any(frozen.get(k)!=meta.get(k) for k in (*KEY,'state','reason','begin_us','end_us','imu_count','eye0_count','eye1_count','capture_schema','depth_count','sensor_only','depth_reference','density_kg_m3','surface_pa')):
        raise ValueError('本轮冻结元数据不匹配')
    for part in limits:
        name,layout=PARTS[part]
        info=m['parts'][part];size=limits[part]*layout.size
        with (path/name).open('rb') as f:
            if info['rows']!=limits[part] or os.fstat(f.fileno()).st_size!=size or _hash_prefix(f,size).hexdigest()!=info['sha256']:
                raise ValueError('原始文件大小或 SHA256 不符')

def _blocks(file,layout):
    with file.open('rb') as f:
        while raw:=f.read(128*layout.size):
            yield raw

def _diagnostic(meta,path,why,parts):
    tmp=path/'incomplete.tmp';dest=path/'incomplete.jsonl'
    with tmp.open('w',encoding='utf-8',newline='\n') as out:
        def line(kind,data):out.write(json.dumps(dict(type=kind,data=data),ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')
        line('diagnostic_header',dict(meta=meta,reason=why,parts=parts,calibration_input=False))
        for part,(name,layout) in PARTS.items():
            # Only identity-verified bytes, never a torn or unconfirmed tail.
            remaining=parts.get(part,{}).get('rows',0)
            if not remaining:continue
            with (path/name).open('rb') as f:
                while remaining:
                    raw=f.read(min(128,remaining)*layout.size)
                    if not raw:raise ValueError('本地诊断原始数据缺失')
                    for row in layout.iter_unpack(raw):
                        if part=='eye':line('raw_eye',dict(read_us_ch=row[:4],raw=row[4:8],seq=row[8],eye=row[9],counter_ch=row[10:14]))
                        elif part=='depth':
                            line('raw_depth',dict(board_time_us=row[0],sequence=row[1],pressure_pa=row[2],
                                temperature_centi_c=row[3],d1=row[4],d2=row[5]))
                        else:
                            v=[x if math.isfinite(x) else None for x in row[5:]]
                            line('raw_imu',dict(seq=row[0],board_us=row[1],sensor_us=row[2],dt_us=row[3],flags=row[4],
                                 accel=v[:3],gyro=v[3:6],raw_accel=v[6:9],raw_gyro=v[9:12],q=v[12:]))
                    remaining-=len(raw)//layout.size
        line('diagnostic_footer',dict(complete=False));out.flush();os.fsync(out.fileno())
    tmp.replace(dest);return str(dest)

def export_session(meta,get_page,directory,progress=lambda n,total:None,phase=lambda name:None):
    key=_identity(meta)
    if meta.get('state') not in FROZEN:raise ValueError('板载记录尚未冻结')
    path=Path(directory);path.mkdir(parents=True,exist_ok=True)
    header=path/'session.json'
    if header.exists():
        old=_json_read(header)
        if any(old.get(k)!=meta.get(k) for k in (*KEY,'state','reason','begin_us','end_us','imu_count','eye0_count','eye1_count',
                'capture_schema','depth_count','sensor_only','surface_pa','density_kg_m3','depth_reference','frequencies_hz','eye_boot_id','eyes','clock_epoch','calibration_revision',*RECEIPT)):
            raise ValueError('本地目录已有不同的冻结记录')
    else:_json_file(header,meta)
    limits=_limits(meta);parts={};errors={};total=sum(limits.values());done=0
    phase('download')
    for part in limits:
        name,layout=PARTS[part]
        try:parts[part]=_fetch_part(meta,part,limits[part],path,get_page,lambda n:progress(done+n,total))
        except Exception as exc:
            errors[part]=str(exc);parts[part]=dict(file=name,rows=0,error=str(exc))
            checkpoint=path/(part+'.checkpoint.json')
            if checkpoint.exists():
                # For diagnostics, independently verify the checkpoint before exposing any prefix.
                try:
                    c=_json_read(checkpoint);n=c['rows']
                    if (all(c.get(k)==v for k,v in key.items()) and c.get('part')==part and type(n) is int and 0<=n<=limits[part]):
                        with (path/name).open('rb') as f:
                            if _hash_prefix(f,n*layout.size).hexdigest()==c['sha256']:
                                parts[part].update(rows=n,bytes=n*layout.size,sha256=c['sha256'])
                except (OSError,KeyError,ValueError,TypeError):pass
        done+=parts[part]['rows']
    manifest=dict(**key,state=meta['state'],raw_complete=not errors,parts=parts)
    _json_file(path/'raw_manifest.json',manifest)
    phase('processing')
    if not errors and meta['state']=='complete':
        try:return _verified_jsonl(meta,path)
        except (ValueError,TypeError,KeyError,IndexError,ArithmeticError) as exc:why=str(exc)
    else:why='；'.join(f'{p}: {e}' for p,e in errors.items()) or meta.get('reason',meta['state'])
    dest=_diagnostic(meta,path,why,parts)
    if errors:raise ValueError(f'{why}；已保留 {dest}，未释放板上记录')
    return dest,dict(diagnostic_reason=why)

def _verified_jsonl(meta,path):
    partial=path/'joint.partial.jsonl'; dest=path/'joint.jsonl'
    device,boot,sid=meta['device_id'],meta['boot_id'],meta['session_id']
    epoch=f"{boot}:{meta['clock_epoch']}:{meta['calibration_revision']}"
    imu_count=meta['imu_count']; eye_counts=[meta['eye0_count'],meta['eye1_count']]
    complete=meta['state']=='complete'
    if meta['state'] not in ('complete','failed','cancelled') or (complete and not all([imu_count,*eye_counts])):
        raise ValueError('板载记录尚未冻结或来源不完整')
    f=meta['frequencies_hz']
    sensor_only=meta.get('sensor_only',False)
    if not sensor_only and (len(f)!=6 or len(set(f))!=6 or any(not math.isfinite(v) or not 1<=v<=100 for v in f)):
        raise ValueError('冻结的六灯载频表无效')
    first=meta['begin_us']; end=meta['end_us']
    observed=[0,0]; valid_windows=[0,0]
    limits=_limits(meta)
    with_depth='depth' in limits
    tails=[first,first,first,first]; counters=[None,None]
    intervals=[[[] for _ in range(4)] for _ in range(2)]
    last_times=[None,None];depth_count=0;depth_first=None
    if with_depth:
        surface,rho=meta['surface_pa'],meta['density_kg_m3']
        if not (0<surface and 100<=rho<=3000 and math.isfinite(rho)):
            raise ValueError('板载深度基准无效')
    seen=[dict.fromkeys(LAMP_IDS,0) for _ in range(2)]
    rejected=[collections.Counter(),collections.Counter()]
    with partial.open('w',encoding='utf-8',newline='\n') as stream:
        _dump(stream,'header',{'schema_version':2,'device_id':device,'config':None,'config_hash':None,
              'source':'onboard_pool_sample_v2' if with_depth else 'onboard_pool_sample_v1','capture_state':meta['state'],'session_id':sid,'frequencies_hz':f,
              'host_timing':'offline_export_board_time_not_network_arrival','z_reference':'pool_floor_z_up',
              'begin_us':first,'end_us':end,'reason':meta['reason'],'lamp_ids':LAMP_IDS,
              'sensor_only':sensor_only,'beacon_gpio_receipt':{k:meta[k] for k in RECEIPT} if not sensor_only and all(k in meta for k in RECEIPT) else None},first/1e6)
        _dump(stream,'eye_metadata',{'board_boot_id':boot,'boot_id':meta['eye_boot_id'],'eyes':meta['eyes']},first/1e6)
        if with_depth:
            _dump(stream,'depth_metadata',dict(board_boot_id=boot,target_hz=20,surface_pa=surface,
                  density_kg_m3=rho,reference=meta['depth_reference']),first/1e6)
        for part in limits:
            _,layout=PARTS[part]
            prev=None; buf=collections.deque(); next_decode=first+750000
            for raw in _blocks(path/PARTS[part][0],layout):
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
                    elif part=='depth':
                        t,seq,pa,temp,d1,d2,reserved=row
                        if not (first<=t<end and 0<=t-tails[3]<=85000 and not reserved and
                                0<d1<=0xffffff and 0<d2<=0xffffff and
                                (prev is None or seq==prev+1 and t>tails[3])):
                            raise ValueError('深度序号、采样时间或原始转换值无效')
                        depth_first=t if depth_first is None else depth_first
                        tails[3]=t;prev=seq;depth_count+=1
                        _dump(stream,'depth_sample',dict(board_boot_id=boot,sequence=seq,board_time_us=t,
                              pressure_pa=pa,temperature_centi_c=temp,raw_d1=d1,raw_d2=d2,
                              depth_m=(pa-surface)/(rho*9.80665)),t/1e6)
                    else:
                        times=row[:4]; seq,e=row[8:10]
                        counts=row[10:14]
                        if not(first<=times[0]<times[1]<times[2]<times[3]<end and e in (0,1) and
                               0<times[3]-tails[e+1]<=150000 and all((b-a)%256==1 for a,b in zip(counts,counts[1:])) and
                               (counters[e] is None or (counts[0]-counters[e])%256==1) and
                               (prev is None or seq==prev+1)):raise ValueError('双眼 ADC 时间或序号不符')
                        if with_depth and last_times[e] is not None:
                            for ch in range(4): intervals[e][ch].append(times[ch]-last_times[e][ch])
                        last_times[e]=times
                        tails[e+1]=times[3];counters[e]=counts[-1]
                        prev=seq; observed[e]+=1
                        frame=dict(eye=e,seq=seq,board_boot_id=boot,boot_id=meta['eye_boot_id'],raw=row[4:8],
                                   counter_ch=row[10:14],read_us_ch=times,t_us=times[3])
                        _dump(stream,'eye_frame',frame,times[3]/1e6);buf.append(frame)
                        while buf and buf[0]['read_us_ch'][-1]<times[3]-850000:buf.popleft()
                        if not sensor_only and times[3]>=next_decode:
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
        if observed!=eye_counts:raise ValueError('双眼实际帧数与冻结清单不符')
        rates={}
        if with_depth:
            if depth_count!=limits['depth'] or depth_count<2 or tails[3]<=depth_first:
                raise ValueError('深度原始帧与冻结计数或时间窗不符')
            depth_hz=(depth_count-1)*1e6/(tails[3]-depth_first)
            if not 19.5<=depth_hz<=20.5:raise ValueError('深度采样未达到 20 Hz')
            optical=[]
            for eye in intervals:
                channels=[]
                for dt in eye:
                    if not dt or min(dt)<=0:raise ValueError('光学象限时间未连续递增')
                    hz=len(dt)*1e6/sum(dt);p99=sorted(dt)[math.ceil(.99*len(dt))-1]/1000
                    if not (249.5<=hz<=250.5 and p99<=4.5):raise ValueError('双眼逐象限采样率或 P99 未达标')
                    channels.append(dict(hz=hz,p99_ms=p99,max_ms=max(dt)/1000))
                optical.append(channels)
            rates=dict(depth_count=depth_count,depth_hz=depth_hz,eye_channels=optical)
        if complete and any(end-t>gap for t,gap in zip(tails,([20000,8000,8000,85000] if with_depth else [20000,150000,150000]))):
            raise ValueError('传感器记录未覆盖冻结窗口末端')
        _dump(stream,'footer',{'capture_state':meta['state'],'imu_count':imu_count,'eye_counts':observed,
                               'valid_decode_windows':valid_windows,'detected_windows_by_lamp':seen,
                               'invalid_windows':rejected,**rates,'complete':complete},end/1e6)
    # Incomplete evidence is useful for diagnosis but is not a calibration run.
    if not complete:dest=path/'incomplete.jsonl'
    partial.replace(dest)
    return str(dest),dict(**rates,valid_windows=valid_windows,detected_windows_by_lamp=seen,invalid_windows=rejected)


class BoardSampler:
    def __init__(self,app):
        self.app=app;self.lock=threading.Lock();self.job={'state':'idle'}
        self.archive_lock = threading.Lock()
        self.retry_at=0.;self.journal_seen=None;self.journal={}
    @property
    def root(self):
        return self.app.workspace.store.root/'pool_samples'
    def archive_dir(self,s):
        k=_identity(s)
        return self.root/k['device_id']/f"{k['boot_id']:08x}-{k['session_id']:08x}"
    def read(self,url,device):
        s=self.app.transport(url,ENDPOINT)
        if s.get('protocol')!='pool_sample_v1' or s.get('device_id')!=device:
            raise RuntimeError('主板采样协议或设备身份不匹配')
        return s
    def snapshot(self):
        a=self.app
        with self.lock: job=dict(self.job);journal=dict(self.journal)
        b=a.beacon.snapshot()
        r8=dict(device_id=b['target'].get('device_id'),connected=b['connected'],error=b['error'],
                readback={k:b['status'].get(k) for k in ('mode','running','timing_fault','last_stop','applied_command_id','lease_remaining_ms','identify_remaining_ms')},
                channels=[{k:c.get(k) for k in ('channel','frequency_hz','enabled')} for c in b['status'].get('channels',[])])
        local=dict(job=job,beacon=r8,journal=journal if journal.get('device_id')==a.device_id else {})
        if a.source!='live' or (a.board or {}).get('pool_sample_protocol')!='pool_sample_v1':
            return dict(available=False,reason='未连接支持板载采样的固件',**local)
        try:
            s=self.read(a.server.monitor.url,a.device_id)
            if local['journal'].get('boot_id')!=s['boot_id']:local['journal']={}
            bound = a.beacon.sample_run
            if s.get('session_id') and all(bound.get(k)==s.get(k) for k in KEY):
                path = self.archive_dir(s)/'beacon_receipt.json'
                if path.exists():
                    receipt = _json_read(path)
                    if all(receipt.get(k)==s.get(k) for k in KEY):
                        local['lighting'] = receipt
            return dict(available=True,**local,**s)
        except Exception as e:return dict(available=False,reason='无法回读主板：'+str(e),**local)

    def _start_export(self,url,s,automatic):
        key=_identity(s)
        with self.lock:
            if self.job['state']=='running':return False
            if automatic and all(self.job.get(k)==v for k,v in key.items()) and (
                    self.job['state']=='done' or time.monotonic()<self.retry_at):return False
            self.job=dict(state='running',stage='download',stage_label='下载原始数据',progress=0,
                          started_monotonic=time.monotonic(),**key)
        threading.Thread(target=self._export,args=(url,s,key),name='pool-sample-export',daemon=True).start()
        return True

    def _read_journal(self,url,s):
        tag=tuple(s[k] for k in KEY)+(s['state'],s.get('terminal_commit'))
        if s.get('journal_version')!=1 or self.journal_seen==tag:return
        j=self.app.transport(url,ENDPOINT+'?journal=1')
        if (j.get('device_id')!=s['device_id'] or j.get('boot_id')!=s['boot_id'] or j.get('read_result')!='ESP_OK'):
            raise ValueError('板载掉电摘要身份或读取结果不符')
        directory=self.root/'journals'/s['device_id'];directory.mkdir(parents=True,exist_ok=True)
        digest=hashlib.sha256(json.dumps(j,sort_keys=True).encode()).hexdigest()
        file=directory/(digest+'.json')
        if not file.exists():_json_file(file,j)
        armed=j.get('armed') or {};end=j.get('terminal') or {}
        interrupted=bool(armed and armed['boot_id']!=s['boot_id'] and
                         any(armed.get(k)!=end.get(k) for k in KEY[1:]))
        with self.lock:
            self.journal_seen=tag
            self.journal=dict(device_id=s['device_id'],boot_id=s['boot_id'],file=str(file),interrupted=interrupted,
                              armed=armed.get('session_id'),terminal=end.get('state'),reason=end.get('reason'))

    def poll(self):
        a=self.app
        if a.source!='live' or (a.board or {}).get('pool_sample_protocol')!='pool_sample_v1':return
        url=a.server.monitor.url;s=self.read(url,a.device_id)
        if s.get('state') not in LIVE:
            try:self._read_journal(url,s)
            except Exception as e:
                with self.lock:self.journal=dict(device_id=s['device_id'],boot_id=s['boot_id'],error='掉电摘要未取回：'+str(e))

    def worker(self):
        while not self.app.stop.wait(3):
            try:self.poll()
            except (OSError,ValueError,KeyError,TypeError,RuntimeError,http.client.HTTPException):continue

    def _lamps(self, *, six_required=True):
        a=self.app;station=a.server.station
        a.busy();station.busy()
        with station.lock:
            if station.capture.get('state')=='running':raise RuntimeError('请先结束标定采点')
            lights=[x for x in station.draft['beacons'] if x['enabled']]
            if not six_required:
                frequencies = [lamp.get('frequency_hz') for lamp in lights]
                if (not frequencies or len(frequencies) != len(set(frequencies)) or
                        any(type(hz) not in (int, float) or not math.isfinite(hz) for hz in frequencies)):
                    raise RuntimeError('至少启用一盏灯，给启用的灯设置不同载频')
                return a.beacon.plan()
            if ((station.draft.get('pool') or {}).get('id')!=PROFILE_ID or
                station.draft['decoder']['source']!='configured_beacons' or
                [(x['channel'],x['id']) for x in lights]!=[(i,'beacon'+str(i)) for i in LAMP_IDS] or
                len({x['frequency_hz'] for x in lights})!=6):
                raise RuntimeError('请载入 123 / 567 两长边布置，给六路设置不同载频')
            return a.beacon.plan()

    def _start(self,url,s,key,body,epoch):
        a=self.app
        if s['state']!='idle':raise RuntimeError('主板非待机；上一轮数据不会被覆盖')
        raw_lights = body['action'] == 'start_lights'
        if ((s.get('delay_ms'),s.get('duration_ms'))!=(30000,60000) or
                (s.get('capture_schema',1)<2 if raw_lights else s.get('beacon_receipt_version')!=1)):
            raise RuntimeError('主板不支持本轮联动采样或 30＋60 秒时序')
        expected={**key,'session_id':key['session_id']+1}
        span=s['delay_ms']+s['duration_ms']
        lamps = self._lamps(six_required=not raw_lights)
        receipt,fs,deadline=a.beacon.start_pool_encoding(body.get('beacon_device_id'),lamps,
                                                        span+15000,span+7000,epoch,expected)
        payload = {**key, 'action': 'start_sensors'} if raw_lights else {
            **key, **receipt, 'action': 'start', 'frequencies_hz': fs}
        lighting = None
        if raw_lights:
            lighting = {**expected, **receipt, 'channels': [
                {k:lamp[k] for k in ('channel', 'frequency_hz', 'duty')}
                for lamp in lamps if lamp['enabled']]}
        def matches(r):
            if not all(r.get(k)==v for k,v in expected.items()) or r.get('state') not in LIVE+FROZEN:
                return False
            if raw_lights:
                return r.get('sensor_only') is True
            return all(r.get(k)==v for k,v in receipt.items()) and r.get('frequencies_hz')==fs
        if epoch!=a.server.stop_epoch or (deadline-time.monotonic())*1000<span+6500:
            stop=a.beacon.finish_sample(receipt)
            raise RuntimeError('启动被停止请求或通信延时取消；未启动主板；'+stop)
        if lighting:
            try:
                directory = self.archive_dir(expected)
                directory.mkdir(parents=True, exist_ok=True)
                _json_file(directory/'beacon_receipt.json', lighting)
            except OSError:
                a.beacon.finish_sample(receipt)
                raise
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
        if raw_lights and not r.get('sensor_rates_verified'):
            stop = a.beacon.finish_sample(receipt)
            raise RuntimeError(f'主板未确认高速采样：{r.get("reason",r["state"])}；{stop}')
        a.workspace.event('信标与板载采样已联动',
                          detail=f'R8 {receipt["beacon_command_id"]} · 主板会话 {r["session_id"]}')
        return {**r,'lighting':lighting} if lighting else r

    def _cancel(self,key):
        a=self.app
        bound=a.beacon.sample_run
        receipt=bound if all(bound.get(k)==v for k,v in key.items()) else None
        failures=[];r=None
        try:
            url=a.require_live();s=self.read(url,key['device_id'])
            if any(s.get(k)!=v for k,v in key.items()):raise RuntimeError('主板会话已改变')
            if not s.get('sensor_only') and all(k in s for k in RECEIPT):
                receipt={k:s[k] for k in RECEIPT}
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
        if body.get('action') in ('export', 'release', 'clear_empty'):
            with self.archive_lock:
                return self._command(body,epoch)
        if body.get('action') not in ('start','start_sensors','start_lights'):return self._command(body,epoch)
        directory=self.root/'attempts';directory.mkdir(parents=True,exist_ok=True)
        file=directory/(time.strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex+'.json')
        attempt=dict(state='requested',action=body.get('action'),requested={k:body.get(k) for k in (*KEY,'beacon_device_id')},unix_s=time.time())
        _json_file(file,attempt)
        try:r=self._command(body,epoch)
        except Exception as e:
            # A lost start ACK is not evidence that the board rejected it.
            attempt.update(state='not_confirmed',reason=str(e));_json_file(file,attempt)
            self.journal_seen=None
            raise
        attempt.update(state='confirmed',receipt={k:r.get(k) for k in (*KEY,*RECEIPT,'begin_us','end_us','frequencies_hz','armed_commit')})
        _json_file(file,attempt);return r

    def _command(self,body,epoch=None):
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
            self._start_export(url,s,False)
            return {'accepted':True}
        if action=='start_sensors':
            if s.get('capture_schema',1)<2 or s['state']!='idle':
                raise RuntimeError('主板需支持三路原始记录并处于待机')
            expected={**key,'session_id':key['session_id']+1,'sensor_only':True}
            def accepted(r):
                return all(r.get(k)==v for k,v in expected.items()) and r.get('state') in LIVE+FROZEN
            try:
                r=a.transport(url,ENDPOINT,{**key,'action':action})
            except Exception as exc:
                r=self.read(url,key['device_id'])
                if not accepted(r):raise RuntimeError(f'主板未确认传感器记录：{exc}') from exc
            if not accepted(r):raise RuntimeError('传感器记录回执不符')
            if epoch is not None and epoch!=a.server.stop_epoch and r['state'] in LIVE:
                a.transport(url,ENDPOINT,{**{k:r[k] for k in KEY},'action':'cancel'})
                raise RuntimeError('已停止传感器记录')
            return r
        if action in ('start','start_lights'):
            return self._start(url,s,key,body,a.server.stop_epoch if epoch is None else epoch)
        if action == 'clear_empty':
            if s['state'] not in ('countdown', *FROZEN) or any(_limits(s).values()):
                raise ValueError('只能直接清空倒计时或零条采样的记录')
            if s['state'] == 'countdown':
                s = self._cancel(key)
                if any(_limits(s).values()):
                    raise ValueError('已停止采样，本轮已有数据，请取回后释放')

            def unexpected_page(part, offset):
                raise RuntimeError('空记录无需读取分页')

            export_session(s, unexpected_page, self.archive_dir(s))
        elif action != 'release':
            raise ValueError('未知板载采样命令')
        elif s['state'] not in FROZEN or body.get('confirm_release') is not True:
            raise ValueError('只能明确确认后释放已结束的板上记录')
        try:verify_archive(s,self.archive_dir(s))
        except (OSError,ValueError,KeyError,TypeError) as e:raise ValueError('本轮原始数据尚未在电脑完整校验，不释放：'+str(e)) from e
        limits=_limits(s)
        r=a.transport(url,ENDPOINT,{**key,'action':'release','archive_verified':True,
                                   'archived_imu':limits['imu'],'archived_eye':limits['eye'],
                                   **({'archived_depth':limits['depth']} if 'depth' in limits else {})})
        if r.get('state')!='idle' or any(r.get(k)!=v for k,v in key.items()):
            raise RuntimeError('受理回读不匹配，不自动重发')
        return r
    def _export(self,url,s,key):
        started=time.monotonic();stage_started=started;current_stage=None;durations={}
        page_size=_binary_page_size(s)
        metrics=dict(format='binary-v1' if page_size else 'json-base64',requests=0,failed_requests=0,received_bytes=0,network_seconds=0.)
        labels={'download':'下载原始数据','processing':'本地解析与归档','verify':'校验原始文件','logs':'归档运动日志'}
        def phase(name):
            nonlocal stage_started,current_stage
            now=time.monotonic()
            if current_stage is not None:durations[current_stage]=round(now-stage_started,3)
            stage_started=now;current_stage=name
            with self.lock:self.job.update(stage=name,stage_label=labels[name])
        def get(part,offset):
            if self.app.source!='live' or self.app.device_id!=key['device_id'] or self.app.server.monitor.url!=url:
                raise RuntimeError('主板连接已切换；板上记录未释放')
            query=f"{ENDPOINT}?part={part}&offset={offset}&boot_id={key['boot_id']}&session_id={key['session_id']}"
            if page_size:query+=f'&format=binary&limit={page_size}'
            before=time.monotonic()
            # Release the shared socket after each bounded page. Commands keep
            # priority; no unconditional sleep on every successful GET.
            options={'priority':False} if isinstance(self.app.transport,DeviceTransport) else {}
            metrics['requests']+=1
            try:result=self.app.transport(url,query,**options)
            except Exception:
                metrics['failed_requests']+=1
                raise
            finally:metrics['network_seconds']+=time.monotonic()-before
            count=result.get('count')
            if type(count) is int and 1<=count<=max(page_size,128):
                metrics['received_bytes']+=count*PARTS[part][1].size
            return result
        def progress(n,t):
            with self.lock:self.job.update(progress=int(n*100/max(t,1)),received_bytes=metrics['received_bytes'],
                requests=metrics['requests'],download_kib_s=round(metrics['received_bytes']/1024/max(time.monotonic()-started,.001),1))
        path=self.archive_dir(s)
        try:
            file,stats=export_session(s,get,path,progress,phase)
            phase('verify')
            verify_archive(s,path)
            result=dict(state='done',file=file,raw_verified=True,**stats,**key)
        except Exception as e:result=dict(state='error',file=str(path),reason=str(e),**key)
        phase('logs')
        try:
            result['log_status']=self._archive_logs(url,s,path)
        except Exception as e:result['log_status']='运动日志未归档：'+str(e)
        durations[current_stage]=round(time.monotonic()-stage_started,3)
        metrics.update(network_seconds=round(metrics['network_seconds'],3),stages_seconds=durations,
                       elapsed_seconds=round(time.monotonic()-started,3))
        result['transfer']=metrics
        try:_json_file(path/'download_stats.json',{**key,**metrics})
        except OSError as e:result['timing_warning']='下载耗时记录未保存：'+str(e)
        with self.lock:self.job=result;self.retry_at=time.monotonic()+15

    def _archive_logs(self,url,s,path):
        """Read backwards from pinned ring ends; rows are board uptime, not arrival time."""
        key=_identity(s);file=path/'board_logs.json'
        begin=max(0,(s['begin_us']//1000)-s.get('delay_ms',30000)-1000)
        end=(s.get('frozen_us') or s['end_us'])//1000+1000
        m=_json_read(file) if file.exists() else dict(**key,from_ms=begin,to_ms=end,rings={})
        if any(m.get(k)!=v for k,v in key.items()):raise ValueError('日志归档已有其他会话')
        def read(kind,after,end,limit):
            if self.app.source!='live' or self.app.device_id!=key['device_id'] or self.app.server.monitor.url!=url:
                raise RuntimeError('主板连接已切换')
            r=movement_logs.fetch(self.app,kind,after,end,limit)
            if any(r.get(k)!=key[k] for k in KEY[:2]):raise RuntimeError('运动日志设备或启动号不符')
            return r
        for kind,step in [('events',100),('samples',20)]:
            old=m['rings'].get(kind,{})
            if old.get('read_complete'):continue
            rows={row['seq']:row for row in old.get('rows',[])}
            info={'read_complete':False,'possibly_expired_or_overwritten':old.get('possibly_expired_or_overwritten',False)}
            try:
                first=read(kind,0,0,1);upper=first['end'];floor=first['oldest_available']
                if type(upper) is not int or type(floor) is not int or not 1<=floor<=upper+1:
                    raise ValueError('运动日志范围无效')
                info.update(end_seq=upper,oldest_available=floor,read_board_ms=first['server_ms'])
                info['possibly_expired_or_overwritten']|=(first['server_ms']-first['window_s']*1000>begin or
                    bool(first.get('capacity_wrapped') and (not first['rows'] or first['rows'][0]['uptime_ms']>begin)))
                while upper>=floor:
                    after=max(floor-1,upper-step);page=read(kind,after,upper,step)
                    if page['end']!=upper or page['more']:raise ValueError('运动日志分页末端改变')
                    info['possibly_expired_or_overwritten']|=bool(page['gap'])
                    for row in page['rows']:
                        if not after<row['seq']<=upper:raise ValueError('运动日志序号越界')
                        if begin<=row['uptime_ms']<=end:rows[row['seq']]=row
                    if not page['rows'] or min(row['uptime_ms'] for row in page['rows'])<=begin:break
                    upper=after
                info['read_complete']=True
            except Exception as e:info['error']=str(e)
            info['rows']=[rows[k] for k in sorted(rows)];m['rings'][kind]=info;_json_file(file,m)
        return '；'.join(f"{label} {len(r['rows'])} 条"+('，部分未取回：'+r['error'] if r.get('error') else
                          '，可能已过期或覆盖' if r['possibly_expired_or_overwritten'] else '')
                         for label,r in [('事件',m['rings']['events']),('状态',m['rings']['samples'])])
