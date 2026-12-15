"""S4 parameter bridge with compare-and-set, durable backups and independent readback."""
from __future__ import annotations
import copy
from datetime import datetime, timezone
import hashlib
import http.client
import ipaddress
import json
from pathlib import Path
import threading
import time
from urllib.parse import urlsplit
import uuid

import bridge_codec as codec

FIELD_LIMITS={
    'neutral':(0,4096),'min_angle':(0,4096),'max_angle':(0,4096),
    'min_pulse_us':(0,4096),'max_pulse_us':(0,4096),'gain':(0,255),'damping':(0,255),
    'deadband':(0,13),'soft_start':(0,255),'max_power':(0,150),
    'stall_time_ms':(0,20000),'stall_power':(0,15),'inversion':(0,1)}
FAULTS=('framing_errors','parity_errors','break_events','overflow_errors','discarded_bytes',
        'pending_fifo_bytes','pending_driver_bytes')


class BridgeError(RuntimeError):
    def __init__(self,code,message,details=None):
        super().__init__(message);self.code=code;self.details=details


def now():return datetime.now(timezone.utc).isoformat()


def canonical(frame):
    decoded=codec.decode_block(frame)  # Validate the original raw checksum FIRST.
    if decoded['kind']!='parameter_block' or frame[1]!=0x40:
        raise BridgeError('invalid_response','不是当前型号的完整参数块')
    data=bytearray(frame[:-1]);data[29]&=0x7f
    return bytes(data)


def patch_frame(original,changes):
    params=codec.decode_block(original)['parameters']
    if not isinstance(changes,dict) or not changes or set(changes)-set(FIELD_LIMITS):
        raise BridgeError('invalid_parameters','参数为空或包含未知字段')
    for key,value in changes.items():
        lo,hi=FIELD_LIMITS[key]
        if type(value) is not int or not lo<=value<=hi:
            raise BridgeError('invalid_parameters',f'{key} 必须是 {lo}～{hi} 的整数')
    params={**params,**changes}
    if params['min_angle']>=params['max_angle'] or not params['min_angle']<=params['neutral']<=params['max_angle']:
        raise BridgeError('invalid_parameters','位置下限、中点和上限顺序不正确')
    if params['min_pulse_us']>=params['max_pulse_us'] or params['stall_time_ms']%100:
        raise BridgeError('invalid_parameters','脉宽范围不正确，或堵转时间不是 100 ms 的整数倍')
    # Match the staged firmware bounds, including unchanged fields.
    if any(not lo<=params[key]<=hi for key,(lo,hi) in FIELD_LIMITS.items()):
        raise BridgeError('invalid_parameters','当前参数不适用本型号的已登记范围')
    f=bytearray(original)
    words={'neutral':12,'min_angle':14,'max_angle':10,'min_pulse_us':8,'max_pulse_us':4}
    for key,value in changes.items():
        if key in words:f[words[key]:words[key]+2]=value.to_bytes(2,'big')
        elif key=='gain':f[2]=value
        elif key=='damping':f[3]=value
        elif key=='deadband':f[21]=((value+2)<<4)|value
        elif key=='soft_start':f[26]=(f[26]&15)|(value&0xf0);f[30]=(f[30]&15)|((value&15)<<4)
        elif key=='max_power':f[24]=value
        elif key=='stall_time_ms':f[16]=value//100
        elif key=='stall_power':f[17]=(f[17]&15)|(value<<4)
        elif key=='inversion':f[29]=(f[29]&~0x10)|(value<<4)
    f[-1]=(sum(f[:-1])-1)&255
    return bytes(f),params


def transport(url,path,payload=None,timeout=10):
    p=urlsplit(url)
    try:address=ipaddress.ip_address(p.hostname)
    except ValueError:raise BridgeError('invalid_url','主板地址须为明确的局域网 IP')
    if p.scheme!='http' or p.username or p.password or p.path not in ('','/') or p.query or p.fragment or not (address.is_private or address.is_loopback):
        raise BridgeError('invalid_url','仅接受不含路径或凭据的局域网 HTTP 地址')
    connection=http.client.HTTPConnection(p.hostname,p.port or 80,timeout=timeout)
    try:
        connection.request('GET' if payload is None else 'POST',path,
            body=None if payload is None else json.dumps(payload),headers={'Content-Type':'application/json','Connection':'close'})
        response=connection.getresponse();body=response.read(262145)
        if response.status!=200:raise BridgeError('device_http_error',f'主板 HTTP {response.status}',body[:200].decode(errors='replace'))
        if len(body)>262144:raise BridgeError('invalid_response','主板响应过大')
        return json.loads(body)
    finally:connection.close()  # Never retry a POST automatically.


class PtkBridge:
    def __init__(self,url,device_id='ac276ed30abc',*,io=None,backup_dir=None,servo=4,job_mode=False,cached_state=None):
        if type(servo) is not int or not 0 <= servo < 5: raise BridgeError('unsupported_channel','需要 S0～S4 通道')
        self.servo,self.gpio=servo,servo+4
        self.url=url;self.device_id=device_id;self.io=io or transport
        self.backup_dir=Path(backup_dir) if backup_dir else None
        self.job_mode=job_mode;self.cached_state=cached_state
        self.lock=threading.RLock();self.snapshot=None;self.capability={};self.last_uptime=None;self.last_version=None

    def invalidate(self):
        with self.lock:self.snapshot=None;self.capability={}

    def _guard(self):
        if self.job_mode:
            status, capability = self.cached_state()
            if status.get('device_id') != self.device_id:
                raise BridgeError('wrong_device','主板身份不符')
            self.capability = copy.deepcopy(capability)
            return status
        status=self.io(self.url,'/api/status')
        if status.get('device_id')!=self.device_id:raise BridgeError('wrong_device','主板身份不符')
        uptime=status.get('uptime_ms');version=status.get('version')
        restarted=(isinstance(uptime,(int,float)) and self.last_uptime is not None and uptime<self.last_uptime) or (self.last_version is not None and version!=self.last_version)
        self.last_uptime=uptime if isinstance(uptime,(int,float)) else None;self.last_version=version
        if restarted:
            self.invalidate()
            raise BridgeError('device_restarted','主板已重启或升级，请重新读取参数后操作')
        nav=status.get('navigation',{})
        if status.get('servo_pwm_enabled') or status.get('servo_test',{}).get('locked_out') or any(nav.get(k) for k in ('recording','calibrating','accel_calibrating')):
            raise BridgeError('device_busy','请先停舵机运动并结束主板记录或校准')
        ota=self.io(self.url,'/api/ota')
        if ota.get('device_id')!=self.device_id or ota.get('busy') or not ota.get('boot_confirmed'):
            raise BridgeError('device_busy','主板正在升级或启动未确认')
        self.capability=self.io(self.url,'/api/ptk')
        if self.capability.get('device_id')!=self.device_id or self.servo not in self.capability.get('servos',[self.capability.get('servo')]) or ('servos' not in self.capability and self.capability.get('gpio')!=self.gpio):
            raise BridgeError('wrong_device','舵机诊断接口目标不符')
        return status

    def _job(self, mode, payload, timeout):
        if not self.cached_state:
            raise BridgeError('session_required','缺少主板会话，不能提交舵机任务')
        status, _ = self.cached_state()
        boot = status.get('boot_id')
        if status.get('device_id') != self.device_id or type(boot) is not int:
            raise BridgeError('session_required','主板身份或启动会话不可用')
        def check_session(response):
            current, _ = self.cached_state()
            if (current.get('device_id') != self.device_id or current.get('boot_id') != boot or
                response.get('device_id') != self.device_id or response.get('boot_id') != boot):
                raise BridgeError('session_changed','主板身份或启动会话已改变；任务结果未确认，未重新提交')
        started = time.monotonic()
        reply = self.io(self.url, '/api/ptk/job', {**payload,'mode':mode,'device_id':self.device_id,'boot_id':boot}, timeout=min(timeout,3))
        check_session(reply)
        job = reply.get('job_id')
        if reply.get('accepted') is not True or type(job) is not int or job <= 0:
            raise BridgeError('invalid_response','舵机任务未确认受理',reply)
        while time.monotonic()-started < timeout:
            time.sleep(.08)  # 每次请求之间不占用 BoardLink。
            state = self.io(self.url, f'/api/ptk/job?id={job}', timeout=min(2, timeout))
            check_session(state)
            if state.get('job_id') != job or state.get('servo') != self.servo:
                raise BridgeError('invalid_response','舵机任务身份不匹配',state)
            if state.get('status') in ('done','error'):
                result = state.get('result')
                if not isinstance(result,dict): raise BridgeError('invalid_response','舵机任务结果不可用',state)
                return result
            if state.get('status') != 'running': raise BridgeError('invalid_response','舵机任务状态无效',state)
        raise BridgeError('job_uncertain','舵机任务超时，结果未确认；不会重新提交')

    def read(self,servo=None,*,refresh=True):
        with self.lock:
            if servo is None: servo=self.servo
            if type(servo) is not int or servo!=self.servo:raise BridgeError('unsupported_channel','读取通道与当前绑定不一致')
            status=self._guard() if refresh else {'version':(self.snapshot or {}).get('version')}
            request={'servo':self.servo,'action':'block','window_ms':100}
            p=self._job('read',request,10) if self.job_mode else self.io(self.url,'/api/ptk',request)
            if p.get('device_id')!=self.device_id or p.get('servo')!=self.servo or p.get('gpio')!=self.gpio or p.get('error')!='ESP_OK' or p.get('restore_error')!='ESP_OK':
                raise BridgeError('invalid_response','读取失败或引脚未正确恢复',p)
            steps=p.get('steps',[p])
            if len(steps)!=1:raise BridgeError('invalid_response','不是单次整块读取')
            s=steps[0]
            if not s.get('response_valid') or s.get('response_family')!='block' or any(s.get(k,0) for k in FAULTS):
                raise BridgeError('invalid_response','回包长度、校验或串口状态不正确',p)
            raw=bytes.fromhex(s.get('response_hex',''));canonical(raw)
            tx=bytes.fromhex(s['tx_hex']);rx=bytes.fromhex(s['rx_hex'])
            if tx!=codec.BLOCK_READ_REQUEST or rx not in (raw,tx+raw):
                raise BridgeError('invalid_response','收到回显、残帧或额外数据',p)
            # Keep the reviewed snapshot id while the physical parameter block
            # is unchanged. Internal reads (for example a live-hold start)
            # must not invalidate the baseline shown to the operator.
            previous=self.snapshot
            same=(isinstance(previous,dict) and previous.get('device_id')==self.device_id and
                  previous.get('servo')==self.servo and previous.get('gpio')==self.gpio and
                  canonical(bytes.fromhex(previous['raw_frame']))==canonical(raw))
            snapshot_id=previous['snapshot_id'] if same else uuid.uuid4().hex
            self.snapshot={'snapshot_id':snapshot_id,'time':now(),'source':'live','valid':True,
                'device_id':self.device_id,'servo':self.servo,'gpio':self.gpio,'url':self.url,'version':status.get('version'),
                'raw_frame':raw.hex(' '),'parameters':codec.decode_block(raw)['parameters'],'response':p}
            return copy.deepcopy(self.snapshot)

    def preview(self,changes,snapshot_id):
        with self.lock:
            if not self.snapshot or self.snapshot['snapshot_id']!=snapshot_id:
                raise BridgeError('snapshot_required','请先读取当前舵机参数')
            raw=bytes.fromhex(self.snapshot['raw_frame']);target,params=patch_frame(raw,changes)
            differences=[{'field':key,'before':self.snapshot['parameters'][key],'after':value}
                for key,value in changes.items() if self.snapshot['parameters'][key]!=value]
            return {'snapshot_id':snapshot_id,'changes':differences,'target_frame':target.hex(' '),'parameters':params,
                'formal_write_available':self.capability.get('parameter_write_supported') is True}

    def _save(self,name,data):
        if not self.backup_dir:raise BridgeError('backup_required','写入前须配置本机备份目录')
        self.backup_dir.mkdir(parents=True,exist_ok=True)
        path=self.backup_dir/name;temporary=path.with_suffix('.tmp')
        temporary.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8');temporary.replace(path)
        return str(path)

    def write(self,changes,snapshot_id,*,refresh=True):
        with self.lock:
            preview=self.preview(changes,snapshot_id)
            if not preview['changes']:raise BridgeError('no_changes','参数没有变化，无需写入')
            # The live session already verified its device/capabilities. Its
            # firmware CAS still reads the expected baseline twice before a write.
            cached=copy.deepcopy(self.snapshot);fresh=self.read() if refresh else cached
            if canonical(bytes.fromhex(cached['raw_frame']))!=canonical(bytes.fromhex(fresh['raw_frame'])):
                raise BridgeError('snapshot_changed','参数已变化，请重新检查修改')
            if self.capability.get('parameter_write_supported') is not True or self.capability.get('parameter_write_action')!='set':
                raise BridgeError('firmware_write_not_available','当前固件未提供正式保存能力，请先升级主控固件')
            if self.capability.get('write_recovery_pending'):raise BridgeError('recovery_required','上一事务尚未恢复，请先处理恢复记录')
            target,_=patch_frame(bytes.fromhex(fresh['raw_frame']),changes)
            receipt={'kind':'ptk_parameter_write','device_id':self.device_id,'servo':self.servo,'time':now(),
                'before':fresh,'changes':copy.deepcopy(changes),'target_frame':target.hex(' '),'verified':False}
            name='ptk_'+datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]+'.json'
            backup=self._save(name,receipt)  # Must succeed BEFORE the only mutation POST.
            try:
                request={'servo':self.servo,'action':'set','expected_hex':bytes.fromhex(fresh['raw_frame']).hex(),'parameters':changes}
                response=self._job('write',request,15) if self.job_mode else self.io(self.url,'/api/ptk-write',request,timeout=15)
                receipt['write_response']=response
                if (response.get('device_id')!=self.device_id or response.get('servo')!=self.servo or response.get('gpio')!=self.gpio or
                    not response.get('accepted') or not response.get('committed') or not response.get('target_verified') or not response.get('target_ack') or response.get('recovery_pending')):
                    if response.get('write_sent') is False:
                        raise BridgeError('write_not_sent','写入前未读到稳定参数，未执行写入；请重新读取后保存',response)
                    if response.get('restored') is True and not response.get('recovery_pending'):
                        raise BridgeError('write_restored','目标值未通过核验，已恢复写入前参数；本次修改未保存',response)
                    raise BridgeError('write_unverified','写后应答或读回未通过核验，已停止输出；请先读取当前参数核对恢复状态',response)
                ack_steps=[s for s in response.get('steps',[]) if s.get('action')=='block_write']
                if len(ack_steps)!=1 or not ack_steps[0].get('response_valid') or any(ack_steps[0].get(k,0) for k in FAULTS) or bytes.fromhex(ack_steps[0].get('response_hex',''))!=codec.BLOCK_WRITE_ACK:
                    raise BridgeError('write_unverified','缺少有效的写入应答',response)
                after=self.read(refresh=refresh);receipt['after']=after
                if canonical(bytes.fromhex(after['raw_frame']))!=canonical(target):
                    raise BridgeError('readback_mismatch','写后独立读取与目标不一致',after)
                receipt['verified']=True
            except Exception as exc:
                receipt['error']=str(exc);self.snapshot=None;raise
            finally:self._save(name,receipt)
            return {'accepted':True,'verified':True,'parameters':receipt['after']['parameters'],
                'snapshot':receipt['after'],'backup':backup,'message':'已写入舵机，并通过独立读回核对'}

    def restore(self,backup_name):
        with self.lock:
            if not self.backup_dir or Path(backup_name).name!=backup_name:
                raise BridgeError('invalid_backup','请选择本机参数备份')
            data=json.loads((self.backup_dir/backup_name).read_text(encoding='utf-8'))
            if data.get('kind')!='ptk_parameter_write' or data.get('device_id')!=self.device_id or data.get('servo')!=self.servo:
                raise BridgeError('invalid_backup','备份设备或通道不符')
            saved=bytes.fromhex(data['before']['raw_frame']);canonical(saved)
            old=codec.decode_block(saved)['parameters'];current=self.read()
            changes={k:v for k,v in old.items() if current['parameters'][k]!=v}
            if not changes:return {'accepted':True,'verified':True,'message':'当前参数已与所选备份一致','snapshot':current}
            return self.write(changes,current['snapshot_id'])
