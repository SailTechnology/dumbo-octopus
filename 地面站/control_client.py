"""Asynchronous board commands: one submit, immutable ID, independent result polling."""
import copy
import http.client
import threading
import time
import uuid
from contextlib import nullcontext
from control_catalog import operation


class CommandUncertain(OSError):pass


class BoardSessionChanged(RuntimeError):pass


class ControlClient:
    def __init__(self,raw,device_id):
        self.raw=raw;self.device_id=device_id
        self.lock=threading.RLock();self.normal=threading.Lock();self.stop_epoch=0
        self.commands=[];self.observed={};self.next_reconcile=0
        self.fast_state=None

    def set_fast_state(self, state):
        with self.lock:
            old=self.fast_state
            if old and old.get('boot_id')==state.get('boot_id'):
                if state.get('control_revision',-1)<old.get('control_revision',-1): return
                if state.get('server_ms',-1)<old.get('server_ms',-1): return
            self.fast_state=copy.deepcopy(state)

    def arguments(self, payload, current):
        # A plan ID is local to one boot. Never retarget it after the motion GET.
        task=payload.get('water_task',{})
        if payload.get('action')=='water_launch' or (payload.get('action')=='water_upload' and
                (task.get('maneuver') is True or task.get('wrist_assist') is True)):
            if (payload.get('boot_id')!=current.get('boot_id') or
                    payload.get('device_id')!=current.get('device_id',self.device_id)):
                raise BoardSessionChanged('核对任务后主板已切换或重启，请重新上传')
        result=copy.deepcopy(payload)
        for key in ('device_id','boot_id'):
            if key in result and current.get(key) is not None:
                result[key]=current[key]
        return result

    def send_fast(self, endpoint, payload, timeout=3):
        spec=operation(endpoint,payload)
        with self.lock:
            current=copy.deepcopy(self.fast_state)
            if spec['operation']=='stop': self.stop_epoch+=1
            epoch=self.stop_epoch
            generation=getattr(self.raw,'stop_generation',None)
        if not current or current.get('boot_id') is None:
            raise RuntimeError('等待带启动会话的遥测')
        arguments=self.arguments(payload,current)
        command_id=uuid.uuid4().hex
        record={'id':command_id,'operation':spec['operation'],'label':spec['label'],
                'phase':'submitting','boot_id':current['boot_id'],'created_at':time.time(),'error':''}
        with self.lock:
            self.commands.append(record);self.commands=self.commands[-16:]
        zero_revision = spec['operation'] in ('stop','servo.set','motion.frequency','sweep.speed','parameters.apply')
        wire={'operation':spec['operation'],'arguments':arguments,'control':{
            'device_id':current.get('device_id',self.device_id),'boot_id':current['boot_id'],
            'expected_revision':0 if zero_revision else current.get('control_revision',0),'command_id':command_id}}
        try:
            with self.lock:
                if spec['operation']!='stop' and epoch!=self.stop_epoch:
                    raise RuntimeError('命令已被停止请求取消')
            if generation is None or spec['operation']=='stop':
                response=self.request_result('/api/control',wire,timeout=timeout)
            else:
                try: response=self.raw('/api/control',wire,timeout=timeout,expected_stop_generation=generation)
                except Exception as error:
                    data=getattr(error,'data',None)
                    if isinstance(data,dict) and isinstance(data.get('receipt'),dict): response=data
                    else: raise
            result=self.checked(response,current['boot_id'])
        except BoardSessionChanged:
            self.update(record,phase='expired',error='主板已重启');raise
        except Exception as error:
            self.update(record,phase='unknown',error='提交结果未知，未重发')
            raise CommandUncertain('提交结果未知，未重发；请核对主板状态') from error
        receipt=result.get('receipt') or {}
        if receipt.get('command_id')!=command_id:
            self.update(record,phase='unknown',error='回执 ID 不符')
            raise CommandUncertain('回执 ID 不符，请核对主板状态')
        phase=receipt.get('phase')
        self.update(record,phase=phase or 'unknown',result=receipt.get('result'))
        if phase in ('rejected','cancelled') or (phase=='completed' and receipt.get('accepted') is not True):
            raise RuntimeError('主板命令未执行：'+str(receipt.get('result')))
        if phase != 'completed':
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline and phase in ('queued','executing','running'):
                time.sleep(.05)
                try:
                    result=self.checked(self.request_result('/api/control?command_id='+command_id,timeout=1),current['boot_id'])
                except BoardSessionChanged:
                    self.update(record,phase='expired',error='主板已重启');raise
                except Exception:
                    continue
                receipt=result.get('receipt') or {}
                if receipt.get('command_id')!=command_id: break
                phase=receipt.get('phase');self.update(record,phase=phase or 'unknown',result=receipt.get('result'))
                if phase in ('rejected','cancelled'):
                    raise RuntimeError('主板命令未执行：'+str(receipt.get('result')))
            if phase!='completed' or receipt.get('accepted') is not True:
                self.update(record,phase='unknown',error='执行结果待确认，未重发')
                raise CommandUncertain('主板命令执行结果待确认；未重发')
        if spec['operation']=='stop' and result.get('pwm_enabled') is not False:
            raise RuntimeError('停止回执未确认 PWM 关闭，请重新读取并停止')
        with self.lock:
            if self.fast_state and self.fast_state.get('boot_id')==current['boot_id']:
                revision=result.get('revision')
                if type(revision) is int:
                    self.fast_state['control_revision']=max(self.fast_state.get('control_revision',0),revision)
        return {'accepted':True,'device_id':result.get('device_id',self.device_id),'boot_id':current['boot_id'],
                'control':result,'receipt':receipt}

    def snapshot(self):
        with self.lock:return {'protocol':'dumbo_control_v1','state':copy.deepcopy(self.observed),
            'commands':copy.deepcopy(self.commands[-8:])}

    def checked(self,data,boot=None):
        if data.get('protocol')!='dumbo_control_v1':
            raise RuntimeError('统一控制接口协议不符')
        if boot is not None and data.get('boot_id')!=boot:
            raise BoardSessionChanged('执行期间主板已重启，原命令未重发')
        with self.lock:self.observed=copy.deepcopy(data)
        return data

    def update(self,record,**fields):
        with self.lock:record.update(fields)

    def request_result(self,endpoint,payload=None,timeout=1):
        try:return self.raw(endpoint,payload,timeout=timeout)
        except Exception as error:
            # HTTP 409 can carry an authoritative rejected/cancelled receipt.
            data=getattr(error,'data',None)
            if isinstance(data,dict) and isinstance(data.get('receipt'),dict):return data
            raise

    def send(self,endpoint,payload,timeout=3):
        spec=operation(endpoint,payload)
        if spec is None:raise RuntimeError('统一命令表没有此操作')
        stopping=spec['operation']=='stop'
        with self.lock:
            if stopping:self.stop_epoch+=1
            epoch=self.stop_epoch
        with nullcontext() if stopping else self.normal:
            current=self.checked(self.raw('/api/control',timeout=min(timeout,1.5),priority=stopping))
            if not current.get('ready'):raise RuntimeError('主板控制器尚未就绪')
            with self.lock:
                if not stopping and epoch!=self.stop_epoch:raise RuntimeError('命令已被停止请求取消')
            payload=self.arguments(payload,current)
            command_id=uuid.uuid4().hex;boot=current['boot_id'];started=time.perf_counter()
            record={'id':command_id,'operation':spec['operation'],'label':spec['label'],
                'phase':'submitting','boot_id':boot,'created_at':time.time(),'error':''}
            with self.lock:
                self.commands.append(record);self.commands=self.commands[-16:]
            wire={'operation':spec['operation'],'arguments':copy.deepcopy(payload),'control':{
                'device_id':current.get('device_id',self.device_id),'boot_id':boot,'expected_revision':current['revision'],'command_id':command_id}}
            result=None
            try:
                result=self.checked(self.request_result('/api/control',wire,timeout=min(timeout,2)),boot)
            except BoardSessionChanged as error:
                self.update(record,phase='expired',error=str(error));raise
            except Exception as error:
                # Transport errors, invalid JSON and unstructured server errors
                # cannot prove that a side effect did not happen.
                self.update(record,phase='unknown',error='提交回执未确认，正在查询；不会重发')
            deadline=time.perf_counter()+max(1,timeout)
            while True:
                if result is not None:
                    receipt=result.get('receipt',{})
                    if receipt.get('command_id')!=command_id:
                        self.update(record,phase='unknown',error='回执命令ID不符')
                        raise CommandUncertain('命令回执ID不符，请读取主板实际状态')
                    phase=receipt.get('phase','unknown')
                    self.update(record,phase=phase,result=receipt.get('result'),error='',elapsed_ms=round((time.perf_counter()-started)*1000))
                    if phase in ('rejected','cancelled'):
                        self.update(record,error=receipt.get('result','主板拒绝命令'))
                        raise RuntimeError('主板命令未执行：'+record['error'])
                    if phase=='completed':
                        if receipt.get('accepted') is not True:raise RuntimeError('主板执行失败')
                        self.update(record,error='')
                        return self.readback(endpoint,spec['operation'],result,receipt)
                if time.perf_counter()>=deadline:
                    self.update(record,phase='unknown',error='执行结果待确认；未重发命令')
                    raise CommandUncertain('命令执行结果待确认；恢复遥测后核实，未重新发送')
                time.sleep(.05)
                try:result=self.checked(self.request_result('/api/control?command_id='+command_id,timeout=min(1,max(.1,deadline-time.perf_counter()))),boot)
                except (OSError,ValueError,http.client.HTTPException):result=None
                except BoardSessionChanged as error:
                    self.update(record,phase='expired',error=str(error));raise
                except Exception as error:
                    self.update(record,phase='unknown',error=str(error));raise

    def readback(self,endpoint,op,state,receipt):
        result={'accepted':True,'device_id':state.get('device_id',self.device_id),'boot_id':state['boot_id'],'control':state,'receipt':receipt}
        if op=='stop':
            if state.get('pwm_enabled') is not False:raise RuntimeError('停止后主板已有新输出，请重新读取并停止')
            try:
                program=self.raw('/api/servo-program',timeout=1)
                if program.get('pwm_enabled') is False or program.get('active') is False:
                    result['servo_program']=program
            except (OSError,RuntimeError,ValueError,http.client.HTTPException):pass
            if endpoint=='/api/servo':return result
        if endpoint=='/api/servo':return result
        try:
            data=self.raw(endpoint,timeout=1.5)
            if op in ('motion.water_upload','motion.water_launch') and data.get('device_id')!=result['device_id']:
                raise BoardSessionChanged('任务回读设备不符，原命令未重发')
            if data.get('boot_id',state['boot_id'])!=state['boot_id']:
                raise BoardSessionChanged('执行后主板已重启，原命令未重发')
        except (OSError,RuntimeError,ValueError,http.client.HTTPException) as error:
            raise RuntimeError('主板已执行命令，但状态回读未取得：'+str(error)) from error
        return {**data,**result}

    def reconcile(self):
        with self.lock:
            if time.monotonic()<self.next_reconcile:return
            pending=[r for r in self.commands if r['phase']=='unknown']
            self.next_reconcile=time.monotonic()+1
        if not pending:return
        record=min(pending,key=lambda r:r.get('reconciled_at',0))
        self.update(record,reconciled_at=time.monotonic())
        try:
            data=self.checked(self.request_result('/api/control?command_id='+record['id'],timeout=1),record['boot_id'])
            receipt=data.get('receipt',{})
            if receipt.get('command_id')==record['id'] and receipt.get('phase') in ('completed','rejected','cancelled'):
                self.update(record,phase=receipt['phase'],result=receipt.get('result'),error='' if receipt.get('accepted') else receipt.get('result'))
        except BoardSessionChanged as error:self.update(record,phase='expired',error=str(error))
        except (OSError,RuntimeError,ValueError,http.client.HTTPException):pass
