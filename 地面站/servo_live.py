"""Five-channel live adjustment with verified parameter commits."""
import copy
import http.client
import math
import threading
import time
import uuid
from pathlib import Path
from ptk_bridge import now, patch_frame

POSITION_FIELDS=('min_angle','neutral','max_angle')


def sweep_duration(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value < .02:
        raise ValueError('单程时间应为至少 0.02 秒的有限数值')
    return float(value)


def endpoint_pulse(parameters, field):
    low,high=parameters['min_pulse_us'],parameters['max_pulse_us']
    if field=='neutral':return (low+high)//2
    lower=(field=='min_angle') != bool(parameters['inversion'])
    return low if lower else high


def position_pulse(parameters, position):
    low,high=parameters['min_pulse_us'],parameters['max_pulse_us'];center=(low+high)/2
    n=parameters['neutral'];lo=parameters['min_angle'];hi=parameters['max_angle']
    if position==n:p=center
    elif position<n:p=center+(position-n)*(center-low)/(n-lo) if n!=lo else low
    else:p=center+(position-n)*(high-center)/(hi-n) if hi!=n else high
    if parameters['inversion']:p=low+high-p
    return max(0,min(4096,round(p)))


class ServoLive:
    def __init__(self,app):
        self.app=app;self.session=None;self.program={};self.program_received=0
        self.lock=threading.RLock();self.pending=None;self.retired_boots=set()

    def bind(self, device, *, restart=False):
        with self.lock:
            if restart or (self.program and self.program.get('device_id')!=device):
                self.session=None;self.program={};self.program_received=0
                self.pending=None;self.retired_boots.clear()

    def snapshot(self):
        with self.lock:
            result=copy.deepcopy(self.session or {'active':False})
            if result.get('execution')=='onboard':
                result['telemetry_fresh']=self.app.source=='live' and time.monotonic()-self.program_received<2
            return result

    def observe(self, data, requested_at=None):
        with self.lock:self._observe(data,requested_at)

    def observe_summary(self, data, boot_id):
        """精简遥测只更新真实提供的字段，不构造完整任务回读。"""
        if not isinstance(data,dict) or type(boot_id) is not int or type(data.get('active')) is not bool:
            return
        with self.lock:
            if boot_id in self.retired_boots: return
            if self.program and self.program.get('boot_id') != boot_id:
                self.retired_boots.add(self.program['boot_id']); self.pending=None
            current=self.session or {}
            token=f"{self.app.device_id}:{boot_id}:{data.get('session_id')}"
            if data['active']:
                old=current if current.get('id')==token else {}
                self.session={**old,'id':token,'epoch':self.app.server.stop_epoch,'execution':'onboard',
                    'active':True,'oscillating':True,'servo':data.get('servo'),'field':'neutral',
                    'boot_id':boot_id,'board_session_id':data.get('session_id'),
                    'revision':data.get('revision'),'half_period_s':data.get('half_period_s'),
                    'sweep_position':data.get('position'),'command_uncertain':False}
                self.program_received=time.monotonic()
            elif current.get('execution')=='onboard' and current.get('boot_id')==boot_id:
                self.session={**current,'active':False,'oscillating':False,'stop_confirmed':False}

    def _observe(self, data, requested_at):
        if not isinstance(data,dict) or data.get('protocol')!='dumbo_servo_program_v1':return
        if data.get('device_id')!=self.app.device_id:raise RuntimeError('板载舵机任务身份不符')
        previous=self.program
        if data.get('boot_id') in self.retired_boots:return
        if previous and data.get('boot_id')!=previous.get('boot_id'):
            self.retired_boots.add(previous['boot_id'])
        if data.get('boot_id')==previous.get('boot_id') and (
                data.get('revision',0)<previous.get('revision',0) or
                data.get('server_ms',0)<previous.get('server_ms',0)):return
        if self.pending:
            pending=self.pending
            # A pre-command poll may finish after the POST. It cannot resolve
            # an ambiguous start; only a newer revision or a later GET can.
            if data.get('boot_id')==pending['boot_id'] and data.get('revision',0)<=pending['revision']:
                if requested_at is None or requested_at<=pending['settled']:return
            self.pending=None
        self.program=copy.deepcopy(data);self.program_received=time.monotonic()
        if data.get('active') or (self.session or {}).get('execution')=='onboard':
            token=f"{data['device_id']}:{data['boot_id']}:{data['session_id']}"
            same=(self.session or {}).get('id')==token
            old=self.session if same else {}
            self.session={**old,'id':token,'epoch':self.app.server.stop_epoch,'execution':'onboard',
                'servo':data['servo'],'active':data['active'],'oscillating':data['active'],
                'field':'neutral','parameters':{**old.get('parameters',{}),**data['parameters']},
                'half_period_s':data['half_period_s'],'sweep_position':data['position'],
                'sweep_direction':data['direction'],'sweep_updates':data['timing']['ticks'],
                'pulse_us':data['pulse_us'],'timing':data['timing'],'board_session_id':data['session_id'],
                'boot_id':data['boot_id'],'revision':data['revision'],'command_uncertain':False,
                'output_error':'' if data['active'] or data['reason'] in ('idle','manual','servo_program_manual_stop','air_complete') else data['reason'],
                'stop_confirmed':not data['active']}

    def program_status(self):
        a=self.app
        url=a.require_live();requested_at=time.perf_counter()
        data=a.transport(url,'/api/servo-program',timeout=2)
        self.observe(data,requested_at)
        if data.get('protocol')!='dumbo_servo_program_v1':raise RuntimeError('请升级主控以启用板载往复摆动')
        return data

    def program_command(self, action, **fields):
        wanted=self.snapshot()
        current=self.program_status()
        if action=='set_speed' and (not current.get('active') or
                current.get('boot_id')!=wanted.get('boot_id') or
                current.get('session_id')!=wanted.get('board_session_id')):
            raise RuntimeError('主板启动或任务会话已改变，请使用重新读回的任务')
        body={'action':action,'device_id':self.app.device_id,'boot_id':current['boot_id'],
              'expected_revision':current['revision'],**fields}
        result=self.app.transport(self.app.server.monitor.url,'/api/servo-program',body,timeout=3)
        if result.get('accepted') is not True:raise RuntimeError('主板未接受舵机任务')
        if result.get('protocol')=='dumbo_servo_program_v1': self.observe(result)
        else: self.program_status()
        return self.snapshot()

    def confirm_stop(self, response):
        if response.get('accepted') is not True:raise RuntimeError('主板尚未确认停止')
        with self.lock:
            self.pending=None
            if response.get('servo_program'):
                self._observe(response['servo_program'],None)
            elif self.program:
                # Compatibility with an older stop ACK: fence out all polls
                # from before this acknowledged stop.
                self.program['revision']+=1
                self.program['active']=False
            if self.session:self.session.update(active=False,oscillating=False,stop_confirmed=True,command_uncertain=False)

    def check(self,token,epoch):
        s=self.session
        if not s or not s['active'] or s['id']!=token or s['epoch']!=epoch or self.app.server.stop_epoch!=epoch:
            raise RuntimeError('实时调参已停止，请重新开启')

    def pwm(self,pulse,epoch,*,enable=False):
        if self.app.server.stop_epoch!=epoch:raise RuntimeError('实时调参已被停止请求取消')
        a=self.app;url=a.require_live()
        servo=self.session['servo']
        is_new = bool(a.board_session and a.board_session.mode=='new')
        result=a.transport(url,'/api/servo',{'action':'set' if is_new else ('enable' if enable else 'move'),'servo':servo,'pulse_us':pulse,'lease_ms':0})
        if result.get('accepted') is not True:raise RuntimeError('主控未受理位置命令')
        if self.app.server.stop_epoch!=epoch:
            a.transport(url,'/api/servo',{'action':'stop','servo':servo})
            raise RuntimeError('实时调参已被停止请求取消')

    def stop(self):
        onboard=(self.session or {}).get('execution')=='onboard'
        if onboard and self.app.source!='live' and (self.session or {}).get('active'):
            raise RuntimeError('尚未连接主板，停止未确认；请恢复连接后停止')
        if self.app.source=='live':
            result=self.app.transport(self.app.bound_stop_url(),'/api/servo',{'action':'stop','servo':self.session.get('servo',4) if self.session else 4})
            self.confirm_stop(result)
        elif self.session:self.session.update(active=False,oscillating=False,stop_confirmed=True)
        return self.snapshot()

    def tick(self, timestamp=None):
        """Compatibility hook: continuous control is executed only on the board."""
        return

    def handle(self,payload):
        a=self.app;action=payload.get('action');epoch=a.server.stop_epoch
        if type(payload.get('servo')) is not int or not 0 <= payload['servo'] < 5:raise ValueError('请选择 S0～S4')
        servo=payload['servo']
        if action=='stop':return self.stop()
        field=payload.get('field','neutral')
        if field not in POSITION_FIELDS:raise ValueError('请选择最小位、中位或最大位')
        duration=sweep_duration(payload.get('half_period_s',2)) if action in ('oscillate','sweep_speed') else None
        if action in ('start','oscillate'):
            if action=='oscillate':field='neutral'
            if action=='oscillate':
                a.yield_manual_for_takeover()
                epoch=a.server.stop_epoch
            a.busy()
            if action=='oscillate':self.program_status()
            bridge=a.ptk_bridge(servo);record=bridge.read()
            if not a.board.get('servo_test',{}).get('direct_target_updates'):
                raise RuntimeError('主控需要升级到实时位置控制固件')
            if servo != 4 and not a.board.get('servo_test',{}).get('all_channel_direct_target_updates'):
                raise RuntimeError('S0～S3 实时调参需要升级主控至 0.7.8')
            if action=='oscillate':
                p=record['parameters']
                if not (p['min_angle'] < p['max_angle'] and p['min_angle'] <= p['neutral'] <= p['max_angle']
                        and 0 <= p['min_pulse_us'] < p['max_pulse_us'] <= 4096):
                    raise ValueError('请先设置并保存有效的最小位、中位、最大位和 PWM 范围')
            name='ptk_'+time.strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]+'.json'
            bridge._save(name,{'kind':'ptk_parameter_write','device_id':a.device_id,'servo':servo,'time':now(),
                'before':record,'changes':{},'verified':True,'session_baseline':True})
            a.remember_ptk(record)
            if action=='oscillate':
                # A lost ACK is ambiguous. Observe the board; never replay start or stop its autonomous task.
                current=self.program_status()
                wire={k:record['parameters'][k] for k in ('min_angle','neutral','max_angle','min_pulse_us','max_pulse_us','inversion')}
                if a.server.stop_epoch!=epoch:raise RuntimeError('启动已被停止请求取消')
                with self.lock:
                    self.pending={'boot_id':current['boot_id'],'revision':current['revision'],'settled':float('inf')}
                    self.session={'id':uuid.uuid4().hex,'epoch':epoch,'execution':'onboard','active':True,
                        'oscillating':True,'servo':servo,'field':'neutral','parameters':record['parameters'],
                        'half_period_s':duration,'backup':name,'command_uncertain':True,'pulse_us':endpoint_pulse(record['parameters'],field)}
                try:
                    result=a.transport(a.server.monitor.url,'/api/servo-program',
                        {'action':'start','device_id':a.device_id,'boot_id':current['boot_id'],
                         'expected_revision':current['revision'],'servo':servo,'parameters':wire,'half_period_s':duration},timeout=3)
                    self.observe(result)
                    if result.get('accepted') is not True:raise RuntimeError('主控未接受往复任务')
                    if result.get('protocol')!='dumbo_servo_program_v1':
                        with self.lock:
                            if self.pending: self.pending['settled']=time.perf_counter()
                        self.program_status()
                except (OSError,http.client.HTTPException) as error:
                    with self.lock:
                        if self.pending:
                            self.pending['settled']=time.perf_counter()
                            self.session.update(active=True,oscillating=True,command_uncertain=True)
                    raise RuntimeError('启动回执未收到，等待主板实际状态；未重发启动命令') from error
                except (RuntimeError,ValueError):
                    with self.lock:
                        if self.pending:
                            self.pending['settled']=time.perf_counter()
                    raise
                with self.lock:self.session.update(parameters=record['parameters'],backup=name)
                return self.snapshot()
            self.session={'id':uuid.uuid4().hex,'epoch':epoch,'active':True,'servo':servo,'field':field,'backup':name,
                'parameters':record['parameters'],'pulse_us':endpoint_pulse(record['parameters'],field),'updates':0,
                'oscillating':action=='oscillate','half_period_s':duration,'sweep_at':time.monotonic(),
                'sweep_position':record['parameters']['neutral'],'sweep_direction':1,'sweep_updates':0}
            try:self.pwm(self.session['pulse_us'],epoch,enable=True)
            except Exception:self.session.update(active=False,oscillating=False);raise
            self.session['sweep_at']=time.monotonic()
            return self.snapshot()
        self.check(payload.get('id'),epoch)
        if self.session['servo'] != servo:raise RuntimeError('调参会话属于另一舵机')
        if action=='heartbeat':
            return self.snapshot()
        if action=='sweep_speed':
            if not self.session.get('oscillating'):raise RuntimeError('请先开始往复摆动')
            return self.program_command('set_speed',session_id=self.session['board_session_id'],half_period_s=duration)
        if self.session.get('oscillating'):
            raise RuntimeError('请先停止往复摆动，再调整或保存限位')
        if action not in ('preview','update'):raise ValueError('不支持的实时调参操作')
        changes=payload.get('parameters')
        if not isinstance(changes,dict) or not changes or set(changes)-set(POSITION_FIELDS):
            raise ValueError('实时位置调整仅接受最小位、中位和最大位')
        bridge=a.ptk
        if bridge is None:raise RuntimeError('请重新开始调参')
        if not bridge.snapshot:raise RuntimeError('参数快照已失效，请重新开启实时调参')
        _,target=patch_frame(bytes.fromhex(bridge.snapshot['raw_frame']),changes)
        if action=='preview':
            started=time.monotonic()
            pulse=position_pulse(self.session['parameters'],target[field])
            try:self.pwm(pulse,epoch)
            except Exception as error:
                self.session['output_error']=str(error)
                raise
            self.session.update(field=field,pulse_us=pulse,requested_parameters=target,
                preview_updates=self.session.get('preview_updates',0)+1,last_preview_ms=round((time.monotonic()-started)*1000))
            return self.snapshot()
        meaningful={k:v for k,v in changes.items() if v!=self.session['parameters'][k]}
        started=time.monotonic()
        try:
            # Begin visible movement immediately; the exact endpoint is held
            # after the verified parameter transaction. No fabricated angle readback.
            self.pwm(position_pulse(self.session['parameters'],target[field]),epoch)
            if meaningful:
                a.transport(a.require_live(),'/api/servo',{'action':'stop','servo':servo})
                def io(url,path,body=None,timeout=10):
                    self.check(payload.get('id'),epoch)
                    return a.transport(url,path,body,timeout=timeout)
                bridge.io=io
                result=bridge.write(meaningful,bridge.snapshot['snapshot_id'],refresh=False)
                try:a.remember_ptk(result['snapshot'])
                except (OSError,RuntimeError,ValueError) as error:
                    raise RuntimeError('舵机写入及独立读回已完成，但主板参数备份失败：'+str(error)) from error
                self.check(payload.get('id'),epoch)
                self.session['parameters']=result['parameters']
                if result.get('backup'):self.session['last_write_backup']=Path(result['backup']).name
            pulse=endpoint_pulse(self.session['parameters'],field)
            try:
                self.pwm(pulse,epoch,enable=bool(meaningful))
            except Exception as error:
                if not meaningful:
                    raise
                self.session.update(active=False,field=field,output_error=str(error))
                try:a.transport(a.require_live(),'/api/servo',{'action':'stop','servo':servo})
                except Exception:pass
                return {'session':self.snapshot(),'snapshot':copy.deepcopy(bridge.snapshot),
                        'parameter_written':True,'output_error':str(error)}
            self.session.update(field=field,pulse_us=pulse,updates=self.session['updates']+1,
                                last_update_ms=round((time.monotonic()-started)*1000))
            return {'session':self.snapshot(),'snapshot':copy.deepcopy(bridge.snapshot),'parameter_written':bool(meaningful)}
        except Exception:
            self.session['active']=False
            try:a.transport(a.require_live(),'/api/servo',{'action':'stop','servo':servo})
            except Exception:pass
            raise
        finally:bridge.io=lambda *args,**kw:a.transport(*args,**kw)
