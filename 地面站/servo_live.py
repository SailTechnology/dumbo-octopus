"""S4 live adjustment: coalesced parameter commits and immediate PWM targets."""
import copy
import time
import uuid
from pathlib import Path
from ptk_bridge import now, patch_frame

POSITION_FIELDS=('min_angle','neutral','max_angle')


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
        self.app=app;self.session=None

    def snapshot(self):
        return copy.deepcopy(self.session or {'active':False})

    def check(self,token,epoch):
        s=self.session
        if not s or not s['active'] or s['id']!=token or s['epoch']!=epoch or self.app.server.stop_epoch!=epoch:
            raise RuntimeError('实时调参已停止，请重新开启')

    def pwm(self,pulse,epoch,*,enable=False):
        if self.app.server.stop_epoch!=epoch:raise RuntimeError('实时调参已被停止请求取消')
        a=self.app;url=a.require_live()
        result=a.transport(url,'/api/servo',{'action':'enable' if enable else 'move','servo':4,'pulse_us':pulse,'lease_ms':1500})
        if result.get('accepted') is not True:raise RuntimeError('主控未受理位置命令')
        if self.app.server.stop_epoch!=epoch:
            a.transport(url,'/api/servo',{'action':'stop','servo':4})
            raise RuntimeError('实时调参已被停止请求取消')

    def stop(self):
        if self.session:self.session['active']=False
        if self.app.source=='live':
            self.app.transport(self.app.require_live(),'/api/servo',{'action':'stop','servo':4})
        return self.snapshot()

    def handle(self,payload):
        a=self.app;action=payload.get('action');epoch=a.server.stop_epoch
        if type(payload.get('servo')) is not int or payload['servo']!=4:raise ValueError('实时调参只接入 S4')
        if action=='stop':return self.stop()
        field=payload.get('field','neutral')
        if field not in POSITION_FIELDS:raise ValueError('请选择最小位、中位或最大位')
        if action=='start':
            a.busy();bridge=a.ptk_bridge();record=bridge.read()
            if not a.board.get('servo_test',{}).get('direct_target_updates'):
                raise RuntimeError('主控需要升级到实时位置控制固件')
            name='ptk_'+time.strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]+'.json'
            bridge._save(name,{'kind':'ptk_parameter_write','device_id':a.device_id,'servo':4,'time':now(),
                'before':record,'changes':{},'verified':True,'session_baseline':True})
            a.remember_ptk(record)
            self.session={'id':uuid.uuid4().hex,'epoch':epoch,'active':True,'field':field,'backup':name,
                'parameters':record['parameters'],'pulse_us':endpoint_pulse(record['parameters'],field),'updates':0}
            try:self.pwm(self.session['pulse_us'],epoch,enable=True)
            except Exception:self.session['active']=False;raise
            return self.snapshot()
        self.check(payload.get('id'),epoch)
        if action=='heartbeat':
            self.pwm(self.session['pulse_us'],epoch)
            return self.snapshot()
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
            except Exception:self.session['active']=False;raise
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
                a.transport(a.require_live(),'/api/servo',{'action':'stop','servo':4})
                def io(url,path,body=None,timeout=10):
                    self.check(payload.get('id'),epoch)
                    return a.transport(url,path,body,timeout=timeout)
                bridge.io=io
                result=bridge.write(meaningful,bridge.snapshot['snapshot_id'],refresh=False)
                a.remember_ptk(result['snapshot'])
                self.check(payload.get('id'),epoch)
                self.session['parameters']=result['parameters']
                self.session['last_write_backup']=Path(result['backup']).name
            pulse=endpoint_pulse(self.session['parameters'],field)
            self.pwm(pulse,epoch,enable=bool(meaningful))
            self.session.update(field=field,pulse_us=pulse,updates=self.session['updates']+1,
                                last_update_ms=round((time.monotonic()-started)*1000))
            return {'session':self.snapshot(),'snapshot':copy.deepcopy(bridge.snapshot)}
        except Exception:
            self.session['active']=False
            try:a.transport(a.require_live(),'/api/servo',{'action':'stop','servo':4})
            except Exception:pass
            raise
        finally:bridge.io=lambda *args,**kw:a.transport(*args,**kw)
