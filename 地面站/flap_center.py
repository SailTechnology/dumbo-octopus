"""Explicit one-button endstop search. No hardware command at construction."""
import copy
import math
import threading
import time


def position_at_pulse(p, pulse):
    low, high = p['min_pulse_us'], p['max_pulse_us']
    if p['inversion']: pulse = low+high-pulse
    mid = (low+high)/2
    if pulse < mid:
        return p['neutral']+(pulse-mid)*(p['neutral']-p['min_angle'])/(mid-low)
    return p['neutral']+(pulse-mid)*(p['max_angle']-p['neutral'])/(high-mid)


def center_from_contacts(p, contacts):
    lo, hi = sorted(contacts)
    if hi-lo < 100:
        raise RuntimeError('两次接触点过近，不能确认两侧机械限位')
    neutral = round((position_at_pulse(p, lo)+position_at_pulse(p, hi))/2)
    if not p['min_angle'] < neutral < p['max_angle']:
        raise RuntimeError('估计中点超出有效位置范围')
    return neutral


class FlapCenter:
    def __init__(self, app):
        self.app = app
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.status = {'active': False, 'phase': 'idle', 'message': '未开始自动找中'}

    def snapshot(self):
        with self.lock:return copy.deepcopy(self.status)

    def update(self, **kw):
        with self.lock:self.status.update(kw)

    def check(self):
        if self.cancel.is_set() or self.app.stop.is_set() or self.app.server.stop_epoch != self.epoch:
            raise RuntimeError('自动找中已取消')
        if time.monotonic()-self.started > 120:
            raise RuntimeError('自动找中超过 120 秒，已停止')

    def io(self, path, payload=None):
        with self.app.server.gcs_control:
            self.check()
            return self.app.transport(self.url, path, payload, timeout=.7)

    def read_status(self):
        d = self.io('/api/status')
        if d.get('device_id') != self.device or d.get('uptime_ms', 0) < self.uptime:
            raise RuntimeError('主板身份或启动会话已改变')
        self.uptime = d['uptime_ms']
        s = d['servo_test']
        sample = d['power']['channels'][self.servo]
        self.last_sample_ms = sample.get('updated_ms')
        current = sample.get('current_a')
        # The board changes S0/S3 from 500 ms idle sampling to 100 ms guarded
        # sampling when a probe starts. Mirror that transition window here;
        # otherwise the first 160 ms step rejects the last valid idle sample
        # before the board has had time to publish a fresh one.
        grace_ms = s.get('probe_startup_grace_ms', 350)
        probe_started = getattr(self, 'probe_started_monotonic', None)
        in_grace = probe_started is not None and time.monotonic()-probe_started <= grace_ms/1000
        # The pre-probe baseline is taken while channels are still sampled at
        # their 500 ms idle cadence. Only a running probe needs 250 ms data.
        max_age = 250 if s.get('enabled') and not in_grace else 1000
        age = sample.get('age_ms', 9999)
        if not sample.get('valid') or age > max_age or type(current) not in (float,int) or not math.isfinite(current):
            raise RuntimeError(f'电流采样无效，停止找中（valid={sample.get("valid")}，age={age} ms，上限={max_age} ms）')
        self.update(current_a=current)
        if s.get('enabled') and s.get('servo') != self.servo:
            raise RuntimeError('PWM 通道已被其他操作改变')
        return s, abs(current)

    def probe(self, pulse, enable=False):
        r = self.io('/api/servo', {'servo': self.servo, 'action': 'enable' if enable else 'move',
            'pulse_us': pulse, 'probe': True, 'lease_ms': 2200, 'contact_current_a': self.threshold})
        if r.get('accepted') is not True:raise RuntimeError('探测指令未确认')
        if enable:self.probe_started_monotonic=time.monotonic()
        self.pulse = pulse
        self.update(pulse_us=pulse)

    def stop_pwm(self):
        r = self.app.transport(self.url, '/api/servo', {'servo': self.servo, 'action': 'stop'}, timeout=.7)
        if r.get('accepted') is not True:raise RuntimeError('停止 PWM 未确认')

    def wait_low_current(self):
        """Do not re-enable while the retained hard-limit sample is still high."""
        last_stamp=None; low=0; deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            s,current=self.read_status()
            stamp=getattr(self,'last_sample_ms',None)
            if stamp!=last_stamp:
                last_stamp=stamp
                low=low+1 if current<.25 else 0
            if low>=2:return
            if self.cancel.wait(.12):self.check()
        raise RuntimeError('限位停止后电流未回落到安全空闲值，未重新启用 PWM')

    def wait_step(self):
        if self.cancel.wait(.12):self.check()
        return self.read_status()[0]

    def seek(self, sign, bound):
        while True:
            s = self.wait_step()
            if not s.get('enabled'):
                if s.get('reason') in ('servo_probe_contact','servo_probe_hard_limit'):return self.pulse
                raise RuntimeError('探测输出已停止：'+s.get('reason','未知'))
            target = max(bound, self.pulse-100) if sign < 0 else min(bound, self.pulse+100)
            if target == self.pulse:
                # Allow two distinct current samples at the last command.
                for _ in range(3):
                    try:self.probe(self.pulse)
                    except RuntimeError:
                        s=self.read_status()[0]
                        if not s.get('enabled') and s.get('reason') in ('servo_probe_contact','servo_probe_hard_limit'):return self.pulse
                        raise
                    s = self.wait_step()
                    if not s.get('enabled'):
                        if s.get('reason') in ('servo_probe_contact','servo_probe_hard_limit'):return self.pulse
                        raise RuntimeError('探测异常：'+s.get('reason','未知'))
                raise RuntimeError('已到现有脉宽边界，未检测到机械限位；未改中位')
            try:self.probe(target)
            except RuntimeError:
                s=self.read_status()[0]
                if not s.get('enabled') and s.get('reason') in ('servo_probe_contact','servo_probe_hard_limit'):return self.pulse
                raise

    def move_to(self, target, restart=False):
        while self.pulse != target:
            step = max(-100,min(100,target-self.pulse))
            self.probe(self.pulse+step,enable=restart)
            restart=False
            s=self.wait_step()
            if not s.get('enabled'):raise RuntimeError('回中途中电流或超时异常：'+s.get('reason','未知'))

    def start(self, servo):
        a=self.app
        if type(servo) is not int or not 0<=servo<5:raise ValueError('请选择 flap 舵机')
        if 'flap' not in a.workspace.servos['channels'][servo]['label'].lower():
            raise ValueError('自动找中只对名称包含 Flap 的拍动舵机开放')
        a.busy();self.url=a.require_live();self.device=a.device_id
        if not a.board.get('servo_test',{}).get('endstop_probe_supported'):
            raise RuntimeError('自动碰限位找中需要主板固件 0.7.18')
        if a.board.get('servo_pwm_enabled'):raise RuntimeError('请先停止全部 PWM')
        self.bridge=a.ptk_bridge(servo)
        record=self.bridge.read();a.remember_ptk(record)
        p=record['parameters']
        if not 0<p['min_pulse_us']<p['max_pulse_us']<=4096:raise RuntimeError('脉宽范围无效')
        self.parameters=copy.deepcopy(p);self.servo=servo;self.epoch=a.server.stop_epoch
        self.uptime=a.board['uptime_ms'];self.started=time.monotonic();self.cancel.clear()
        self.pulse=round((p['min_pulse_us']+p['max_pulse_us'])/2)
        # Provisional low-current detection, deliberately separate from 3 A runtime protection.
        self.threshold=.35
        self.update(active=True,servo=servo,phase='starting',message='正在备份并建立中位电流基线',result=None)
        threading.Thread(target=self.run,daemon=True).start()
        return self.snapshot()

    def run(self):
        a=self.app;result=None
        try:
            with a.server.gcs_control:
                _,idle=self.read_status()
                if idle>=.2:raise RuntimeError('静止电流偏高，未开始探测')
                self.probe(self.pulse,True)
            # Three fresh guarded intervals establish a moving/holding baseline.
            for _ in range(3):
                with a.server.gcs_control:self.probe(self.pulse)
                s=self.wait_step()
                if not s.get('enabled'):raise RuntimeError('起始中位电流异常，未开始找限位')
            with a.server.gcs_control:
                _,base=self.read_status();self.threshold=min(.8,max(.35,base+.25))
                self.update(phase='left',message='慢速探测第一侧限位',contact_current_a=self.threshold)
            left=self.seek(-1,self.parameters['min_pulse_us'])
            self.update(phase='right',message='已检测第一侧，慢速探测另一侧',first_contact_us=left)
            # Release contact in the opposite direction with short steps.
            self.wait_low_current()
            self.probe(min(self.parameters['max_pulse_us'],left+200),True)
            s=self.wait_step()
            if not s.get('enabled'):raise RuntimeError('离开第一侧限位失败')
            right=self.seek(1,self.parameters['max_pulse_us'])
            neutral=center_from_contacts(self.parameters,[left,right])
            target=round((left+right)/2)
            self.update(phase='centering',message='已找到两侧，正在返回估计机械中点',second_contact_us=right)
            self.wait_low_current()
            self.probe(max(left,right-200),True)
            self.move_to(target)
            with a.server.gcs_control:
                self.stop_pwm();self.check()
                self.update(phase='saving',message='回中完成，备份并保存新中位参数')
                original_io=self.bridge.io
                def checked_io(url,path,body=None,timeout=10):
                    self.check();return a.transport(url,path,body,timeout=timeout)
                self.bridge.io=checked_io
                try:
                    result=self.bridge.write({'neutral':neutral},self.bridge.snapshot['snapshot_id'])
                    a.remember_ptk(result['snapshot'])
                finally:self.bridge.io=original_io
                # The newly stored internal neutral corresponds to the midpoint PWM.
                self.pulse=round((self.parameters['min_pulse_us']+self.parameters['max_pulse_us'])/2)
                self.wait_low_current()
                self.probe(self.pulse,True)
            for _ in range(3):
                s=self.wait_step()
                if not s.get('enabled'):raise RuntimeError('中位已保存，但回中保持异常')
                with a.server.gcs_control:self.probe(self.pulse)
            self.update(phase='complete',message='自动找中完成，新中位已独立读回；PWM 已停止',
                result={'neutral':neutral,'contacts_us':[left,right],'snapshot':result['snapshot']})
        except Exception as e:
            self.update(phase='cancelled' if self.cancel.is_set() else 'failed',
                message=str(e)+('；新中位已写入，请读回核对' if result else ''),
                parameter_written=bool(result))
        finally:
            try:
                with a.server.gcs_control:self.stop_pwm()
            except Exception as e:self.update(phase='failed',message='停止未确认：'+str(e)+'；主板探测超时将停 PWM')
            self.update(active=False)
