"""Motion draft + observed board state. Never renew a lease in a worker."""
from __future__ import annotations
import copy
import math
import time

NUMERIC_FIELDS = ('frequency_hz frequency_slew_hz_s amplitude_us twist_us bias_us yaw_rate_dps '
                  'kp_roll kd_roll kp_pitch kd_pitch kp_yaw kd_yaw kz_position kz_velocity kz_accel target_roll_deg target_pitch_deg '
                  'slew_us_s ramp_s duration_s').split()


from parameter_contract import defaults, validate
from installation import preserve_hardware


SYMMETRIC_CALIBRATION_FIELDS = ('pwm_half_span_us', 'flap_total_deg')


def motion_wire_config(config, current):
    """Adapt only known optional additions against a fresh board readback."""
    reported = current.get('config')
    if not isinstance(reported, dict):
        raise RuntimeError('主板未回读运动配置，请重新读取后再开始')
    wire = preserve_hardware(config, reported)
    baseline = defaults()
    for key in SYMMETRIC_CALIBRATION_FIELDS:
        if key not in reported:
            if config[key] != baseline[key]:
                raise RuntimeError(f'主板不支持自定义 {key}，请升级至 0.8.3-n8r8 或更新兼容固件；尚未发送运动命令')
            del wire[key]
    return wire


class MotionLink:
    def __init__(self, app):
        self.app = app
        self.observed = {}
        self.received = 0
        self.error = ''
        saved = app.workspace.store.load('motion', defaults())
        if isinstance(saved,dict):
            saved.pop('mount_deg',None) # Installation belongs to board NVS, never to a trial.
        # Add new schema defaults without changing existing channels/calibration.
        if isinstance(saved,dict) and not (set(saved)-set(defaults())):
            saved={**defaults(),**saved}
        self.draft = validate(saved)

    def save(self, config):
        self.draft = validate(config)
        self.app.workspace.store.save('motion', self.draft)
        return {'ok': True, 'draft': copy.deepcopy(self.draft)}

    def mount(self, body=None):
        a=self.app
        url=a.require_live()
        if self.snapshot().get('internal_imu_mount_available') is not True:
            raise RuntimeError('安装方向内部配置需要升级主板至 0.7.16')
        current=a.transport(url,'/api/imu/mount',timeout=2)
        if current.get('device_id')!=a.device_id:
            raise RuntimeError('安装配置设备身份不匹配')
        if body is None:return current
        angles=body.get('angles_deg')
        if set(body)!={'angles_deg','device_id','boot_id'} or not isinstance(angles,list) or len(angles)!=3 or any(
            type(v) not in (int,float) or not math.isfinite(v) or abs(v)>360 for v in angles):
            raise ValueError('安装角需要三个 -360 到 360 度的有限数值')
        if body['device_id']!=current['device_id'] or type(body['boot_id']) is not int or body['boot_id']!=current['boot_id']:
            raise RuntimeError('主板或启动会话已改变，请重新读取安装配置')
        a.busy()
        a.workspace.store.save('imu_mount_backup_'+a.device_id,current)
        payload={'device_id':a.device_id,'boot_id':current['boot_id'],'angles_deg':angles}
        result=a.transport(url,'/api/imu/mount',payload,timeout=3)
        check=a.transport(url,'/api/imu/mount',timeout=2)
        if (result.get('accepted') is not True or check.get('device_id')!=a.device_id or
            check.get('boot_id')!=current['boot_id'] or check.get('saved') is not True or
            any(abs(x-y)>1e-4 for x,y in zip(check.get('angles_deg',[]),angles)) or
            len(check.get('angles_deg',[]))!=3):
            raise RuntimeError('安装配置写入后读回校验失败')
        a.workspace.event('IMU 安装方向已写入主板',detail=str(check['angles_deg']))
        return check

    def poll(self):
        a = self.app
        if a.source != 'live':
            return
        monitor = a.server.monitor
        requested_at=time.perf_counter()
        data = a.transport(monitor.url, '/api/motion', timeout=1.5)
        self.accept(data, monitor, requested_at)

    def accept(self, data, monitor, requested_at=None):
        a = self.app
        if data.get('device_id') != a.device_id or data.get('protocol') != 'dumbo_motion_v1':
            raise RuntimeError('运动接口身份或协议不匹配')
        with a.lock:
            if a.source == 'live' and monitor is a.server.monitor:
                if (data.get('boot_id') == self.observed.get('boot_id') and
                    data.get('server_ms', 0) < self.observed.get('server_ms', 0)):
                    return  # An earlier GET must not overwrite a newer command receipt.
                self.observed, self.received, self.error = copy.deepcopy(data), time.monotonic(), ''
                if data.get('servo_program') is not None:
                    self.app.servo_live.observe(data['servo_program'],requested_at)

    def snapshot(self):
        data = copy.deepcopy(self.observed)
        age = (time.monotonic()-self.received)*1000 if self.received else None
        # A bounded display hold is separate from the strict control gates.
        # Never turn a hardware-invalid pose into a display-valid pose.
        display_age = data.get('pose_age_ms', 999999)+(age if age is not None else 999999)
        display_valid = (self.app.source == 'live' and data.get('pose_valid') is True and display_age < 1000)
        data.update(display_pose_valid=display_valid, display_pose_age_ms=display_age,
                    display_body_rpy_deg=copy.deepcopy(data.get('body_rpy_deg')) if display_valid else None)
        fresh = self.app.source == 'live' and age is not None and age < 2500
        data.update(fresh=fresh, receive_age_ms=age, error=self.error)
        if not fresh or data.get('pose_valid') is not True or display_age>=250:
            data.update(heading_valid=False,target_yaw_deg=None,yaw_error_deg=None,
                        inertial_valid=False,inertial_window_ready=False,mean_az_mps2=None,
                        inertial_vz_mps=None,inertial_z_m=None,vertical_correction_us=None)
        if not fresh:
            data.update(active=None, pwm_enabled=None, pose_valid=False, body_rpy_deg=None,
                        body_rate_dps=None, pulse_us=[None]*5,
                        current_frequency_hz=None, target_frequency_hz=None)
        elif data.get('pose_age_ms', 999999)+age >= 250:
            data.update(pose_valid=False, body_rpy_deg=None, body_rate_dps=None)
        return data

    def command_state(self, monitor, *, need_config=False):
        """新固件复用统一遥测；只在缺少首次能力读回时补一次请求。"""
        session = getattr(self.app, 'board_session', None)
        if session and session.mode == 'new':
            current = self.snapshot()
            board = getattr(self.app, 'board', None) or {}
            if (current.get('fresh') and current.get('device_id') == self.app.device_id
                    and current.get('boot_id') == board.get('boot_id')
                    and (not need_config or isinstance(current.get('config'), dict))):
                return current
        current = self.app.transport(monitor.url, '/api/motion', timeout=1.5)
        self.accept(current, monitor)
        return current

    def command(self, body):
        a = self.app
        action = body.get('action')
        if action not in ('start', 'pool_trial_start', 'pool_trial_stop', 'heartbeat', 'set_frequency', 'stop'):
            raise ValueError('不支持的运动命令')
        if a.source != 'live':
            raise RuntimeError('请先连接主板；离线预演不会发送运动命令')
        monitor = a.server.monitor
        if action in ('start', 'pool_trial_start'):
            a.yield_manual_for_takeover()
            a.busy()
            config = validate(body.get('config'))
            # Fresh identity/boot binding; do not replace a stale client's boot ID.
            current = self.command_state(monitor, need_config=True)
            if type(body.get('boot_id')) is not int or body['boot_id'] != current.get('boot_id'):
                raise RuntimeError('主板已重启或状态过期，请刷新后重新开始')
            legacy=set('stabilize autonomous inertial_assist frequency_hz amplitude_us twist_us bias_us yaw_rate_dps kp_roll kd_roll kp_pitch kd_pitch kp_yaw kd_yaw kz_position kz_velocity kz_accel target_roll_deg target_pitch_deg frequency_slew_hz_s slew_us_s ramp_s duration_s channel direction center_us'.split())
            if any(config[k]!=defaults()[k] for k in set(config)-legacy):
                if current.get('parameter_schema')!=1:raise RuntimeError('所选算法或偏移需要 0.8.0 主板固件')
            if current.get('unrestricted_motion_available') is not True:
                raise RuntimeError('请升级至 0.7.7，当前固件尚未开放手动结束模式')
            if config['stabilize'] and current.get('heading_hold_available') is not True:
                raise RuntimeError('本版姿态自稳包含航向保持，请先升级主板至 0.7.16')
            if config['inertial_assist'] and current.get('inertial_assist_available') is not True:
                raise RuntimeError('1 秒窗口惯性稳态辅助需要主板固件 0.7.16')
            if 4 in config['channel'] and current.get('five_channel_mapping_available') is not True:
                raise RuntimeError('使用 S4 作为鳍轴需要升级主板至 0.7.9')
            if (config['target_roll_deg'] or config['target_pitch_deg']) and current.get('attitude_targets_available') is not True:
                raise RuntimeError('主板固件不支持姿态目标角，请升级至 0.7.2')
            payload = {k: body[k] for k in ('action', 'boot_id')}
            wire=motion_wire_config(config, current)
            if current.get('internal_imu_mount_available') is not True:
                wire['mount_deg']=copy.deepcopy(current.get('config',{}).get('mount_deg',[0,0,0]))
            payload.update(config=wire)
            if action == 'pool_trial_start':
                trial_id=body.get('trial_id')
                if type(trial_id) is not int or trial_id not in (1, 2, 3, 4):
                    raise ValueError('池试编号必须为 1、2、3 或 4')
                if not config['stabilize'] or not config['depth_hold'] or not config['autonomous']:
                    raise ValueError('池试要求启用姿态稳定、深度保持和板载自主运行')
                if config['controller_id']!=3 and abs(config['depth_kp_us_per_m']) < 1e-3:
                    raise ValueError('池试需要非零深度比例增益；当前配置无法跟踪上下目标或抑制前进时的深度漂移')
                config['yaw_rate_dps']=0.0
                payload['config']['yaw_rate_dps']=0.0
                payload['trial_id']=trial_id
                if trial_id==3:
                    forces=body.get('forward_force_demands_n')
                    if (not isinstance(forces,list) or len(forces)!=2 or
                        any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=10 for v in forces) or
                        not forces[0]<forces[1]):
                        raise ValueError('前进推力必须是递增的两个有效需求')
                    payload['forward_force_demands_n']=forces
        elif action in ('heartbeat', 'set_frequency'):
            if any(type(body.get(k)) is not int or not 0 < body[k] <= 0xffffffff for k in ('boot_id', 'session_id')):
                raise ValueError('运动会话标识无效')
            payload = {k: body[k] for k in ('action', 'boot_id', 'session_id')}
            if action == 'set_frequency':
                target = body.get('frequency_hz')
                if type(target) not in (int, float) or not math.isfinite(target) or target<=0:
                    raise ValueError('目标频率必须是大于 0 的有限数值')
                current = self.command_state(monitor)
                if current.get('active') is not True:
                    raise RuntimeError('需要新鲜的运行会话才能调频')
                if current.get('variable_frequency_available') is not True:
                    raise RuntimeError('当前固件不支持运行中变频，请升级至 0.7.1 或更高版本')
                if any(body[k] != current.get(k) for k in ('boot_id', 'session_id')):
                    raise RuntimeError('调频会话已过期，请使用当前运行会话')
                payload['frequency_hz'] = target
        elif action in ('stop','pool_trial_stop'):
            payload = {'action': 'stop'}
        # No retry, and no background renewal after browser close/disconnect.
        result = a.transport(monitor.url, '/api/motion', payload, timeout=1.5)
        if result.get('accepted') is not True:
            raise RuntimeError('主板未接受运动命令')
        if result.get('protocol') == 'dumbo_motion_v1':
            self.accept(result, monitor)
        else:
            # 快通道回执只证明命令完成，不伪造新会话号或刷新旧姿态年龄。
            control = result.get('control') or {}
            receipt = result.get('receipt') or {}
            if (control.get('protocol') != 'dumbo_control_v1'
                    or result.get('device_id') != a.device_id
                    or (action != 'stop' and result.get('boot_id') != body.get('boot_id'))
                    or receipt.get('phase') != 'completed'
                    or receipt.get('accepted') is not True):
                raise RuntimeError('运动命令回执身份或执行状态不符')
            if action == 'stop' and control.get('pwm_enabled') is not False:
                raise RuntimeError('主板尚未确认全部 PWM 停止')
            result = {**result, 'motion_state_pending': True}
        if action in ('start','pool_trial_start'):
            self.save(config)
            a.workspace.event('板载池试启动命令已完成' if action=='pool_trial_start' else '板载运动启动命令已完成',
                              detail='20 s 放置后捕获深度并执行；任务在主板上运行')
        elif action == 'stop':
            a.workspace.event('发生器与全部 PWM 已停止')
        elif action == 'set_frequency':
            a.workspace.event('发生器目标频率已更新', detail=f"会话 {body['session_id']}；目标 {target:g} Hz")
        return result
