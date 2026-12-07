"""Motion draft + observed board state. Never renew a lease in a worker."""
from __future__ import annotations
import copy
import math
import time

LIMITS = {'frequency_hz': (.1, 1.5), 'frequency_slew_hz_s': (.05, 1), 'amplitude_us': (0, 80), 'twist_us': (0, 60),
          'bias_us': (-40, 40), 'yaw_rate_dps': (-30, 30), 'kp_roll': (-3, 3),
          'kd_roll': (-2, 2), 'kp_pitch': (-3, 3), 'kd_pitch': (-2, 2),
          'kd_yaw': (-2, 2), 'target_roll_deg': (-20, 20), 'target_pitch_deg': (-20, 20),
          'slew_us_s': (10, 300), 'ramp_s': (1, 10), 'duration_s': (1, 60)}


def defaults():
    return dict(stabilize=False, autonomous=False, target_roll_deg=0, target_pitch_deg=0,
                frequency_hz=.5, frequency_slew_hz_s=.25, amplitude_us=20, twist_us=10,
                bias_us=0, yaw_rate_dps=0, kp_roll=.8, kd_roll=.25, kp_pitch=.8,
                kd_pitch=.25, kd_yaw=.25, slew_us_s=150, ramp_s=2, duration_s=15,
                channel=[0, 1, 2, 3], direction=[1, 1, 1, 1],
                center_us=[1500]*5, mount_deg=[0, 0, 0])


def validate(data):
    if not isinstance(data, dict) or set(data) != set(defaults()):
        raise ValueError('运动配置字段不完整或含未知字段')
    for key, (lo, hi) in LIMITS.items():
        v = data[key]
        if type(v) not in (int, float) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError(f'{key} 需要 {lo}～{hi} 范围的有限数值')
    if type(data['stabilize']) is not bool:
        raise ValueError('姿态辅助开关无效')
    if type(data['autonomous']) is not bool or (data['autonomous'] and not data['stabilize']):
        raise ValueError('入水限时自稳必须启用姿态控制')
    for key, length in [('channel', 4), ('direction', 4), ('center_us', 5), ('mount_deg', 3)]:
        if not isinstance(data[key], list) or len(data[key]) != length:
            raise ValueError(f'{key} 长度无效')
    if any(type(x) is not int for x in data['channel']) or sorted(data['channel']) != list(range(4)):
        raise ValueError('A1/B1/A2/B2必须分别对应 S0～S3，不可重复')
    if any(type(x) is not int or x not in (-1, 1) for x in data['direction']):
        raise ValueError('舵机方向只能为 +1 或 -1')
    if any(type(x) is not int or not 1450 <= x <= 1550 for x in data['center_us']):
        raise ValueError('调试中位应在 1450～1550 μs')
    if any(type(x) not in (int, float) or not math.isfinite(x) or not -180 <= x <= 180 for x in data['mount_deg']):
        raise ValueError('安装旋转角无效')
    return copy.deepcopy(data)


class MotionLink:
    def __init__(self, app):
        self.app = app
        self.observed = {}
        self.received = 0
        self.error = ''
        saved = app.workspace.store.load('motion', defaults())
        # Migrate known older drafts without changing mapping or opting into autonomy.
        new_fields = {'autonomous', 'target_roll_deg', 'target_pitch_deg'}
        old_schemas = [set(defaults())-new_fields, set(defaults())-new_fields-{'frequency_slew_hz_s'},
                       set(defaults())-{'frequency_slew_hz_s'}]
        if isinstance(saved, dict) and set(saved) in old_schemas:
            saved = {**defaults(), **saved}
        self.draft = validate(saved)

    def save(self, config):
        self.draft = validate(config)
        self.app.workspace.store.save('motion', self.draft)
        return {'ok': True, 'draft': copy.deepcopy(self.draft)}

    def poll(self):
        a = self.app
        if a.source != 'live':
            return
        monitor = a.server.monitor
        data = a.transport(monitor.url, '/api/motion', timeout=.6)
        self.accept(data, monitor)

    def accept(self, data, monitor):
        a = self.app
        if data.get('device_id') != a.device_id or data.get('protocol') != 'dumbo_motion_v1':
            raise RuntimeError('运动接口身份或协议不匹配')
        with a.lock:
            if a.source == 'live' and monitor is a.server.monitor:
                if (data.get('boot_id') == self.observed.get('boot_id') and
                    data.get('server_ms', 0) < self.observed.get('server_ms', 0)):
                    return  # An earlier GET must not overwrite a newer command receipt.
                self.observed, self.received, self.error = copy.deepcopy(data), time.monotonic(), ''

    def snapshot(self):
        data = copy.deepcopy(self.observed)
        age = (time.monotonic()-self.received)*1000 if self.received else None
        fresh = self.app.source == 'live' and age is not None and age < 600
        data.update(fresh=fresh, receive_age_ms=age, error=self.error)
        if not fresh:
            data.update(active=None, pwm_enabled=None, pose_valid=False, body_rpy_deg=None,
                        body_rate_dps=None, pulse_us=[None]*5,
                        current_frequency_hz=None, target_frequency_hz=None)
        elif data.get('pose_age_ms', 999999)+age >= 250:
            data.update(pose_valid=False, body_rpy_deg=None, body_rate_dps=None)
        return data

    def command(self, body):
        a = self.app
        action = body.get('action')
        if action not in ('start', 'heartbeat', 'set_frequency', 'stop'):
            raise ValueError('不支持的运动命令')
        if a.source != 'live':
            raise RuntimeError('请先连接主板；离线预演不会发送运动命令')
        monitor = a.server.monitor
        if action == 'start':
            a.busy()
            config = validate(body.get('config'))
            if body.get('mapping_confirmed') is not True:
                raise ValueError('先核对通道、方向和中位')
            if config['stabilize'] and body.get('attitude_confirmed') is not True:
                raise ValueError('先核对安装外参与姿态修正方向')
            if config['autonomous'] and body.get('autonomous_confirmed') is not True:
                raise ValueError('需明确确认入水限时自稳在失联和关闭页面后仍继续运行')
            # Fresh identity/boot binding; do not replace a stale client's boot ID.
            current = a.transport(monitor.url, '/api/motion', timeout=.6)
            self.accept(current, monitor)
            if type(body.get('boot_id')) is not int or body['boot_id'] != current.get('boot_id'):
                raise RuntimeError('主板已重启或状态过期，请刷新后重新开始')
            if config['autonomous'] and current.get('autonomous_stabilize_available') is not True:
                raise RuntimeError('主板固件不支持入水限时自稳，请升级至 0.7.2')
            if (config['target_roll_deg'] or config['target_pitch_deg']) and current.get('attitude_targets_available') is not True:
                raise RuntimeError('主板固件不支持姿态目标角，请升级至 0.7.2')
            payload = {k: body[k] for k in ('action', 'boot_id', 'mapping_confirmed')}
            payload.update(config=config, attitude_confirmed=body.get('attitude_confirmed') is True)
            payload['autonomous_confirmed'] = body.get('autonomous_confirmed') is True
        elif action in ('heartbeat', 'set_frequency'):
            if any(type(body.get(k)) is not int or not 0 < body[k] <= 0xffffffff for k in ('boot_id', 'session_id')):
                raise ValueError('运动会话标识无效')
            payload = {k: body[k] for k in ('action', 'boot_id', 'session_id')}
            if action == 'set_frequency':
                target = body.get('frequency_hz')
                if type(target) not in (int, float) or not math.isfinite(target) or not .1 <= target <= 1.5:
                    raise ValueError('目标频率需要 0.1～1.5 Hz 范围的有限数值')
                current = self.snapshot()
                if not current['fresh'] or current.get('active') is not True:
                    raise RuntimeError('需要新鲜的运行会话才能调频')
                if current.get('variable_frequency_available') is not True:
                    raise RuntimeError('当前固件不支持运行中变频，请升级至 0.7.1 或更高版本')
                if any(body[k] != current.get(k) for k in ('boot_id', 'session_id')):
                    raise RuntimeError('调频会话已过期，请使用当前运行会话')
                payload['frequency_hz'] = target
        else:
            payload = {'action': 'stop'}
        # No retry, and no background renewal after browser close/disconnect.
        result = a.transport(monitor.url, '/api/motion', payload, timeout=.6)
        self.accept(result, monitor)
        if result.get('accepted') is not True:
            raise RuntimeError('主板未接受运动命令')
        if action == 'start':
            self.save(config)
            mode = '入水限时自稳' if config['autonomous'] else '通信续租试验'
            a.workspace.event('板载运动已开始', detail=f"{mode}；会话 {result.get('session_id')}；限时 {config['duration_s']} 秒")
        elif action == 'stop':
            a.workspace.event('发生器与全部 PWM 已停止')
        elif action == 'set_frequency':
            a.workspace.event('发生器目标频率已更新', detail=f"会话 {body['session_id']}；目标 {target:g} Hz")
        return result
