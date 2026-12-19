"""Dumbo ground station: local workspaces, telemetry and explicit read-only PTK I/O."""
from __future__ import annotations

import copy
import csv
import io
import json
import math
from pathlib import Path
import re
import threading
import time
import uuid
from datetime import datetime, timezone

APP_ID = 'dumbo-ground-station-v1'
VERSION = '1.2.18-k4b-direct'
FIELDS = {
    'neutral': ('中位', '位置计数', 0, 4096),
    'min_angle': ('最小位置', '位置计数', 0, 4096),
    'max_angle': ('最大位置', '位置计数', 0, 4096),
    'min_pulse_us': ('最小脉宽', 'μs', 0, 4096),
    'max_pulse_us': ('最大脉宽', 'μs', 0, 4096),
    'gain': ('增益', '', 0, 255),
    'damping': ('阻尼', '', 0, 255),
    'deadband': ('死区', '原厂值', 0, 13),
    'soft_start': ('软启动', '原厂值', 0, 255),
    'max_power': ('最大功率', '参数值', 0, 150),
    'stall_time_ms': ('堵转时间', 'ms', 0, 20000),
    'stall_power': ('堵转功率', '原厂值', 0, 15),
    'inversion': ('反向', '0 / 1', 0, 1),
}
ACTIONS = ('waypoint', 'hold', 'observe', 'grasp', 'surface')


def stamp():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def finite(value, label, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{label}应为 {low}～{high} 的有限数值')
    return value


def text_value(value, label, limit=120):
    if not isinstance(value, str) or not value.strip() or len(value) > limit:
        raise ValueError(f'{label}需为 1～{limit} 字符')
    return value.strip()


def servo_defaults():
    return {'schema': 1, 'kind': 'servo_draft', 'channels': [
        {'id': i, 'label': f'舵机 {i+1}', 'role': '', 'parameters': dict.fromkeys(FIELDS)} for i in range(5)]}


def validate_servos(data):
    if not isinstance(data, dict) or data.get('schema') != 1 or data.get('kind') != 'servo_draft':
        raise ValueError('请选择地面站舵机草稿文件')
    rows = data.get('channels')
    if not isinstance(rows, list) or len(rows) != 5:
        raise ValueError('需要 S0～S4 五个独立通道')
    clean = servo_defaults()
    for i, row in enumerate(rows):
        if not isinstance(row, dict) or type(row.get('id')) is not int or row['id'] != i:
            raise ValueError('通道必须按 S0～S4 排列')
        params = row.get('parameters')
        if not isinstance(params, dict) or set(params) != set(FIELDS):
            raise ValueError('舵机参数字段不完整或含未知字段')
        for key, value in params.items():
            if value is not None:
                finite(value, FIELDS[key][0], FIELDS[key][2], FIELDS[key][3])
                if type(value) is not int:
                    raise ValueError('舵机原厂参数必须为整数')
        for lo, hi in [('min_angle', 'max_angle'), ('min_pulse_us', 'max_pulse_us')]:
            if params[lo] is not None and params[hi] is not None and params[lo] >= params[hi]:
                raise ValueError('最小值必须小于最大值')
        if params['stall_time_ms'] is not None and params['stall_time_ms'] % 100:
            raise ValueError('整块协议的堵转时间步长为 100 ms')
        role = row.get('role', '')
        if not isinstance(role, str) or len(role) > 60:
            raise ValueError('通道角色最多 60 字符')
        clean['channels'][i] = {'id': i, 'label': text_value(row.get('label'), '通道名称', 30),
                                'role': role, 'parameters': copy.deepcopy(params)}
    return clean


def mission_defaults():
    return {'schema': 1, 'kind': 'local_mission', 'name': '水池观测任务',
            'frame': 'local_xy_depth', 'origin': '场地原点；X/Y 方向由操作者登记，深度向下为正',
            'limits': {'x_min': -3, 'x_max': 3, 'y_min': -2, 'y_max': 2, 'max_depth_m': 2, 'max_speed_mps': .3},
            'points': []}


def validate_mission(data):
    if not isinstance(data, dict) or data.get('schema') != 1 or data.get('kind') != 'local_mission' or data.get('frame') != 'local_xy_depth':
        raise ValueError('仅支持场地 X/Y + 正向深度的地面站任务文件')
    name = text_value(data.get('name'), '任务名', 80)
    origin = text_value(data.get('origin'), '坐标说明', 240)
    limits = data.get('limits', {})
    keys = ('x_min', 'x_max', 'y_min', 'y_max', 'max_depth_m', 'max_speed_mps')
    if not isinstance(limits, dict) or set(limits) != set(keys):
        raise ValueError('场地边界字段不完整')
    for key in keys:
        finite(limits[key], key, -1000 if key in keys[:4] else .01, 1000 if key in keys[:4] else 100)
    if limits['x_min'] >= limits['x_max'] or limits['y_min'] >= limits['y_max']:
        raise ValueError('场地边界最小值应小于最大值')
    points = data.get('points')
    if not isinstance(points, list):
        raise ValueError('任务节点应为列表')
    clean = []
    ids = set()
    for row in points:
        if not isinstance(row, dict) or row.get('action') not in ACTIONS:
            raise ValueError('任务动作无效')
        key = text_value(row.get('id'), '节点 ID', 40)
        if key in ids:
            raise ValueError('任务节点 ID 重复')
        ids.add(key)
        clean.append({'id': key, 'action': row['action'],
                      'x': finite(row.get('x'), 'X', limits['x_min'], limits['x_max']),
                      'y': finite(row.get('y'), 'Y', limits['y_min'], limits['y_max']),
                      'depth_m': finite(row.get('depth_m'), '深度', 0, limits['max_depth_m']),
                      'speed_mps': finite(row.get('speed_mps'), '速度', .01, limits['max_speed_mps']),
                      'heading_deg': None if row.get('heading_deg') is None else finite(row['heading_deg'], '航向角', -360, 360),
                      'hold_s': finite(row.get('hold_s'), '停留时间', 0, math.inf)})
        if row['action'] == 'surface' and row['depth_m'] != 0:
            raise ValueError('上浮节点的目标深度必须为 0')
    return {'schema': 1, 'kind': 'local_mission', 'name': name, 'origin': origin,
            'frame': 'local_xy_depth', 'limits': copy.deepcopy(limits), 'points': clean}


def mission_metrics(mission):
    distance = duration = 0
    previous = None
    for point in mission['points']:
        if previous is not None:
            leg = math.sqrt(sum((point[k]-previous[k])**2 for k in ('x', 'y', 'depth_m')))
            distance += leg
            duration += leg / point['speed_mps']
        duration += point['hold_s']
        previous = point
    return {'distance_m': round(distance, 3), 'duration_s': round(duration, 1),
            'max_depth_m': max((x['depth_m'] for x in mission['points']), default=0),
            'note': '从首节点起算；不包含当前位置到首节点、加减速与动作执行时间'}


class Store:
    def __init__(self, root):
        self.root = Path(root)
        self.lock = threading.RLock()

    def load(self, name, fallback):
        try:
            return json.loads((self.root / f'{name}.json').read_text(encoding='utf-8'))
        except FileNotFoundError:
            return copy.deepcopy(fallback)
        except (ValueError, OSError) as error:
            raise RuntimeError(f'配置读取失败，原文件已保留：{self.root / (name + ".json")}') from error

    def save(self, name, data):
        with self.lock:
            self.root.mkdir(parents=True, exist_ok=True)
            target = self.root / f'{name}.json'
            if target.exists():
                backup = self.root / 'revisions'
                backup.mkdir(exist_ok=True)
                (backup / f'{name}_{time.time_ns()}.json').write_bytes(target.read_bytes())
            temp = target.with_suffix('.tmp')
            temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
            temp.replace(target)


class Workspace:
    def __init__(self, root):
        self.store = Store(root)
        self.servos = validate_servos(self.store.load('servos', servo_defaults()))
        self.mission = validate_mission(self.store.load('mission', mission_defaults()))
        self.layout = self.store.load('layout', {'schema': 1, 'origin': '统一场地世界系；X/Y 按独立测量登记，Z 向上',
            'bounds': {'x_min': -3, 'x_max': 3, 'y_min': -2, 'y_max': 2},
            'robot_position_m': [0, 0, 0], 'robot_yaw_deg': 0, 'snap_m': .1})
        self.lock = threading.RLock()
        self.events = []
        self.recorder = None
        self.record_name = None
        self.record_count = 0
        self.record_source = None
        self.record_started = 0
        self.replay = None
        self.replay_times = []
        self.replay_context = None
        self.replay_source = None
        self.replay_offset = 0
        self.replay_wall = 0
        self.replay_duration = 0
        self.replay_playing = False
        self.replay_speed = 1
        self.replay_index = 0
        self.event('工作区就绪', 'info', '未连接设备；连接后显示真实回读数据')

    def event(self, title, level='info', detail=''):
        with self.lock:
            self.events.insert(0, {'time': stamp(), 'title': title, 'level': level, 'detail': detail})
            self.events = self.events[:300]

    def save_servos(self, data):
        clean = validate_servos(data)
        with self.lock:
            self.store.save('servos', clean)
            self.servos = clean
        self.event('舵机草稿已保存', detail='本机保存；未下发舵机')
        return clean

    def save_mission(self, data):
        clean = validate_mission(data)
        with self.lock:
            self.store.save('mission', clean)
            self.mission = clean
        self.event('任务已保存', detail=f"{len(clean['points'])} 个节点；未上传主控")
        return {'mission': clean, 'metrics': mission_metrics(clean)}

    @staticmethod
    def validate_layout(data):
        if not isinstance(data, dict) or data.get('schema') != 1:
            raise ValueError('场地布置格式无效')
        bounds = data.get('bounds')
        if not isinstance(bounds, dict) or set(bounds) != {'x_min','x_max','y_min','y_max'}:
            raise ValueError('场地边界不完整')
        for key, value in bounds.items():
            finite(value, '场地边界', -1000, 1000)
        if bounds['x_min'] >= bounds['x_max'] or bounds['y_min'] >= bounds['y_max']:
            raise ValueError('场地边界最小值需小于最大值')
        position = data.get('robot_position_m')
        if not isinstance(position, list) or len(position) != 3:
            raise ValueError('机器人参考位置需要三个分量')
        for value in position:
            finite(value, '机器人可视化参考位置', -1000, 1000)
        finite(data.get('robot_yaw_deg'), '机器人预览朝向', -360, 360)
        finite(data.get('snap_m'), '拖动吸附间距', .001, 1)
        result = {'schema': 1, 'origin': text_value(data.get('origin'), '场地原点与方向说明', 240),
                'bounds': copy.deepcopy(bounds), 'robot_position_m': copy.deepcopy(position),
                'robot_yaw_deg': data['robot_yaw_deg'], 'snap_m': data['snap_m']}
        if 'pool_dimensions_m' in data:
            dimensions=data['pool_dimensions_m']
            if not isinstance(dimensions,list) or len(dimensions)!=3:raise ValueError('水池尺寸需要长、宽、深三个值')
            for value in dimensions:finite(value,'水池尺寸',.01,1000)
            result['pool_dimensions_m']=list(dimensions)
        if 'water_surface_z_m' in data:
            result['water_surface_z_m']=finite(data['water_surface_z_m'],'水面高度',-1000,1000)
        return result

    def records(self):
        root = self.store.root / 'records'
        if not root.exists():
            return []
        return [{'name': p.name, 'bytes': p.stat().st_size} for p in sorted(root.glob('*.jsonl'), reverse=True)[:80]]

    def record_start(self, source, context=None):
        with self.lock:
            if self.recorder:
                raise RuntimeError('正在记录中')
            if source == 'replay':
                raise RuntimeError('回放期间不重复录制；原记录仍保留')
            root = self.store.root / 'records'
            root.mkdir(parents=True, exist_ok=True)
            self.record_name = f'{datetime.now():%Y%m%d_%H%M%S}_{source}_{uuid.uuid4().hex[:6]}.jsonl'
            self.recorder = (root / self.record_name).open('w', encoding='utf-8')
            self.record_count = 0
            self.record_source = source
            self.record_started = time.monotonic()
            self.recorder.write(json.dumps({'type': 'header', 'schema': 1, 'kind': 'dumbo_telemetry',
                'source': source, 'created': stamp(), 'version': VERSION, 'servos': self.servos,
                'mission': self.mission, 'context': copy.deepcopy(context)}, ensure_ascii=False)+'\n')
            self.recorder.flush()
        self.event('开始记录', detail=f'{source} · {self.record_name}')

    def record_sample(self, state):
        with self.lock:
            if not self.recorder:
                return
            if state['source'] != self.record_source:
                self.record_stop()
                return
            row = {'type': 'sample', 't': time.monotonic()-self.record_started,
                   'source': self.record_source, 'state': state}
            self.recorder.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
            self.record_count += 1
            if self.record_count % 5 == 0:
                self.recorder.flush()

    def record_stop(self):
        with self.lock:
            if self.recorder:
                self.recorder.close()
                self.recorder = None
                self.event('记录已结束', detail=f'{self.record_count} 个遥测快照；光学原始帧另可导出')
            return {'name': self.record_name, 'count': self.record_count}

    def record_path(self, name):
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9_-]+\.jsonl', name):
            raise ValueError('记录文件名无效')
        path = self.store.root / 'records' / name
        if not path.is_file():
            raise ValueError('记录不存在')
        return path

    def load_replay(self, content):
        if not isinstance(content, str):
            raise ValueError('需要 JSONL 记录文本')
        lines = content.splitlines()
        if len(lines) < 2:
            raise ValueError('回放需含记录头和至少一个快照')
        header = json.loads(lines[0])
        if header.get('kind') != 'dumbo_telemetry' or header.get('schema') != 1 or header.get('source') not in ('demo', 'live', 'offline'):
            raise ValueError('请选择地面站 JSONL 记录；保留原始数据来源')
        samples, last = [], -1
        for line in lines[1:]:
            row = json.loads(line)
            finite(row.get('t'), '回放时间', 0, math.inf)
            state = row.get('state')
            if row.get('type') != 'sample' or row['t'] < last or not isinstance(state, dict) or row.get('source') != header['source'] or state.get('source') != header['source']:
                raise ValueError('记录时间或数据来源不一致')
            if not isinstance(state.get('telemetry'), dict) or not isinstance(state.get('channels'), list):
                raise ValueError('记录缺少遥测字段')
            if not all(isinstance(state.get(k), dict) for k in ('link', 'power', 'eyes', 'sensors')):
                raise ValueError('记录缺少连接、传感器或光学状态')
            samples.append(row)
            last = row['t']
        with self.lock:
            if self.recorder:
                raise RuntimeError('请先结束当前记录')
            self.replay = samples
            self.replay_times = [row['t'] for row in samples]
            self.replay_context = copy.deepcopy(header.get('context'))
            self.replay_source = header['source']
            self.replay_offset = 0
            self.replay_wall = time.monotonic()
            self.replay_duration = last
            self.replay_playing = False
            self.replay_index = 0
        self.event('已载入回放', detail=f'来源 {header["source"]}；{len(samples)} 帧')

    def replay_control(self, payload):
        with self.lock:
            if not self.replay:
                raise RuntimeError('尚未载入回放记录')
            current = self.replay_position()
            position = finite(payload.get('position_s', current), '播放位置', 0, self.replay_duration)
            speed = finite(payload.get('speed', self.replay_speed), '播放速度', .25, 4)
            playing = payload.get('playing', self.replay_playing)
            if not isinstance(playing, bool):
                raise ValueError('播放状态无效')
            self.replay_offset, self.replay_wall = position, time.monotonic()
            self.replay_speed, self.replay_playing = speed, playing

    def replay_position(self):
        elapsed = (time.monotonic()-self.replay_wall)*self.replay_speed if self.replay_playing else 0
        return min(self.replay_duration, self.replay_offset+elapsed)

    def replay_state(self):
        with self.lock:
            position = self.replay_position()
            if position >= self.replay_duration:
                self.replay_offset, self.replay_playing = self.replay_duration, False
            # Binary search also supports seeking backwards.
            import bisect
            idx = max(0, bisect.bisect_right(self.replay_times, position)-1)
            state = copy.deepcopy(self.replay[idx]['state'])
            state['source'] = 'replay'
            state['link'] = {'connected': False, 'state': '回放', 'url': '', 'device_id': state['link'].get('device_id', '')}
            state['replay'] = {'source': self.replay_source, 'position_s': position,
                               'duration_s': self.replay_duration, 'playing': self.replay_playing, 'speed': self.replay_speed}
            if isinstance(self.replay_context,dict):
                context=self.replay_context
                mission=context.get('mission') if isinstance(context.get('mission'),dict) else {}
                beacons=context.get('beacons') if isinstance(context.get('beacons'),list) else []
                state['replay']['context']={'name':mission.get('name'),
                    'points':len(mission.get('points',[])) if isinstance(mission.get('points'),list) else 0,
                    'beacons':sum(b.get('enabled') is True for b in beacons if isinstance(b,dict)),
                    'calibration_revision':context.get('calibration_revision')}
            return state


def offline_state():
    """No device connection means unknown values, never a synthetic fallback."""
    return {'source': 'offline', 'link': {'connected': False, 'state': '未连接', 'url': '',
                'device_id': None, 'version': None, 'rssi_dbm': None, 'age_ms': None},
            'telemetry': {'rpy': None, 'accel': None, 'gyro': None, 'position': None,
                'temperature_c': None, 'depth_m': None, 'position_valid': False,
                'imu_valid': False, 'imu_age_ms': None},
            'power': {'pack_v': None, 'total_current_a': None, 'fresh': False, 'calibrated': False},
            'channels': [{'id': i, 'current_a': None, 'bus_v': None, 'valid': False, 'age_ms': None}
                         for i in range(5)],
            'eyes': {'items': [{'id': i, 'address': f'0x{0x44+i:02X}', 'connected': False,
                'volts': None, 'calibrated': False, 'age_ms': None} for i in range(2)],
                'received': 0, 'lost': 0},
            'sensors': {'imu': '未连接', 'depth': '未接入', 'leak': '未接入',
                'beacon': '未连接', 'pwm_enabled': None},
            'mission_runtime': {'supported': False, 'reason': '主控尚未实现任务上传与执行接口'}}


def demo_state(t):
    """Legacy test fixture. The station never selects or serves this generator."""
    rpy = [3*math.sin(t*.45), 4*math.sin(t*.3), 28+5*math.sin(t*.2)]
    currents = [.18+.08*(1+math.sin(t*2+i)) for i in range(5)]
    return {'source': 'demo', 'link': {'connected': False, 'state': '演示数据', 'url': '', 'device_id': 'DEMO', 'version': '虚拟机器人', 'rssi_dbm': None, 'age_ms': 0},
            'telemetry': {'rpy': rpy, 'accel': [.08*math.sin(t), .05*math.cos(t), 9.81],
                          'gyro': [.01*math.cos(t), .02*math.sin(t), .012],
                          'position': [0, 0, 0], 'temperature_c': 25.4+.1*math.sin(t*.1),
                          'depth_m': None, 'position_valid': False, 'imu_valid': True, 'imu_age_ms': 0},
            'power': {'pack_v': 7.83+.02*math.sin(t*.25), 'total_current_a': sum(currents), 'fresh': True, 'calibrated': False},
            'channels': [{'id': i, 'current_a': a, 'bus_v': 7.8, 'valid': True, 'age_ms': 0} for i, a in enumerate(currents)],
            'eyes': {'items': [{'id': i, 'address': f'0x{0x44+i:02X}', 'connected': True,
                       'volts': [1.45+.08*math.sin(t*.8+i+j) for j in range(4)], 'calibrated': False} for i in range(2)], 'received': int(t*240), 'lost': 0},
            'sensors': {'imu': '演示', 'depth': '未接入', 'leak': '未接入', 'beacon': '演示', 'pwm_enabled': False},
            'mission_runtime': {'supported': False, 'reason': '主控尚未实现任务上传与执行接口'}}


def live_state(monitor, board, board_age):
    with monitor.lock:
        imu, imu_at = copy.deepcopy(monitor.imu), monitor.imu_received
        nav = copy.deepcopy(monitor.navigation)
        eye_meta = copy.deepcopy(monitor.eyes or {})
        frames = list(monitor.frames)[-20:]
        frame_at = list(monitor.last_frame_by_eye)
        received, lost = monitor.received, monitor.lost
        error = monitor.error
    fresh = board is not None and board_age < 2500
    board = board or {}
    power = board.get('power', {})
    channels = []
    for i in range(5):
        row = next((x for x in power.get('channels', []) if x.get('servo') == i), {})
        age = board_age + row.get('age_ms', 999999)
        valid = bool(fresh and row.get('valid') and age < 1500)
        channels.append({'id': i, 'current_a': row.get('current_a') if valid else None,
                         'bus_v': row.get('bus_v') if valid else None, 'valid': valid, 'age_ms': age})
    now = time.monotonic()
    imu_age = (now-imu_at)*1000 + imu.get('age_ms', 0) if imu_at else 999999
    imu_valid = fresh and imu_age < 1000 and imu.get('fresh') is True
    items = []
    for i in range(2):
        frame = next((f for f in reversed(frames) if f.get('eye') == i), None)
        age = (now-frame_at[i])*1000 if frame_at[i] else None
        valid = bool(fresh and frame is not None and age is not None and age < 1500)
        meta = next((x for x in eye_meta.get('eyes', []) if x.get('index', x.get('eye')) == i), {})
        items.append({'id': i, 'address': f'0x{0x44+i:02X}', 'connected': valid,
                      'volts': frame.get('volts') if valid else None, 'calibrated': bool(meta.get('calibrated')), 'age_ms': age})
    return {'source': 'live', 'link': {'connected': fresh, 'state': '已连接' if fresh else '等待主板',
            'url': monitor.url, 'device_id': board.get('device_id'), 'version': board.get('version'),
            'rssi_dbm': board.get('rssi_dbm') if fresh else None, 'age_ms': board_age if board else None, 'error': error},
            'telemetry': {'quaternion_wxyz': imu.get('quaternion_wxyz') if imu_valid else None, 'rpy': imu.get('rpy') if imu_valid else None, 'accel': imu.get('accel_mps2') if imu_valid else None,
                          'gyro': imu.get('gyro_rps') if imu_valid else None, 'position': None, 'position_valid': False,
                          'imu_valid': bool(imu_valid), 'imu_age_ms': imu_age, 'temperature_c': nav.get('temperature_c') if imu_valid else None, 'depth_m': None},
            'power': {'pack_v': power.get('pack_v') if fresh and power.get('fresh') else None,
                      'total_current_a': sum(x['current_a'] for x in channels) if all(x['valid'] for x in channels) else None,
                      'fresh': bool(fresh and power.get('fresh')), 'calibrated': power.get('end_to_end_calibration_verified', False)},
            'channels': channels, 'eyes': {'items': items, 'received': received, 'lost': lost},
            'sensors': {'imu': '在线' if imu_valid else '无新数据', 'depth': '未接入', 'leak': '未接入',
                        'beacon': '见光学标定', 'pwm_enabled': board.get('servo_pwm_enabled') if fresh else None},
            'mission_runtime': {'supported': False, 'reason': '主控尚未实现任务上传与执行接口'}}


def csv_export(content):
    output = io.StringIO(newline='')
    writer = csv.writer(output)
    writer.writerow(['t_s', 'source', 'connected', 'roll_deg', 'pitch_deg', 'yaw_deg', 'pack_v',
                     's0_a', 's1_a', 's2_a', 's3_a', 's4_a', 'imu_valid', 'ax_mps2', 'ay_mps2', 'az_mps2'])
    for line in content.splitlines()[1:]:
        row = json.loads(line)
        if row.get('type') != 'sample':
            continue
        s = row['state']; t = s['telemetry']
        writer.writerow([row['t'], row['source'], s['link']['connected'], *(t.get('rpy') or [None]*3),
                         s['power'].get('pack_v'), *[x.get('current_a') for x in s['channels']],
                         t.get('imu_valid'), *(t.get('accel') or [None]*3)])
    return '\ufeff'+output.getvalue()
