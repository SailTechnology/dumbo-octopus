"""Unified local ground station for robot, optical beacon, calibration and PTK."""
from __future__ import annotations

import argparse
import copy
import http.client
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time
from urllib.parse import urlsplit, parse_qs, unquote
import io
import zipfile
import webbrowser
from contextlib import nullcontext

from core import APP_ID, VERSION, FIELDS, Workspace, offline_state, live_state, mission_metrics, csv_export

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parent
OPTICAL = PROJECT / 'firmware' / 'controller' / 'tools' / 'optical_eye_viewer'
sys.path.insert(0, str(OPTICAL))
from viewer import Monitor, ViewerServer, Handler as OpticalHandler, board_url
from ground_station import GroundStation as OpticalGroundStation
from trial_manager import TrialManager
from beacon import BeaconLink
from simulation_jobs import SimulationJobs
from frequency_plans import PLANS, infer_plan, validate_draft, validate_decoder, inspect_sampling
from ptk_bridge import PtkBridge, BridgeError, FIELD_LIMITS
import bridge_codec
from servo_live import ServoLive
from engineering import EngineeringLibrary
from simulation_context import capture_context
from pool_test import PoolTest
from pool_hold import PoolHold
from pool_sample import BoardSampler, KEY as SAMPLE_KEY, LIVE as SAMPLE_LIVE
import movement_logs
from motion import MotionLink
from parameters import ParameterService
from flap_center import FlapCenter
from discovery import DeviceDiscovery
from device_transport import DeviceTransport
from control_catalog import catalog as control_catalog


class GroundStation(OpticalGroundStation):
    """Keep the original calibration engine, enforce shared carriers on all entry points."""
    def save_draft(self,data):
        validate_draft(data)
        return super().save_draft(data)

    def import_workspace(self,data):
        validate_draft(data['draft'])
        return super().import_workspace(data)

    def snapshot(self):
        result=super().snapshot()
        result['project'].update(firmware_found=(PROJECT/'firmware/beacon/main/beacon_http.c').is_file(),
            message='统一地面站已接入 R8 独立信标协议；设备部署状态以连接回读为准')
        return result


def request_json(url, endpoint, payload=None, timeout=3):
    parsed = urlsplit(board_url(url))
    connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80, timeout=timeout)
    try:
        connection.request('GET' if payload is None else 'POST', endpoint,
            body=None if payload is None else json.dumps(payload),
            headers={'Content-Type': 'application/json', 'Connection': 'close'})
        response = connection.getresponse()
        body = response.read(1_048_577)
        if len(body) > 1_048_576:
            raise ValueError('设备响应超过限制')
        if response.status != 200:
            raise RuntimeError(f'主板 HTTP {response.status}: '+body.decode('utf-8', errors='replace')[:160])
        data = json.loads(body)
        if not isinstance(data, dict):
            raise ValueError('设备响应应为 JSON 对象')
        return data
    finally:
        connection.close()  # Never retry a hardware POST.


class Application:
    def __init__(self, server, data):
        self.server = server
        self.workspace = Workspace(data)
        self.lock = threading.RLock()
        self.transition_lock = threading.Lock()
        self.transport = DeviceTransport(request_json)
        self.source = 'offline'
        self.board = None
        self.board_at = 0
        self.device_id = ''
        self.capability = {}
        self.readbacks = {}
        self.ptk = None
        self.stop = threading.Event()
        self.threads = []
        self.started = time.monotonic()
        self.optical_data = None if Path(data).resolve() == (ROOT/'data').resolve() else Path(data)/'optical'
        self.prepare_monitor('http://172.20.10.11', '')
        self.beacon = BeaconLink(self)
        self.pool_sample = BoardSampler(self)
        self.pool_test = PoolTest(self)
        self.pool_hold = PoolHold(self)
        self.simulation = SimulationJobs(self)
        self.servo_live = ServoLive(self)
        self.log_clock_boot = None
        self.log_clock_retry = 0
        self.motion = MotionLink(self)
        self.parameters = ParameterService(self)
        self.flap_center = FlapCenter(self)
        self.engineering = EngineeringLibrary(PROJECT, self.workspace.store.root)
        self.discovery = DeviceDiscovery(self)

    def experiment_context(self):
        """Capture configuration beside telemetry without touching a device."""
        with self.server.station.lock, self.workspace.lock:
            return {'schema': 1, 'version': VERSION, 'frame': 'local_xy_depth',
                'coordinate_note': '场地 Z 向上；深度向下；Z = 水面 Z - 深度',
                'layout': copy.deepcopy(self.workspace.layout), 'mission': copy.deepcopy(self.workspace.mission),
                'beacons': self.beacon.plan(), 'decoder': copy.deepcopy(self.server.station.draft['decoder']),
                'calibration_revision': self.server.station.revision,
                'calibration_draft': copy.deepcopy(self.server.station.draft),
                'servo_draft': copy.deepcopy(self.workspace.servos), 'data_source': self.source}

    def workbench(self):
        station = self.server.station.snapshot()
        active = [b for b in self.beacon.plan() if b['enabled']]
        known = sum(all(type(v) in (int,float) for v in b['position_m']) for b in active)
        return {'version': VERSION, 'source': self.source,
            'scene': {'name': self.workspace.mission['name'], 'points': len(self.workspace.mission['points']),
                      'beacons': len(active), 'located_beacons': known, 'origin': self.workspace.layout['origin']},
            'calibration': {'ready': station['ready'], 'missing': station['missing'], 'revision': station['revision'],
                            'points': {eye:len(rows) for eye,rows in station['points'].items()}},
            'simulation': self.simulation.snapshot(), 'records': len(self.workspace.records()),
            'features': [
                {'page':'servos','group':'调试','title':'舵机调参','state':'五路参数接口',
                 'detail':'五路参数读取、写前备份与写后读回；实时位置调试为 S4'},
                {'page':'beacons','group':'调试','title':'独立信标灯','state':'已接入 R8',
                 'detail':'十路手动频率与占空比、双设备连接、单灯辨认、一键持续控灯'},
                {'page':'monitor','group':'观测','title':'光学眼监视','state':'已接入',
                 'detail':'双眼四象限、方向与距离显示、原始/平滑、参考点和手动录制'},
                {'page':'calibrate','group':'观测','title':'双眼标定','state':'配置已齐全' if station['ready'] else '待补齐标定',
                 'detail':'暗态、均匀光、方向点、外参、独立复验；与信标共用工程'},
                {'page':'fusion','group':'观测','title':'光学惯性融合','state':'已接入 · 按实测配置启动',
                 'detail':'15 状态 ESKF、联合原始记录；不把名义模型当实测位置'},
                {'page':'layout','group':'规划','title':'信标布置','state':f'{known}/{len(active)} 盏坐标完整',
                 'detail':'XYZ、俯视拖放、三维参照、与任务统一坐标说明'},
                {'page':'mission','group':'规划','title':'航线规划','state':f'{len(self.workspace.mission["points"])} 个航点',
                 'detail':'拖画航线、朝向箭头、深度、速度、动作；自主执行接口待接入'},
                {'page':'simulation','group':'规划','title':'几何与 EKF 预演','state':'合成预演',
                 'detail':'当前草稿/研究场景、三维视锥、失视/恢复、逐帧与误差'},
                {'page':'engineering','group':'研究','title':'水池研究与算法对照','state':'离线存档',
                 'detail':'灯位、严格无共视、失视恢复、假设深度辅助、水面镜像联合模型'},
                {'page':'records','group':'复盘','title':'记录与工程包','state':f'{len(self.workspace.records())} 份记录',
                 'detail':'来源、场地、信标、标定修订、参数快照随记录保存；导出完整配置'},
                {'page':'sensors','group':'观测','title':'传感器与采样','state':'IMU / 双眼 / 五路电流',
                 'detail':'IMU 固定采样、载频逐路手动设置；深度、漏水仍未接入实物接口'},
                {'page':'diagnostics','group':'观测','title':'原始信号诊断','state':'四象限原始数据',
                 'detail':'原始码、电压曲线、雷达、暗参考与原始 CSV 导出'},
                {'page':'settings','group':'调试','title':'设备连接与诊断','state':'机器人 / 独立信标',
                 'detail':'连接信息、固件版本、设备能力与现有维护入口'}]}

    def export_workspace(self):
        payload = io.BytesIO()
        with self.server.gcs_control:
            entries = {'context.json': self.experiment_context(), 'calibration.json': self.server.station.export(),
                       'features.json': self.workbench(), 'events.json': copy.deepcopy(self.workspace.events)}
        with zipfile.ZipFile(payload, 'w', zipfile.ZIP_DEFLATED) as archive:
            for name, data in entries.items():
                archive.writestr(name, json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2))
            archive.writestr('README.txt', '小飞象章鱼地面站工作区快照\n配置导出不会控制设备；研究场景与实物标定分别保存。\n')
        return payload.getvalue()

    def prepare_monitor(self, url, device):
        self.server.monitor = Monitor(url, device)
        self.server.monitor.transport = lambda *args, **kwargs: self.transport(*args, **kwargs)
        self.server.monitor.status_provider = lambda: copy.deepcopy(self.board) if self.board and time.monotonic()-self.board_at<2 else None
        self.server.control_lock = threading.Lock()
        self.server.trial = TrialManager(self.server.monitor,
            viewer_url=f'http://127.0.0.1:{self.server.server_port}',
            output_root=self.workspace.store.root/'optical_trials' if self.optical_data else None)
        self.server.station = GroundStation(self.server.monitor, self.server.trial, root=self.optical_data)
        # One transport and one device binding for the embedded legacy pages.
        self.server.station.transport = lambda *a, **kw: self.transport(*a, **kw)

    def busy(self, *, source_change=False):
        if self.pool_hold.state['active']:
            raise RuntimeError('请先结束本轮垂向试验')
        if self.flap_center.snapshot().get('active'):
            raise RuntimeError('请先停止 flap 自动找中')
        if self.servo_live.session and self.servo_live.session.get('active') and not (
                source_change and self.servo_live.session.get('execution')=='onboard'):
            raise RuntimeError('请先停止实时舵机调参')
        if self.motion.snapshot().get('active') and not source_change:
            raise RuntimeError('请先停止板载发生器')
        if not source_change:
            return
        if self.workspace.recorder:
            raise RuntimeError('请先结束当前记录，再切换数据来源')
        s = self.server.monitor.fusion.snapshot()
        if s.get('active') or s.get('recording') or self.server.trial.snapshot().get('recording') or self.server.station.capture.get('state') == 'running':
            raise RuntimeError('请先结束光学采集、融合或记录')

    def retire_monitor(self):
        if self.ptk:
            self.ptk.invalidate()
        self.ptk = None
        self.motion.observed = {}
        self.motion.received = 0
        monitor = self.server.monitor
        monitor.stop.set()
        monitor.wake.set()
        self.server.station.capture_cancel.set()
        # One socket belongs to the raw-reader worker; it closes after its
        # bounded HTTP call. Avoid closing another thread's in-flight socket.
        self.threads = []

    def connect(self, payload, *, discovery_generation=None):
        with self.transition_lock:
            self.busy(source_change=True)
            source = payload.get('source')
            if source not in ('offline', 'live'):
                raise ValueError('数据来源无效')
            if discovery_generation is None:
                self.discovery.cancel()
            elif not self.discovery.current(discovery_generation) or self.source == 'replay':
                raise RuntimeError('搜索已取消')
            if source == 'offline':
                self.retire_monitor()
                if isinstance(self.transport,DeviceTransport):self.transport.close()
                self.prepare_monitor('http://172.20.10.11', '')
                with self.lock:
                    self.source, self.board, self.capability, self.readbacks = 'offline', None, {}, {}
                known = self.workspace.store.load('robot_connection', {})
                self.workspace.store.save('robot_connection', {**known, 'auto_connect': False})
                self.workspace.event('已断开机器人', detail='观测值保持未知；未生成演示数据')
                return {'ok': True}
            if source != 'live':
                raise ValueError('数据来源无效')
            url = board_url(payload.get('url', ''))
            device = payload.get('device_id', '')
            if not isinstance(device, str) or len(device) > 64:
                raise ValueError('主板设备 ID 格式无效')
            device = device.strip()
            data = self.transport(url, '/api/status')
            if not device:
                known=self.workspace.store.load('robot_connection',{})
                device=known.get('device_id') if known.get('url')==url else data.get('device_id')
            if not isinstance(device,str) or not device:
                raise ValueError('设备未返回身份信息')
            if data.get('device_id') != device:
                raise ValueError('主板身份不符，未建立控制连接')
            if isinstance(self.transport,DeviceTransport):self.transport.bind(url,device,data.get('control_protocol',''))
            if data.get('servo_test',{}).get('profile_storage_supported'):
                profiles=self.transport(url,'/api/servo-profile')
                if profiles.get('device_id') != device or len(profiles.get('profiles',[])) != 5:
                    raise RuntimeError('主板舵机档案身份或数量不符')
                draft=copy.deepcopy(self.workspace.servos)
                for i,profile in enumerate(profiles['profiles']):
                    if profile.get('servo') != i:raise RuntimeError('主板舵机档案通道顺序不符')
                    if profile.get('label') is not None:draft['channels'][i]['label']=profile['label']
                    if profile.get('role') is not None:draft['channels'][i]['role']=profile['role']
                    if profile.get('frame_hex') is not None:
                        draft['channels'][i]['parameters']=bridge_codec.decode_block(bytes.fromhex(profile['frame_hex']))['parameters']
                self.workspace.save_servos(draft)
            self.retire_monitor()
            self.prepare_monitor(url, device)
            with self.lock:
                self.device_id, self.board, self.board_at = device, data, time.monotonic()
                self.capability, self.readbacks, self.source = {}, {}, 'live'
                self.servo_live.bind(device)
            monitor = self.server.monitor
            for target in (monitor.run, monitor.run_aux, monitor.run_codes, monitor.fusion.run):
                thread = threading.Thread(target=target, daemon=True)
                self.threads.append(thread)
                thread.start()
            try:
                capability = self.transport(url, '/api/ptk')
                if capability.get('device_id') == device and capability.get('servo') == 4 and capability.get('read_only') is True:
                    self.capability = capability
            except (OSError, ValueError, RuntimeError):
                pass
            self.workspace.event('已连接主板', detail=f'{device} · {data.get("version", "未知固件")}')
            self.workspace.store.save('robot_connection',{'url':url,'device_id':device,'auto_connect':True})
            self.discovery.connected(url, device)
            return {'ok': True}

    def connect_devices(self, payload):
        if payload.get('source') == 'offline':
            return self.connect(payload)
        target = payload.get('beacon')
        if not isinstance(target, dict):
            return self.connect(payload)
        if board_url(payload.get('url', '')) == board_url(target.get('url', '')):
            raise ValueError('主板和独立信标必须使用不同地址')
        self.busy(source_change=True)
        results = {}
        try:
            self.connect(payload)
            results['board'] = {'connected': True, 'device_id': self.device_id, 'message': '主板身份已核对'}
        except (OSError, RuntimeError, ValueError, http.client.HTTPException) as error:
            results['board'] = {'connected': False, 'message': str(error)}
        try:
            result = self.beacon.connect(target, allow_read_only=True)
            results['beacon'] = {'connected': result['connected'], 'device_id': result['target']['device_id'], 'message': '信标身份和协议已核对'}
        except (OSError, RuntimeError, ValueError, http.client.HTTPException) as error:
            self.beacon.checked = 0
            self.beacon.error = str(error)
            results['beacon'] = {'connected': False, 'message': str(error)}
        results['both_connected'] = all(results[k]['connected'] for k in ('board', 'beacon'))
        return {'ok': results['both_connected'], 'connections': results}

    def ptk_bridge(self, servo=4):
        url = self.require_live()
        if type(servo) is not int or not 0 <= servo < 5: raise ValueError("需要 S0～S4 通道")
        if not self.ptk or (self.ptk.url, self.ptk.device_id, self.ptk.servo) != (url, self.device_id, servo):
            self.ptk = PtkBridge(url, self.device_id,
                io=lambda *a, **kw: self.transport(*a, **kw), backup_dir=self.workspace.store.root/'ptk_backups', servo=servo)
        return self.ptk

    def remember_ptk(self, record):
        if record.get('valid') and self.board and self.board.get('servo_test',{}).get('profile_storage_supported'):
            frame=bytes.fromhex(record['raw_frame']).hex()
            saved=self.transport(self.require_live(),'/api/servo-profile',{'servo':record['servo'],'frame_hex':frame})
            if saved.get('device_id')!=self.device_id or saved.get('servo')!=record['servo'] or saved.get('verified') is not True or saved.get('frame_hex')!=frame:
                raise RuntimeError('舵机参数已读到，但主板参数备份未通过读回核验')
        self.readbacks[record['servo']] = record
        self.workspace.store.save('ptk_readback', record)
        if self.ptk and self.ptk.capability:
            self.capability = copy.deepcopy(self.ptk.capability)
        return record

    def save_servo_identity(self, payload):
        servo=payload.get('servo')
        if type(servo) is not int or not 0 <= servo < 5:raise ValueError('需要 S0～S4 通道')
        draft=copy.deepcopy(self.workspace.servos)
        draft['channels'][servo]['label']=payload.get('label')
        draft['channels'][servo]['role']=payload.get('role')
        from core import validate_servos
        draft=validate_servos(draft)
        row=draft['channels'][servo]
        if len(row['label'].encode('utf-8'))>120 or len(row['role'].encode('utf-8'))>240:
            raise ValueError('名称或用途的 UTF-8 字节数超过主板存储范围')
        url=self.require_live()
        if not self.board.get('servo_test',{}).get('profile_storage_supported'):
            raise RuntimeError('请先升级主板固件以保存名称')
        result=self.transport(url,'/api/servo-profile',{'servo':servo,'label':row['label'],'role':row['role']})
        if result.get('device_id')!=self.device_id or result.get('servo')!=servo or result.get('verified') is not True or result.get('label')!=row['label'] or result.get('role')!=row['role']:
            raise RuntimeError('主板名称保存未通过读回核验')
        self.workspace.save_servos(draft)
        return {'ok':True,'servo':servo,'label':row['label'],'role':row['role']}

    def change_ptk(self, payload, *, restore=False):
        if type(payload.get('servo')) is not int or not 0 <= payload['servo'] < 5:
            raise ValueError('需要 S0～S4 通道')
        epoch = self.server.stop_epoch
        self.busy()
        bridge = self.ptk_bridge(payload['servo'])
        def io(url, path, body=None, timeout=10):
            if body is not None and path == '/api/ptk-write' and epoch != self.server.stop_epoch:
                raise RuntimeError('写入已被较新的停止请求取消')
            return self.transport(url, path, body, timeout=timeout)
        bridge.io = io
        try:
            result = bridge.restore(payload.get('name', '')) if restore else bridge.write(payload.get('parameters'), payload.get('snapshot_id'))
            try:self.remember_ptk(result['snapshot'])
            except (OSError,RuntimeError,ValueError) as error:
                raise RuntimeError('舵机写入及独立读回已完成，但主板参数备份失败：'+str(error)) from error
            self.workspace.event('舵机备份已恢复' if restore else '舵机参数已保存', detail=f"S{payload['servo']} · ACK 与独立读回均通过；原参数已备份")
            return result
        finally:
            bridge.io = lambda *a, **kw: self.transport(*a, **kw)

    def ptk_backups(self):
        folder = self.workspace.store.root/'ptk_backups'
        rows = []
        for path in sorted(folder.glob('ptk_*.json'), reverse=True):
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
                if data.get('kind') == 'ptk_parameter_write':
                    rows.append({k: data.get(k) for k in ('time','device_id','servo','changes','verified','error','session_baseline')} | {'name': path.name})
            except (OSError, ValueError):
                continue
        return rows

    def require_live(self):
        if self.source != 'live':
            raise RuntimeError('请先连接真实主板')
        monitor = self.server.monitor
        data = self.transport(monitor.url, '/api/status')
        if data.get('device_id') != self.device_id:
            raise RuntimeError('主板身份改变，已拒绝操作')
        with self.lock:
            self.board, self.board_at = data, time.monotonic()
        return monitor.url

    def read_ptk(self, payload):
        if self.servo_live.session and self.servo_live.session.get('active'):
            raise RuntimeError('请先停止实时调参，再独立读取参数')
        if type(payload.get('servo')) is not int or not 0 <= payload['servo'] < 5:
            raise ValueError('需要 S0～S4 通道')
        servo = payload['servo']
        action = payload.get('action', 'block')
        if action not in ('block', 'scan', 'session') or set(payload)-{'servo', 'action'}:
            raise ValueError('仅支持已知只读操作')
        if not self.capability.get('read_only') or action not in self.capability.get('actions', '').replace(',', ' ').split():
            raise RuntimeError('主板未报告所选只读流程能力')
        url = self.require_live()
        if action == 'block':
            try:
                result = self.ptk_bridge(servo).read()
            except BridgeError as error:
                if error.code != 'invalid_response':
                    raise
                if self.ptk:
                    self.ptk.invalidate()
                result = {'source': 'live', 'time': time.time(), 'device_id': self.device_id,
                          'servo': servo, 'valid': False, 'parameters': None, 'response': error.details, 'message': str(error)}
            self.remember_ptk(result)
            return result
        request = {'action': action, 'servo': servo, 'window_ms': 300}
        if action == 'session':
            request['reg'] = 0x3d
        response = self.transport(url, '/api/ptk', request, timeout=8)
        if response.get('device_id') != self.device_id or response.get('servo') != servo or response.get('read_only') is not True:
            raise RuntimeError('舵机响应身份或只读属性不符')
        parameters = None
        codec_path = ROOT / 'bridge_codec.py'
        # The independently decoded block is authoritative. A successful HTTP
        # request, echo, partial frame, or AF-only subset never populates fields.
        if codec_path.exists():
            spec = importlib.util.spec_from_file_location('dumbo_ptk_codec', codec_path)
            codec = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = codec
            spec.loader.exec_module(codec)
            for step in response.get('steps', [response]):
                if step.get('response_valid') is True and step.get('response_family') == 'block':
                    try:
                        decoded = codec.decode_block(bytes.fromhex(step['response_hex']))
                        parameters = decoded['parameters']
                    except (ValueError, KeyError, TypeError):
                        continue
        if response.get('restore_error') != 'ESP_OK' or response.get('error') != 'ESP_OK':
            parameters = None
        record = {'source': 'live', 'time': time.time(), 'device_id': self.device_id, 'servo': servo,
                  'valid': parameters is not None, 'parameters': parameters, 'response': response}
        self.readbacks[record['servo']] = record
        self.workspace.store.save('ptk_readback', record)
        self.workspace.event('舵机读取完成' if parameters else '舵机回包未通过完整校验',
                             'info' if parameters else 'warning', f'S{servo} · 原始响应已保存；未写入舵机')
        return record

    def cooperative_capture(self, payload):
        self.require_live()
        if payload.get('confirm_reference') is not True:
            raise ValueError('请确认已停稳且参考来自独立测量')
        cap = self.beacon.verify()
        if not cap.get('running') or cap.get('identifying') or cap.get('timing_fault'):
            raise RuntimeError('采点需要信标按已保存频率正常编码；辨认模式不能采点')
        self.beacon.matching_plan(cap)
        sampling=inspect_sampling(self.server.monitor,self.beacon.plan())
        if not sampling['ready']:raise RuntimeError('；'.join(sampling['issues']))
        description = payload.get('description')
        if not isinstance(description, str) or not description.strip() or len(description) > 500:
            raise ValueError('请填写独立参考方法、夹具和环境说明')
        station = self.server.station
        if station.draft['reference']['description'] != description.strip():
            draft = copy.deepcopy(station.draft)
            draft['reference']['description'] = description.strip()
            station.save_draft(draft)
        request = {key: value for key, value in payload.items() if key != 'description'}
        return station.capture_start(request)

    def software_stop(self):
        self.flap_center.cancel.set()
        if self.servo_live.session and self.servo_live.session.get('execution')!='onboard':
            self.servo_live.session.update(active=False,oscillating=False)
        self.simulation.cancel()
        self.server.station.capture_cancel.set()
        self.server.monitor.fusion.stop_filter()
        if self.source != 'live':
            if self.beacon.control_enabled and self.beacon.target.get('url'):
                try:
                    self.beacon.command({'action':'off'})
                    return {'ok':True,'hardware':True,'message':'信标已关闭'}
                except (OSError,RuntimeError,ValueError) as error:
                    return {'ok':False,'hardware':True,'message':'信标关闭未确认：'+str(error)}
            self.workspace.event('本机预演已停止')
            return {'ok': True, 'hardware': False, 'message': '本机已停止；未发送硬件命令'}
        results = []
        # Attempt both devices independently; an offline robot must not prevent
        # shutting down a reachable beacon. Never report an unacknowledged stop.
        try:
            url = self.require_live()
            response = self.transport(url, '/api/servo', {'action': 'stop', 'servo': 4})
            results.append('全部 PWM 与发生器已停止' if response.get('accepted') is True else '全部 PWM 停止未确认')
            if response.get('accepted') is True:
                self.servo_live.confirm_stop(response)
        except (OSError, ValueError, RuntimeError) as error:
            results.append('全部 PWM 停止未确认：'+str(error))
        if (self.board or {}).get('pool_sample_protocol')=='pool_sample_v1':
            try:
                url=self.server.monitor.url
                s=self.pool_sample.read(url,self.device_id)
                if s.get('state') in SAMPLE_LIVE:
                    key={k:s[k] for k in SAMPLE_KEY}
                    r=self.transport(url,'/api/pool-sample',{**key,'action':'cancel'})
                    if r.get('state')!='cancelled' or any(r.get(k)!=v for k,v in key.items()):
                        raise RuntimeError('主板会话回读不匹配')
                    results.append('板载采样已取消')
            except (OSError, ValueError, RuntimeError, http.client.HTTPException) as error:
                results.append('板载采样停止未确认：'+str(error))
        if self.beacon.checked or self.beacon.status:
            try:
                self.beacon.command({'action': 'off'})
                results.append('独立信标已确认关闭')
            except (OSError, ValueError, RuntimeError) as error:
                results.append('独立信标未确认关闭：'+str(error))
        message = '；'.join(results)+'；电源仍接通'
        self.workspace.event('软件停止结果', 'warning', message)
        return {'ok': not any('未确认' in r for r in results), 'hardware': True, 'message': message}

    def state(self):
        with self.lock:
            source = self.source
            if source == 'replay':
                state = self.workspace.replay_state()
            elif source == 'offline':
                state = offline_state()
            else:
                state = live_state(self.server.monitor, copy.deepcopy(self.board), (time.monotonic()-self.board_at)*1000)
            state['capabilities'] = {'ptk_read': source == 'live' and bool(self.capability),
                                      'ptk_servos': self.capability.get('servos', [self.capability.get('servo')]) if source == 'live' and self.capability else [],
                                      'servo_write': source == 'live' and self.capability.get('parameter_write_supported') is True,
                                      'mission_upload': False, 'servo_control': source == 'live' and bool(self.board and self.board.get('servo_test',{}).get('direct_target_updates'))}
            state['recording'] = {'active': self.workspace.recorder is not None, 'count': self.workspace.record_count,
                                  'name': self.workspace.record_name, 'source': self.workspace.record_source}
            state['events'] = copy.deepcopy(self.workspace.events[:8])
            state['beacon'] = {k: v for k, v in self.beacon.snapshot().items() if k != 'plan'}
            state['version'], state['time'] = VERSION, time.time()
            state['discovery'] = self.discovery.snapshot()
            state['transport'] = self.transport.snapshot() if isinstance(self.transport,DeviceTransport) else {}
            state['ptk_snapshot_id'] = self.ptk.snapshot['snapshot_id'] if self.ptk and self.ptk.snapshot else None
            state['servo_test'] = copy.deepcopy(self.board.get('servo_test',{})) if source=='live' and self.board else {}
            state['servo_live'] = self.servo_live.snapshot()
            state['flap_center'] = self.flap_center.snapshot()
            state['servo_group'] = copy.deepcopy(self.board.get('servo_group', {})) if source == 'live' and self.board else {}
            state['motion'] = self.motion.snapshot() if source != 'replay' else state.get('motion', {})
            state['status_leds'] = copy.deepcopy(self.board.get('status_leds',{})) if source == 'live' and state['link']['connected'] and self.board else {}
            return state

    def motion_worker(self):
        while not self.stop.wait(.2):
            if self.source == 'live':
                try:
                    self.motion.poll()
                    if isinstance(self.transport,DeviceTransport):self.transport.reconcile()
                    boot=self.motion.observed.get('boot_id')
                    if (self.motion.observed.get('parameter_schema')==1 and boot and
                        self.log_clock_boot!=(self.device_id,boot) and time.monotonic()>=self.log_clock_retry):
                        self.log_clock_retry=time.monotonic()+10
                        try:
                            with self.server.gcs_control:
                                synced=movement_logs.sync_clock(self)
                                self.log_clock_boot=(self.device_id,synced['boot_id'])
                        except (OSError,ValueError,RuntimeError,http.client.HTTPException):
                            pass # Clock retry must not invalidate otherwise fresh motion data.

                except (OSError, ValueError, RuntimeError, http.client.HTTPException) as error:
                    self.motion.error = str(error)
                    # Legacy firmware: keep it usable and avoid hammering a missing route.
                    self.stop.wait(.5)

    def beacon_worker(self):
        while not self.stop.wait(1):
            if self.source=='live' or self.beacon.control_enabled:
                try:self.beacon.poll()
                except (OSError,ValueError,RuntimeError,http.client.HTTPException):pass

    def worker(self):
        next_board = 0
        while not self.stop.wait(.2):
            if self.source == 'live' and time.monotonic() >= next_board:
                try:
                    monitor = self.server.monitor
                    data = self.transport(monitor.url, '/api/status')
                    if data.get('device_id') != self.device_id:
                        raise RuntimeError('设备身份不匹配')
                    with self.lock:
                        if self.source == 'live' and monitor is self.server.monitor:
                            if self.ptk and self.board and (data.get('uptime_ms',0)<self.board.get('uptime_ms',0) or data.get('version')!=self.board.get('version')):
                                self.ptk.invalidate()
                                self.readbacks = {}
                            self.board, self.board_at = data, time.monotonic()
                            if isinstance(self.transport,DeviceTransport):self.transport.bind(monitor.url,self.device_id,data.get('control_protocol',''))
                except (OSError, ValueError, RuntimeError, http.client.HTTPException):
                    pass
                next_board = time.monotonic()+1
            try:
                self.workspace.record_sample(self.state())
            except (OSError, ValueError) as error:
                self.workspace.record_stop()
                self.workspace.event('记录已停止', 'warning', str(error))


class Handler(OpticalHandler):
    def do_GET(self):
        parsed = urlsplit(self.path)
        app = self.server.app
        query = parse_qs(parsed.query)
        try:
            if parsed.path == '/':
                return self.respond((ROOT/'web'/'index.html').read_bytes(), 'text/html; charset=utf-8')
            if parsed.path in ('/assets/servo-workbench.js','/assets/servo-workbench.css','/assets/discovery.js','/assets/discovery.css','/assets/servo-sweep.js','/assets/engineering.js','/assets/engineering.css','/assets/manual-beacon.js','/assets/fov-geometry.js','/assets/pool-test.js'):
                file = ROOT/'web'/parsed.path.rsplit('/',1)[1]
                return self.respond(file.read_bytes(), 'application/javascript; charset=utf-8' if file.suffix=='.js' else 'text/css; charset=utf-8')
            if parsed.path in ('/assets/workstation-motion.js', '/assets/workstation-motion.css', '/assets/movement-logs.js', '/assets/daylight.css', '/assets/parameters.js', '/assets/parameter-defaults.js', '/assets/control-algorithms.js', '/assets/flap-center.js', '/assets/imu-mount.js', '/assets/servo-range.js', '/assets/app.js', '/assets/ptk-ui.js', '/assets/servo-live.js', '/assets/servo-group.js', '/assets/motion.js', '/assets/motion-math.js', '/assets/motion.css', '/assets/kinematics.json', '/assets/dumbo.svg', '/assets/dumbo.ico', '/assets/style.css', '/assets/deepsea.css','/assets/legacy-theme.css','/assets/legacy-bridge.js', '/assets/layout.js', '/assets/planner.js', '/assets/simulation.js', '/assets/cad-viewer.js',
                               '/assets/model.json', '/assets/model.bin', '/assets/model-manifest.json'):
                file = ROOT/'web'/parsed.path.rsplit('/', 1)[1]
                mime = {'.js':'application/javascript; charset=utf-8','.css':'text/css; charset=utf-8',
                        '.json':'application/json; charset=utf-8','.bin':'application/octet-stream','.ico':'image/x-icon','.svg':'image/svg+xml'}[file.suffix]
                if file.name == 'model.bin' and 'gzip' in self.headers.get('Accept-Encoding', '') and file.with_suffix('.bin.gz').is_file():
                    return self.respond(file.with_suffix('.bin.gz').read_bytes(),mime,headers={'Content-Encoding':'gzip','Vary':'Accept-Encoding'})
                return self.respond(file.read_bytes(), mime)
            legacy={'/test':'test.html','/diagnostics':'index.html','/station':'station.html','/station.html':'station.html','/fusion':'fusion.html','/fusion.html':'fusion.html'}
            if parsed.path in legacy:
                html=(OPTICAL/legacy[parsed.path]).read_text(encoding='utf-8')
                html=html.replace('</head>','<link rel="stylesheet" href="/assets/legacy-theme.css"><script src="/assets/legacy-bridge.js" defer></script></head>')
                return self.respond(html.encode('utf-8'),'text/html; charset=utf-8')
            if parsed.path == '/api/health':
                return self.respond({'app_id': APP_ID, 'version': VERSION, 'port': self.server.server_port})
            if parsed.path == '/gcs/api/workbench':
                return self.respond(app.workbench())
            if parsed.path == '/gcs/api/workspace/export':
                return self.respond(app.export_workspace(), 'application/zip',
                    headers={'Content-Disposition':'attachment; filename="dumbo_workspace.zip"'})
            if parsed.path == '/gcs/api/engineering':
                return self.respond(app.engineering.catalog())
            if parsed.path == '/gcs/api/engineering/campaign':
                return self.respond(app.engineering.campaign(query.get('id',['surface'])[0]))
            if parsed.path == '/gcs/api/engineering/scene':
                return self.respond(app.engineering.scene(query.get('id',['mid_height'])[0]))
            if parsed.path == '/gcs/api/pool-test':
                return self.respond(app.pool_test.snapshot())
            if parsed.path == '/gcs/api/pool-sample':
                return self.respond(app.pool_sample.snapshot())
            if parsed.path == '/gcs/api/engineering/traces':
                return self.respond(app.engineering.traces(query.get('campaign',[''])[0],query.get('id',[''])[0]))
            if parsed.path.startswith('/gcs/api/engineering/artifact/'):
                parts = unquote(parsed.path).split('/',6)
                if len(parts)!=7:raise ValueError('资料路径无效')
                file = app.engineering.artifact(parts[5],parts[6])
                mime = {'.html':'text/html; charset=utf-8','.md':'text/plain; charset=utf-8',
                    '.svg':'image/svg+xml','.png':'image/png','.json':'application/json; charset=utf-8','.csv':'text/csv; charset=utf-8'}[file.suffix.lower()]
                return self.respond(app.engineering.artifact_content(parts[5],file),mime)
            if parsed.path == '/gcs/api/imu/mount':
                with self.server.gcs_control:
                    return self.respond(app.motion.mount())
            if parsed.path == '/gcs/api/board-log':
                return self.respond(movement_logs.fetch(app,query.get('kind',['events'])[0],int(query.get('after',['0'])[0]),int(query.get('end',['0'])[0])))
            if parsed.path == '/gcs/api/board-log/export':
                return self.respond(movement_logs.export(app),'application/x-ndjson; charset=utf-8',headers={'Content-Disposition':'attachment; filename="dumbo-board-log.jsonl"'})
            if parsed.path == '/gcs/api/parameters':
                with self.server.gcs_control:
                    return self.respond(app.parameters.snapshot())
            if parsed.path == '/gcs/api/motion':
                return self.respond({'motion': app.motion.snapshot(), 'draft': app.motion.draft})
            if parsed.path == '/gcs/api/state':
                return self.respond(app.state())
            if parsed.path == '/gcs/api/control-catalog':
                return self.respond(control_catalog())
            if parsed.path == '/gcs/api/discovery':
                return self.respond(app.discovery.snapshot())
            if parsed.path == '/gcs/api/workspace':
                return self.respond({'servos': app.workspace.servos, 'mission': app.workspace.mission,
                    'metrics': mission_metrics(app.workspace.mission), 'fields': FIELDS, 'readbacks': app.readbacks,
                    'records': app.workspace.records(), 'capability': app.capability, 'layout': app.workspace.layout,
                    'ptk_limits': FIELD_LIMITS, 'connections': {'robot':app.workspace.store.load('robot_connection',{}),
                    'beacon':app.server.station.draft['beacon_device']}})
            if parsed.path == '/gcs/api/servos/backups':
                return self.respond({'backups': app.ptk_backups()})
            if parsed.path == '/gcs/api/servos/backup':
                name = query.get('name', [''])[0]
                if name not in {r['name'] for r in app.ptk_backups()}:
                    raise ValueError('请选择本机参数备份')
                return self.respond((app.workspace.store.root/'ptk_backups'/name).read_bytes(), 'application/json; charset=utf-8',
                    headers={'Content-Disposition': f'attachment; filename="{name}"'})
            if parsed.path == '/gcs/api/beacon':
                return self.respond({**app.beacon.snapshot(), 'station': self.server.station.snapshot()})
            if parsed.path == '/gcs/api/frequency-plans':
                try:
                    current=infer_plan(app.beacon.plan(),self.server.station.draft['decoder'])
                    sampling=inspect_sampling(self.server.monitor,app.beacon.plan(),decoder=self.server.station.draft['decoder'])
                except ValueError as error:current=None;sampling={'ready':False,'eyes':[],'issues':[str(error)],'imu_odr_hz':800}
                return self.respond({'plans':list(PLANS.values()),'current':current,'sampling':sampling})
            if parsed.path == '/gcs/api/simulation/status':
                return self.respond(app.simulation.snapshot())
            if parsed.path == '/gcs/api/simulation/context':
                with self.server.gcs_control:
                    return self.respond(capture_context(app))
            if parsed.path == '/gcs/api/simulation/inputs':
                if not app.simulation.result_path:raise ValueError('尚无当前版本预演')
                file=app.simulation.result_path.with_name('sensor_inputs.jsonl')
                return self.respond(file.read_bytes(),'application/x-ndjson; charset=utf-8',
                    headers={'Content-Disposition':'attachment; filename="dumbo_preview_sensor_inputs.jsonl"'})
            if parsed.path == '/gcs/api/simulation/result':
                if not app.simulation.result_path:
                    raise RuntimeError('尚无已完成的合成仿真')
                return self.respond(app.simulation.result_path.read_bytes(),'application/json; charset=utf-8',
                    headers={'Content-Disposition':'attachment; filename="dumbo_synthetic_preview.json"'} if query.get('download') else None)
            if parsed.path == '/gcs/api/export':
                kind = query.get('kind', ['mission'])[0]
                if kind not in ('mission', 'servos', 'events'):
                    raise ValueError('导出类型无效')
                return self.respond(getattr(app.workspace, kind), headers={'Content-Disposition': f'attachment; filename="dumbo_{kind}.json"'})
            if parsed.path in ('/gcs/api/record', '/gcs/api/record.csv'):
                path = app.workspace.record_path(query.get('name', [''])[0])
                if app.workspace.recorder and path.name == app.workspace.record_name:
                    raise RuntimeError('请先结束记录再下载')
                csv = parsed.path.endswith('.csv')
                body = csv_export(path.read_text(encoding='utf-8')).encode('utf-8') if csv else path.read_bytes()
                name = path.stem+'.csv' if csv else path.name
                return self.respond(body, 'text/csv; charset=utf-8' if csv else 'application/x-ndjson; charset=utf-8',
                                    headers={'Content-Disposition': f'attachment; filename="{name}"'})
            return super().do_GET()
        except (ValueError, OSError, RuntimeError, KeyError) as error:
            return self.respond({'error': str(error)}, status=409)

    def do_POST(self):
        app = self.server.app
        # Embedded pages use the same locks, stop generation and device identities.
        legacy_action = None
        legacy_routes = {'/api/station/connect': '/gcs/api/connect',
                         '/api/station/beacon/probe': '/gcs/api/beacon/probe',
                         '/api/station/beacon/control': '/gcs/api/beacon/command'}
        if self.path in legacy_routes:
            legacy_action, self.path = self.path, legacy_routes[self.path]
        if not self.path.startswith('/gcs/api/'):
            if self.path == '/api/connect':
                return self.respond({'error': '请在主地面站的连接面板切换主板'}, status=409)
            if app.source != 'live' and self.path not in ('/api/station/draft','/api/station/import','/api/station/point/delete','/api/station/fit','/api/station/capture/cancel'):
                return self.respond({'error': '当前未连接实机；请在主地面站连接真实设备后操作'}, status=409)
            if self.path in ('/api/fusion/config','/api/fusion/record/start'):
                host=self.headers.get('Host')
                if host not in {f'127.0.0.1:{self.server.server_port}',f'localhost:{self.server.server_port}'} or self.headers.get('Origin',f'http://{host}')!=f'http://{host}':
                    return self.respond({'error':'仅允许本机同源操作'},status=403)
                try:
                    length=int(self.headers.get('Content-Length',0))
                    if not 0<length<=262144 or self.headers.get_content_type()!='application/json':raise ValueError('需要有效的 JSON 请求')
                    payload=json.loads(self.rfile.read(length))
                    if not isinstance(payload,dict):raise ValueError('需要 JSON 对象')
                    with self.server.control_lock:
                        if self.path=='/api/fusion/config':
                            validate_decoder(payload['optical']['decoder'])
                            result=self.server.monitor.fusion.configure(payload)
                        else:result=self.server.monitor.fusion.start_recording()
                    return self.respond(result)
                except (ValueError,KeyError,TypeError) as error:return self.respond({'error':str(error)},status=400)
                except (RuntimeError,OSError) as error:return self.respond({'error':str(error)},status=409)
            return super().do_POST()
        hosts = {f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}'}
        host = self.headers.get('Host')
        if host not in hosts or self.headers.get('Origin', f'http://{host}') != f'http://{host}':
            return self.respond({'error': '仅允许本机同源操作'}, status=403)
        try:
            length = int(self.headers.get('Content-Length', 0))
            unlimited=self.path in ('/gcs/api/replay/load','/gcs/api/mission/save','/gcs/api/simulation/start')
            if length <= 0 or (not unlimited and length>1_000_000) or self.headers.get_content_type() != 'application/json':
                raise ValueError('需要有效的 JSON 请求')
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, dict):
                raise ValueError('请求必须为 JSON 对象')
            if legacy_action == '/api/station/connect':
                body = {'source':'live', 'url':body.get('board_url'), 'device_id':body.get('device_id',app.device_id or 'ac276ed30abc'),
                        'beacon':{'url':body.get('beacon_url'), 'device_id':body.get('beacon_device_id')}}
            request_epoch = self.server.stop_epoch
            if self.path == '/gcs/api/stop' or (self.path=='/gcs/api/pool-sample' and body.get('action') in ('cancel','off')) or (self.path in ('/gcs/api/beacon/command','/gcs/api/servos/live','/gcs/api/servos/group','/gcs/api/servos/auto-center','/gcs/api/motion','/gcs/api/pool-hold') and body.get('action') in ('off','stop')):
                self.server.stop_epoch += 1
            # Serialize source transitions, PTK I/O, and settings mutations.
            urgent_stop=self.path=='/gcs/api/stop' or (self.path in ('/gcs/api/servos/live','/gcs/api/servos/group','/gcs/api/motion') and body.get('action')=='stop')
            with nullcontext() if urgent_stop else self.server.gcs_control:
                if (app.flap_center.snapshot().get('active') and
                    self.path.startswith('/gcs/api/servos/') and
                    self.path != '/gcs/api/servos/auto-center' and body.get('action') != 'stop'):
                    raise RuntimeError('请先停止 flap 自动找中，再修改或读取舵机参数')
                if request_epoch != self.server.stop_epoch and self.path in (
                    '/gcs/api/servos/read', '/gcs/api/servos/write', '/gcs/api/servos/restore', '/gcs/api/servos/live', '/gcs/api/servos/group', '/gcs/api/servos/auto-center', '/gcs/api/motion', '/gcs/api/parameters', '/gcs/api/calibration/capture', '/gcs/api/beacon/command', '/gcs/api/pool-hold','/gcs/api/pool-sample') and body.get('action') not in ('off','stop','cancel'):
                    raise RuntimeError('操作已被较新的停止请求取消')
                if self.path == '/gcs/api/connect':
                    result = app.connect_devices(body)
                elif self.path == '/gcs/api/discovery':
                    if body.get('action', 'scan') != 'scan':
                        raise ValueError('不支持的搜索操作')
                    result = app.discovery.request_scan()
                elif self.path == '/gcs/api/imu/mount':
                    result = app.motion.mount(body)
                elif self.path == '/gcs/api/motion':
                    result = app.motion.command(body)
                elif self.path == '/gcs/api/board-log/clock':
                    result = movement_logs.sync_clock(app)
                elif self.path == '/gcs/api/parameters':
                    result = app.parameters.command(body)
                elif self.path == '/gcs/api/motion/save':
                    result = app.motion.save(body)
                elif self.path == '/gcs/api/servos/auto-center':
                    if body.get('action')=='start':
                        raise RuntimeError('已恢复手动调参，请使用最小位置、中位、最大位置滑块')
                    elif body.get('action')=='stop':
                        app.flap_center.cancel.set()
                        result=app.flap_center.snapshot()
                    else:raise ValueError('自动找中操作无效')
                elif self.path == '/gcs/api/servos/group':
                    if body.get('action') not in ('stop','enable','move','test','configure','reset_fault','power_mode','pwm_frequency','current_protection'):
                        raise ValueError('不支持的联动操作')
                    url = app.require_live()
                    if body.get('action') != 'stop': app.busy()
                    result = app.transport(url, '/api/servos', body)
                    if result.get('device_id') != app.device_id or result.get('accepted') is not True:
                        raise RuntimeError('联动控制未通过设备身份与应答校验')
                elif self.path == '/gcs/api/pool-test/apply':
                    result = app.pool_test.apply(body)
                elif self.path == '/gcs/api/pool-sample':
                    result = app.pool_sample.command(body,request_epoch)
                elif self.path == '/gcs/api/pool-hold':
                    if body.get('action')=='start':
                        result=app.pool_hold.start(body)
                    elif body.get('action')=='stop':
                        result=app.pool_hold.finish()
                    else:raise ValueError('未知垂向试验命令')
                elif self.path == '/gcs/api/servos/save':
                    result = app.workspace.save_servos(body)
                elif self.path == '/gcs/api/servos/identity':
                    result = app.save_servo_identity(body)
                elif self.path == '/gcs/api/servos/read':
                    result = app.read_ptk(body)
                elif self.path == '/gcs/api/servos/write':
                    result = app.change_ptk(body)
                elif self.path == '/gcs/api/servos/live':
                    result = app.servo_live.handle(body)
                elif self.path == '/gcs/api/servos/preview':
                    if type(body.get('servo')) is not int or not 0 <= body['servo'] < 5:
                        raise ValueError('需要 S0～S4 通道')
                    if not app.ptk or app.ptk.servo != body['servo'] or app.source != 'live':
                        raise RuntimeError('请先读取实机参数')
                    result = app.ptk.preview(body.get('parameters'), body.get('snapshot_id'))
                elif self.path == '/gcs/api/servos/restore':
                    result = app.change_ptk(body, restore=True)
                elif self.path == '/gcs/api/mission/save':
                    result = app.workspace.save_mission(body)
                elif self.path == '/gcs/api/beacon/connect':
                    result = app.beacon.connect(body)
                elif self.path == '/gcs/api/beacon/probe':
                    result = app.beacon.connect(app.server.station.draft['beacon_device'])
                elif self.path == '/gcs/api/beacon/save':
                    result = app.beacon.save(body)
                elif self.path == '/gcs/api/beacon/command':
                    if body.get('channels') is not None:
                        app.beacon.save(body)
                    if body.get('action')!='off' and not app.beacon.snapshot()['connected']:
                        app.beacon.connect(body.get('target') or app.server.station.draft['beacon_device'],allow_read_only=True)
                    result = app.beacon.command(body)
                elif self.path == '/gcs/api/layout/save':
                    clean = app.workspace.validate_layout(body.get('layout'))
                    app.beacon.save({'channels': body.get('channels')})
                    app.workspace.store.save('layout', clean)
                    app.workspace.layout = clean
                    result = {'layout': clean, 'beacon': app.beacon.snapshot()}
                elif self.path == '/gcs/api/calibration/capture':
                    result = app.cooperative_capture(body)
                elif self.path == '/gcs/api/simulation/start':
                    result = app.simulation.start(body)
                elif self.path == '/gcs/api/simulation/cancel':
                    result = app.simulation.cancel()
                elif self.path == '/gcs/api/mission/upload':
                    raise RuntimeError('当前主控未实现任务上传与执行接口')
                elif self.path == '/gcs/api/stop':
                    result = app.software_stop()
                elif self.path == '/gcs/api/record/start':
                    app.workspace.record_start(app.source,app.experiment_context())
                    result = {'ok': True}
                elif self.path == '/gcs/api/record/stop':
                    result = app.workspace.record_stop()
                elif self.path == '/gcs/api/replay/load':
                    app.busy()
                    content = app.workspace.record_path(body['name']).read_text(encoding='utf-8') if 'name' in body else body.get('content')
                    app.workspace.load_replay(content)
                    app.retire_monitor()
                    app.prepare_monitor('http://172.20.10.11', '')
                    app.source = 'replay'
                    result = {'ok': True}
                elif self.path == '/gcs/api/replay/control':
                    app.workspace.replay_control(body)
                    result = {'ok': True}
                else:
                    return self.respond({'error': '未找到接口'}, status=404)
            if legacy_action:
                connections = result.get('connections')
                result = self.server.station.snapshot()
                if connections:
                    result['connections'] = connections
            self.respond(result)
        except (ValueError, KeyError, TypeError) as error:
            self.respond({'error': str(error)}, status=400)
        except (OSError, RuntimeError, http.client.HTTPException) as error:
            self.respond({'error': str(error)}, status=409)


def create_server(port=8870, data=None):
    server = ViewerServer(('127.0.0.1', port), Handler)
    server.gcs_control = threading.RLock()
    server.stop_epoch = 0
    server.app = Application(server, data or ROOT/'data')
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8870)
    parser.add_argument('--data', type=Path)
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--page', choices=('parameters','overview','motion','servos','monitor','diagnostics','calibrate','beacons','fusion','layout','sensors','mission','simulation','records','settings','engineering'), default='overview')
    parser.add_argument('--fusion-config', type=Path)
    parser.add_argument('--no-discovery', action='store_true',help='本地预览不自动搜索或连接硬件')
    args = parser.parse_args()
    try:
        server = create_server(args.port, args.data)
    except OSError:
        try:
            existing = request_json(f'http://127.0.0.1:{args.port}', '/api/health')
        except (OSError, ValueError, RuntimeError):
            raise SystemExit(f'端口 {args.port} 已被其他程序占用，请使用 --port 指定新端口')
        if existing.get('app_id') != APP_ID:
            raise SystemExit('端口由其他应用使用，未打开错误页面')
        if not args.no_browser:
            webbrowser.open(f'http://127.0.0.1:{args.port}/#{args.page}')
        return
    threading.Thread(target=server.app.worker, daemon=True).start()
    threading.Thread(target=server.app.motion_worker, daemon=True).start()
    if args.no_discovery:
        server.app.discovery.cancel()
    threading.Thread(target=server.app.discovery.worker, daemon=True).start()
    threading.Thread(target=server.app.pool_hold.worker, daemon=True).start()
    threading.Thread(target=server.app.beacon_worker, daemon=True).start()
    if args.fusion_config:
        server.monitor.fusion.configure(json.loads(args.fusion_config.read_text(encoding='utf-8-sig')))
    redirects=[]
    if args.port==8870 and args.data is None:
        from legacy_redirects import start_redirects
        redirects=start_redirects(server.server_port)
    url = f'http://127.0.0.1:{server.server_port}/#{args.page}'
    print(f'Dumbo Ground Station {VERSION} | {url} | automatic controller discovery', flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=.3)
    except KeyboardInterrupt:
        pass
    finally:
        server.app.stop.set()
        with server.gcs_control:server.app.pool_hold.finish('地面站关闭')
        server.app.retire_monitor()
        server.app.workspace.record_stop()
        for redirect in redirects:
            redirect.shutdown()
            redirect.server_close()
        server.server_close()


if __name__ == '__main__':
    main()
