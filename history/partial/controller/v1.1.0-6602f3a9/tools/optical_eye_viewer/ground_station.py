"""Persistent calibration workspace. No hardware command runs on import or load."""
from __future__ import annotations

import copy
import hashlib
import http.client
import ipaddress
import json
import math
from pathlib import Path
import statistics
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from urllib.parse import urlsplit

from fusion_calibrate import fit_calibration, template
from fusion_observations import load_config

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[3]
DATA = WORKSPACE / 'outputs' / 'optical_ground_station_20261024'


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('请填写有限的数值，未知值请保留空白')
    return float(value)


def vector(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError('坐标或姿态必须有三个分量')
    return [number(x) for x in value]


def quaternion(rpy):
    r, p, y = [math.radians(x)/2 for x in vector(rpy)]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
            cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy]


def rotate(q, v, inverse=False):
    w, x, y, z = q
    if inverse:
        x, y, z = -x, -y, -z
    t = [2*(y*v[2]-z*v[1]), 2*(z*v[0]-x*v[2]), 2*(x*v[1]-y*v[0])]
    return [v[0]+w*t[0]+y*t[2]-z*t[1], v[1]+w*t[1]+z*t[0]-x*t[2], v[2]+w*t[2]+x*t[1]-y*t[0]]


def local_url(value):
    parsed = urlsplit(value if '://' in value else 'http://'+value)
    if parsed.scheme != 'http' or parsed.username or parsed.password or parsed.query or parsed.fragment or parsed.path not in ('', '/'):
        raise ValueError('请输入不含路径或凭据的 http://局域网IP:端口')
    try:
        address = ipaddress.ip_address(parsed.hostname)
    except ValueError:
        raise ValueError('设备地址请使用明确的局域网 IP')
    if not (address.is_private or address.is_loopback) or address.is_unspecified or address.is_multicast:
        raise ValueError('仅支持局域网设备地址')
    host='['+address.compressed+']' if address.version==6 else address.compressed
    return f'http://{host}'+(f':{parsed.port}' if parsed.port else '')


def http_json(url, path, payload=None):
    parsed = urlsplit(local_url(url))
    connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80, timeout=3)
    try:
        connection.request('GET' if payload is None else 'POST', path,
            None if payload is None else json.dumps(payload),
            {'Content-Type':'application/json', 'Connection':'close'})
        response = connection.getresponse()
        content = response.read(262145)
        if len(content) > 262144:
            raise ValueError('设备响应过大')
        if response.status != 200:
            raise RuntimeError(f'设备 HTTP {response.status}: '+content.decode('utf-8',errors='replace')[:160])
        return json.loads(content)
    finally:
        connection.close()  # Do not add a persistent board socket; never retry POST.


def default_draft():
    signature = 'Rf=22M;Cf=47pF;post=1k+3.3uF;manual_fixed'
    return {'schema_version':1, 'name':'头部双眼与场地信标', 'installation':'moving_eyes', 'left_eye':0,
        'geometry_source':'', 'geometry_confirmed':False,
        'decoder':{'source':'configured_beacons','window_s':.75,'update_interval_ms':100},
        'eyes':[{'id':f'eye{i}','label':'左眼' if i==0 else '右眼','enabled':True,
                 'hardware_eye_index':i,'position_m':[None]*3,'rpy_deg':[None]*3,
                 'gain_generation':0,'gain_signature':signature} for i in range(2)],
        'beacons':[{'id':f'beacon{i+1}','label':f'信标 {i+1}', 'enabled':i<2,
                    'frequency_hz':([8,13]+[None]*3)[i], 'channel':i+1,
                    'position_m':[None]*3} for i in range(5)],
        'initial':{'position_m':[None]*3,'rpy_deg':[None]*3,'velocity_mps':[0,0,0],
                   'gyro_bias_rps':[0,0,0], 'source':'','confirmed':False},
        'fusion_options':{'attitude_mode':'imu_relative','minimum_amplitude_mv':.4,
                          'minimum_amplitude_snr':6.,'maximum_bearing_residual_deg':20.},
        'reference':{'description':'','uncertainty_deg':1.0,
                     'accepted_rms_error_deg':2.0,'accepted_max_error_deg':5.0,
                     'max_incidence_deg':30.0},
        'beacon_device':{'url':'','device_id':''}}


class GroundStation:
    def __init__(self, monitor, trial, *, root=None, transport=None):
        self.monitor, self.trial = monitor, trial
        self.root = Path(root or DATA)
        self.lock = threading.RLock()
        self.beacon_control_lock = threading.Lock()
        self.beacon_generation = 0
        self.transport = transport or http_json
        self.capture_cancel = threading.Event()
        self.capture = {'state':'idle','message':'尚未采点'}
        self.beacon_status = {'connected':False,'message':'尚未核对独立信标控制器'}
        self.draft, self.points, self.bundles = default_draft(), {'eye0':[],'eye1':[]}, {}
        self.revision = 0
        self.run_ids = {'training':uuid.uuid4().hex, 'holdout':uuid.uuid4().hex}
        try:
            saved = json.loads((self.root/'workspace.json').read_text(encoding='utf-8'))
            self.draft = self._validate_draft(saved['draft'])
            self.points, self.bundles = saved.get('points',self.points), saved.get('bundles',{})
            self.run_ids = saved.get('run_ids',self.run_ids)
            self._preview_decoder()
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise RuntimeError(f'光学校准配置读取失败，原文件已保留：{self.root / "workspace.json"}') from error

    def _write(self, name, data):
        self.root.mkdir(parents=True, exist_ok=True)
        target = self.root/name
        target.parent.mkdir(parents=True,exist_ok=True)
        temp = target.with_suffix(target.suffix+'.tmp')
        temp.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
        temp.replace(target)

    def _persist(self):
        self._write('workspace.json', {'draft':self.draft,'points':self.points,'bundles':self.bundles,'run_ids':self.run_ids})

    @staticmethod
    def _validate_draft(data):
        data = copy.deepcopy(data)
        data.setdefault('left_eye', 0)
        if type(data['left_eye']) is not int or data['left_eye'] not in (0, 1):
            raise ValueError('左右眼分配必须选择硬件 eye0 或 eye1')
        if data.get('schema_version') != 1 or data.get('installation') not in ('moving_eyes','moving_beacons'):
            raise ValueError('安装方式无效')
        eyes, beacons = data.get('eyes'), data.get('beacons')
        if not isinstance(eyes,list) or len(eyes)!=2 or not isinstance(beacons,list) or not 1<=len(beacons)<=16:
            raise ValueError('需要左右两只眼的配置和1～16个信标定义')
        for group in (eyes,beacons):
            ids = [x.get('id') for x in group]
            if any(not isinstance(x,str) or not x or len(x)>40 for x in ids) or len(set(ids))!=len(ids):
                raise ValueError('眼或信标ID必须唯一')
            for item in group:
                if not isinstance(item.get('enabled'),bool):
                    raise ValueError('启用状态无效')
                if any(v is not None and not math.isfinite(number(v)) for v in item['position_m']):
                    raise ValueError('坐标无效')
                if len(item['position_m'])!=3:
                    raise ValueError('请填三维坐标')
        for index, eye in enumerate(eyes):
            if eye.get('hardware_eye_index')!=index or eye['id']!=f'eye{index}':
                raise ValueError('原始硬件ID固定对应eye0/0x44与eye1/0x45；逻辑左右由left_eye指定')
            eye['label'] = '左眼' if index == data['left_eye'] else '右眼'
            if len(eye['rpy_deg'])!=3:
                raise ValueError('眼安装姿态需要三个角')
            for value in eye['rpy_deg']:
                if value is not None: number(value)
            if isinstance(eye['gain_generation'],bool) or not isinstance(eye['gain_generation'],int) or eye['gain_generation']<0 or not eye['gain_signature'].strip():
                raise ValueError('请记录每只眼的实际阻容/介质版本和非负整数增益代次')
        active = [b for b in beacons if b['enabled']]
        frequencies = [number(b['frequency_hz']) for b in active]
        if any(not 0<x<=1000 for x in frequencies):
            raise ValueError('信标频率必须为正数且不超过 1000 Hz')
        if not any(e['enabled'] for e in eyes):
            raise ValueError('至少启用一只眼')
        if data['decoder']['source'] not in ('board_led_profile','configured_beacons') or not .1<=number(data['decoder']['window_s'])<=10:
            raise ValueError('解调来源或窗口无效')
        if not 50<=number(data['decoder']['update_interval_ms'])<=2000:
            raise ValueError('计算间隔应为50～2000ms')
        if not isinstance(data.get('geometry_confirmed'),bool) or not isinstance(data.get('geometry_source'),str) or not isinstance(data.get('name'),str):
            raise ValueError('工程名或测量来源无效')
        initial=data['initial']
        initial.setdefault('gyro_bias_rps', [0.,0.,0.])
        for key in ('position_m','rpy_deg','velocity_mps'):
            if not isinstance(initial[key],list) or len(initial[key])!=3: raise ValueError('初态需要三轴数值')
            for value in initial[key]:
                if value is not None: number(value)
        if not isinstance(initial['confirmed'],bool) or not isinstance(initial['source'],str): raise ValueError('初态确认或来源无效')
        initial['gyro_bias_rps'] = vector(initial['gyro_bias_rps'])
        options = data.setdefault('fusion_options', copy.deepcopy(default_draft()['fusion_options']))
        if not isinstance(options,dict) or set(options) != set(default_draft()['fusion_options']):
            raise ValueError('融合设置字段不完整或含未知字段')
        if options['attitude_mode'] not in ('joint','imu_relative'):
            raise ValueError('请选择IMU相对姿态约束或光学惯性联合姿态')
        if not 0 < number(options['minimum_amplitude_mv']) <= 1000:
            raise ValueError('调制总幅度下限应在0～1000 mV之间且大于0')
        if not 0 < number(options['minimum_amplitude_snr']) <= 1000000:
            raise ValueError('最小信噪比必须大于0且不超过1000000')
        if not 0 < number(options['maximum_bearing_residual_deg']) <= 180:
            raise ValueError('最大方向偏差必须大于0且不超过180°')
        ref=data['reference']
        if not isinstance(ref['description'],str): raise ValueError('参考方法无效')
        for key in ('uncertainty_deg','accepted_rms_error_deg','accepted_max_error_deg','max_incidence_deg'):
            if number(ref[key])<=0: raise ValueError('参考不确定度与验收门限必须大于0')
        if ref['accepted_rms_error_deg']>ref['accepted_max_error_deg'] or not 1<=ref['max_incidence_deg']<=60:
            raise ValueError('复验门限或入射角范围无效')
        if not isinstance(data['beacon_device']['device_id'],str): raise ValueError('设备ID无效')
        for b in beacons:
            if isinstance(b['channel'],bool) or not isinstance(b['channel'],int) or not 1<=b['channel']<=10:
                raise ValueError('信标输出通道应为1～10的整数')
        if data['beacon_device']['url']:
            data['beacon_device']['url'] = local_url(data['beacon_device']['url'])
        return data

    def busy(self):
        s = self.monitor.fusion.snapshot()
        if s['active'] or s['recording'] or self.trial.snapshot()['recording']:
            raise RuntimeError('请先停止融合及测试、结束联合记录，再修改标定或控制设备')

    def save_draft(self, data):
        self.busy()
        data = self._validate_draft(data)
        with self.lock:
            if self.capture['state']=='running':
                raise RuntimeError('请先取消当前采点')
            if self.draft['installation']!=data['installation']:
                data['geometry_confirmed']=False
            self._write('revisions/'+datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:6]+'.json',
                {'draft':self.draft,'points':self.points,'bundles':self.bundles})
            plan=lambda d:(d['decoder'],[(b['id'],b['frequency_hz'],b['channel']) for b in d['beacons'] if b['enabled']])
            if self.beacon_status.get('capabilities',{}).get('active') and (
                    plan(self.draft)!=plan(data) or self.draft['beacon_device']!=data['beacon_device']):
                raise RuntimeError('信标正在输出，请先关闭信标，再修改频率、通道或设备')
            geometry=lambda d:(d['installation'],[(e['position_m'],e['rpy_deg']) for e in d['eyes']],
                               [(b['id'],b['position_m']) for b in d['beacons']])
            if plan(self.draft)!=plan(data):
                self.points={'eye0':[],'eye1':[]};self.bundles={}
            elif geometry(self.draft)!=geometry(data):
                for eye_id,points in self.points.items():
                    if any(p.get('reference_method')=='world_beacon' for p in points):
                        self.points[eye_id]=[p for p in points if p.get('reference_method')!='world_beacon']
                        self.bundles.pop(eye_id,None)
            if self.draft['reference']!=data['reference']:
                self.bundles={}
            for old,new in zip(self.draft['eyes'],data['eyes']):
                if (old['gain_signature'],old['gain_generation']) != (new['gain_signature'],new['gain_generation']):
                    self.points[new['id']] = []
                    self.bundles.pop(new['id'],None)
            self.draft = data
            self.revision += 1
            self._persist()
            self.monitor.fusion.clear_configuration()
            self._preview_decoder()
        return self.snapshot()

    def _preview_decoder(self):
        d=self.draft
        config=None
        active=[b for b in d['beacons'] if b['enabled']]
        distinct=len({b['frequency_hz'] for b in active})==len(active)
        if d['decoder']['source']=='configured_beacons' and (not active or not distinct):
            config={'valid':False,'profile':'configured_beacons','reason':'no_active_carriers' if not active else 'ambiguous_duplicate_carriers','frequencies_hz':[],'window_s':d['decoder']['window_s'],'update_interval_ms':d['decoder']['update_interval_ms']}
        elif d['decoder']['source']=='configured_beacons':
            config={'valid':True,'profile':'configured_beacons','active':False,
                'frequencies_hz':[b['frequency_hz'] for b in d['beacons'] if b['enabled']],
                'window_s':d['decoder']['window_s'],'update_interval_ms':d['decoder']['update_interval_ms'],
                'command_id':'station_'+hashlib.sha256(json.dumps(d['decoder'],sort_keys=True).encode()+str(self.revision).encode()).hexdigest()[:12]}
            cap=self.beacon_status.get('capabilities',{})
            config.update(beacon_active=bool(self.beacon_status.get('connected') and cap.get('running')),beacon_mode=cap.get('mode','unknown'),
                beacon_device_id=self.draft['beacon_device']['device_id'])
            # Beacon and ADC clocks are independent. Never use remote phase_start_us
            # as the receiver's frame cutoff; only invalidate the decoder epoch.
            config['command_id']+='_'+str(cap.get('applied_command_id',0))+'_'+str(cap.get('mode','unknown'))
        with self.monitor.lock:
            if self.monitor.station_decoder!=config:
                self.monitor.station_decoder=config
                self.monitor.codes_cursor=[None,None]

    def _build(self):
        cfg = json.loads((ROOT/'fusion_config.example.json').read_text(encoding='utf-8'))
        d, missing = self.draft, []
        moving = d['installation']=='moving_eyes'
        cfg['fusion']['mode']=d['installation']
        options = d['fusion_options']
        cfg['fusion']['attitude_mode'] = options['attitude_mode']
        cfg['fusion']['max_bearing_residual_rad'] = math.radians(options['maximum_bearing_residual_deg'])
        cfg['fusion']['eyes'], cfg['fusion']['beacons'], cfg['optical']['eyes'] = {}, {}, {}
        active = [b for b in d['beacons'] if b['enabled']]
        if not active:missing.append('尚未启用信标；控灯允许全部关闭')
        if len({b['frequency_hz'] for b in active})!=len(active):missing.append('同频灯不能独立辨认；控灯允许同频，方向标定需不同载频')
        cfg['optical']['decoder']={**d['decoder'],'frequencies_hz':[b['frequency_hz'] for b in active]}
        cfg['optical']['maximum_window_s']=max(1.0,d['decoder']['window_s'])
        base = json.loads((ROOT/'fusion_config.example.json').read_text(encoding='utf-8'))['optical']['eyes']['eye0']
        mapping = {str(i+1):b['id'] for i,b in enumerate(active)}
        geometry_ok = bool(d.get('geometry_confirmed') and d.get('geometry_source','').strip())
        if not geometry_ok: missing.append('在“安装与场地”填写独立测量来源并确认坐标及轴向')
        for eye in (e for e in d['eyes'] if e['enabled']):
            try:
                pos, q = vector(eye['position_m']), quaternion(eye['rpy_deg'])
            except (ValueError,TypeError):
                pos=q=None
                missing.append(eye['label']+'：缺安装位置或姿态')
            measured = geometry_ok and pos is not None
            cfg['fusion']['eyes'][eye['id']]={'calibrated':measured,
                'p_body_m' if moving else 'p_world_m':pos if measured else None,
                'q_body_eye_wxyz' if moving else 'q_world_eye_wxyz':q if measured else None}
            opt=copy.deepcopy(base)
            opt['gates']['minimum_amplitude_v'] = options['minimum_amplitude_mv']/1000.
            opt['gates']['minimum_amplitude_snr'] = options['minimum_amplitude_snr']
            opt.update(hardware_eye_index=eye['hardware_eye_index'],id_mapping=mapping)
            opt['gain'].update(generation=eye['gain_generation'],signature=eye['gain_signature'])
            opt['direction_model'].update(gain_generation=eye['gain_generation'],gain_signature=eye['gain_signature'])
            cfg['optical']['eyes'][eye['id']]=opt
        for b in active:
            try: pos=vector(b['position_m'])
            except (ValueError,TypeError):
                pos=None
                missing.append(b['label']+'：缺三维坐标')
            cfg['fusion']['beacons'][b['id']]={'position_world_m' if moving else 'position_body_m':pos}
        initial = d['initial']
        try:
            p,q,v=vector(initial['position_m']),quaternion(initial['rpy_deg']),vector(initial['velocity_mps'])
            if not initial.get('confirmed') or not initial.get('source','').strip(): raise ValueError('初态未确认')
            cfg['initial_state']={'time_s':0,'p_m':p,'q_wxyz':q,'v_mps':v,'bg_rps':list(initial['gyro_bias_rps']),'ba_mps2':[0,0,0],
                'covariance_std':[.05]*3+[.1]*3+[.0872665]*3+[.02]*3+[.1]*3,
                'epoch':'pending_live_initialization','source':initial['source']+'；陀螺零偏采用已填写初值和保守不确定度；加计零偏为0先验'}
        except (ValueError,TypeError): missing.append('缺独立确认的当前初始位置、姿态、速度及来源')
        # Drafts with incomplete geometry stay unconfigured, including all unknown fields.
        geometry_complete = geometry_ok and all(e['calibrated'] for e in cfg['fusion']['eyes'].values()) and all(
            next(iter(b.values())) is not None for b in cfg['fusion']['beacons'].values())
        if geometry_complete:
            cfg['provenance']='measured'
            cfg['fusion']['calibration_id']='ground_station_'+hashlib.sha256(json.dumps(d,sort_keys=True).encode()).hexdigest()[:12]
            for eye_id,opt in cfg['optical']['eyes'].items():
                bundle=self.bundles.get(eye_id)
                if bundle and bundle.get('provenance')=='measured' and (bundle['gain_generation'],bundle['gain_signature'])==(opt['gain']['generation'],opt['gain']['signature']):
                    opt['direction_model']=copy.deepcopy(bundle['direction_model'])
                    opt['gates']['sigma_floor_rad']=max(opt['gates']['sigma_floor_rad'],math.radians(bundle['reference']['uncertainty_deg']))
                else: missing.append(eye_id+'：缺通过独立留出验证的方向标定')
        else:
            for eye in cfg['optical']['eyes']: missing.append(eye+'：方向模型待安装（先补齐安装与场地几何）')
        cfg['description']=d['name']+'；由地面站测量记录生成；'+d.get('geometry_source','')
        ready=False
        if not missing:
            load_config(cfg,require_calibrated=True)
            ready=True
        return cfg,missing,ready

    def snapshot(self):
        with self.lock:
            config,missing,ready=self._build()
            firmware_found=(WORKSPACE/'firmware/beacon/main/app_main.c').is_file()
            protocol_verified=bool(self.beacon_status.get('connected') and self.beacon_status.get('control_supported'))
            project_message=('独立信标设备身份和控灯协议已确认' if protocol_verified else
                '独立信标固件已找到；请核对设备身份和控灯协议' if firmware_found else
                '独立信标固件未找到；请核对设备身份和控灯协议')
            return {'draft':copy.deepcopy(self.draft),'points':copy.deepcopy(self.points),
                'models':{k:v['report'] for k,v in self.bundles.items()},
                'capture':copy.deepcopy(self.capture),'ready':ready,'missing':missing,
                'beacon_device':copy.deepcopy(self.beacon_status),'revision':self.revision,
                'saved':(self.root/'workspace.json').is_file(),
                'project':{'path':'E:/lceda-pro/Project/水下光学信标.eprj2',
                    'revision':'R8 主板与五灯头','heads':5,'channels':10,
                    'firmware_found':firmware_found,'message':project_message}}

    def export(self, kind='workspace'):
        with self.lock:
            if kind=='config':
                config,missing,ready=self._build()
                if not ready: raise RuntimeError('正式配置尚不完整：'+'；'.join(missing))
                return config
            return {'schema_version':1,'artifact_type':'optical_ground_station_workspace',
                'draft':copy.deepcopy(self.draft),'points':copy.deepcopy(self.points),
                'bundles':copy.deepcopy(self.bundles),'run_ids':self.run_ids}

    def import_workspace(self, data):
        self.busy()
        if data.get('artifact_type')!='optical_ground_station_workspace': raise ValueError('请选择地面站工程包')
        draft=self._validate_draft(data['draft'])
        with self.lock:
            if self.capture['state']=='running': raise RuntimeError('请先取消采点')
            # Imported packages are never silently accepted as measured evidence.
            self._write('imports/'+uuid.uuid4().hex+'.json',data)
            self.draft=draft
            self.draft['geometry_confirmed']=False
            self.draft['initial']['confirmed']=False
            # Import settings only. Foreign evidence cannot acquire measured provenance.
            self.points={'eye0':[],'eye1':[]}
            self.bundles={}
            self.run_ids={k:uuid.uuid4().hex for k in ('training','holdout')}
            self.revision+=1
            self._persist()
            self.monitor.fusion.clear_configuration()
            self._preview_decoder()
        return self.snapshot()

    def activate(self):
        self.busy()
        config=self.export('config')
        self.monitor.fusion.configure(config)
        with self.lock: self._write('profiles/'+datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:6]+'.json',config)
        return self.snapshot()

    def _reference(self, payload):
        method=payload.get('reference_method','angles')
        if method=='angles':
            angles=payload.get('angles_deg')
            if not isinstance(angles,list) or len(angles)!=2 or any(abs(number(v))>60 for v in angles): raise ValueError('请输入两个独立测得的投影角，范围±60°')
            return {'angles_deg':angles}
        if method=='eye_position':
            p=vector(payload['source_position_eye_m'])
        elif method=='world_beacon':
            d=self.draft
            if d['installation']!='moving_eyes' or not d['geometry_confirmed'] or not d['geometry_source'].strip():
                raise ValueError('场地信标采点需先独立测量并确认头部眼—IMU外参')
            eye=next(e for e in d['eyes'] if e['id']==payload['eye_id'])
            beacons=[b for b in d['beacons'] if b['enabled']]
            b=beacons[payload['code_id']-1]
            pose=payload['known_body_pose']
            bw=vector(b['position_m']); bp=vector(pose['position_m']); bq=quaternion(pose['rpy_deg'])
            body_ray=rotate(bq,[a-c for a,c in zip(bw,bp)],inverse=True)
            p=rotate(quaternion(eye['rpy_deg']),[a-c for a,c in zip(body_ray,vector(eye['position_m']))],inverse=True)
        else: raise ValueError('未知参考方法')
        if p[2]<=0 or math.sqrt(sum(x*x for x in p))<.01: raise ValueError('参考光源必须在该眼前方，距离不能小于1cm')
        return {'source_position_eye_m':p}

    def capture_start(self,payload):
        self.busy()
        if payload.get('confirm_reference') is not True: raise ValueError('请先确认光源/头部已停稳，参考值来自独立测量')
        with self.lock:
            if self.capture['state']=='running': raise RuntimeError('已有采点任务')
            eye=next((e for e in self.draft['eyes'] if e['id']==payload.get('eye_id') and e['enabled']),None)
            if not eye: raise ValueError('请先启用所选光学眼')
            code_id=payload.get('code_id')
            if isinstance(code_id,bool) or not isinstance(code_id,int) or not 1<=code_id<=len([b for b in self.draft['beacons'] if b['enabled']]): raise ValueError('信标解调ID无效')
            if payload.get('split') not in ('training','holdout'): raise ValueError('请选择训练或独立复验')
            if not self.draft['reference']['description'].strip(): raise ValueError('请先填写参考测量方法/夹具/环境说明并保存')
            reference=self._reference(payload)
            with self.monitor.lock:
                generation=self.monitor.generation
                board_id=(self.monitor.board or {}).get('device_id')
                boot=(self.monitor.eyes or {}).get('board_boot_id')
                board_now=self.monitor.board_time_anchor+max(0,time.monotonic()-self.monitor.board_time_received)
            if not board_id or boot is None: raise RuntimeError('主板未在线，请先连接设备')
            self.capture_cancel=threading.Event()
            self.capture={'state':'running','eye_id':eye['id'],'split':payload['split'],'collected':0,'target':5,
                'message':'等待停稳后新的完整窗口；每点采5个互不重叠有效窗口','rejected':{},'started':time.time()}
            task=(copy.deepcopy(payload),copy.deepcopy(eye),reference,generation,board_id,boot,board_now,self.revision,self.capture_cancel)
            threading.Thread(target=self._capture,args=task,name='station-calibration-point',daemon=True).start()
        return self.snapshot()

    def _capture(self,payload,eye,reference,generation,device,boot,board_now,revision,cancel):
        windows=[]; last_end=board_now*1e6; index=eye['hardware_eye_index']
        deadline=time.monotonic()+max(25,self.draft['decoder']['window_s']*20)
        try:
            while len(windows)<5:
                if cancel.is_set(): raise RuntimeError('采点已取消')
                if time.monotonic()>deadline: raise RuntimeError('未采满5个有效独立窗口；检查信标ID、光照、运动与采样中断')
                with self.monitor.lock:
                    if self.monitor.generation!=generation or (self.monitor.board or {}).get('device_id')!=device or (self.monitor.eyes or {}).get('board_boot_id')!=boot:
                        raise RuntimeError('设备连接或启动代次改变，请重新采点')
                    result=copy.deepcopy(self.monitor.codes[index])
                    age=time.monotonic()-self.monitor.codes_updated[index]
                    imu=copy.deepcopy(self.monitor.imu)
                    frames=list(self.monitor.frames)
                start,end=result.get('window_start_us',0),result.get('window_end_us',0)
                if end<=last_end or start<last_end:
                    cancel.wait(.08); continue
                reason=''
                entry=next((e for e in result.get('ids',[]) if e.get('id')==payload['code_id']),{})
                if age>1 or not result.get('valid'): reason=result.get('reason','stale') if age<=1 else 'stale'
                elif any(result.get('near_rail_fraction_abcd',[])): reason='saturated'
                elif not entry.get('present'): reason='id_missing'
                elif not all(isinstance(entry.get(k),(int,float)) and math.isfinite(entry[k]) for k in ('u','v')): reason='invalid_uv'
                elif max(entry.get('u_std',1) or 0,entry.get('v_std',1) or 0)>.1: reason='uncertain_direction'
                elif imu.get('fresh') and math.sqrt(sum(x*x for x in imu.get('gyro_rps',[0,0,0])))>.05: reason='keep_still'
                raw=[f for f in frames if f['eye']==index and start<=f['t_us']<=end]
                if not reason and (not raw or any((b['counter_ch'][0]-a['counter_ch'][-1])%256!=1
                    for a,b in zip(raw,raw[1:]))): reason='raw_gap'
                last_end=end
                with self.lock:
                    if revision!=self.revision: raise RuntimeError('配置改变，采点已失效')
                    if reason:
                        rejected=self.capture['rejected']; rejected[reason]=rejected.get(reason,0)+1
                        self.capture['message']='等待有效窗口：'+reason
                    else:
                        windows.append({'u':entry['u'],'v':entry['v'],'window_start_us':start,'window_end_us':end,
                            'snr':entry.get('amplitude_to_uncertainty'),'raw_frames':raw})
                        self.capture.update(collected=len(windows),message=f'已采{len(windows)}/5个独立窗口，请继续保持静止')
                cancel.wait(.08)
            token=uuid.uuid4().hex
            if max(statistics.stdev(w[k] for w in windows) for k in ('u','v'))>.05:
                raise RuntimeError('该点窗口间漂移过大，请停稳光源和眼板后重新采集')
            sample={'sample_id':token,'recording_id':self.run_ids[payload['split']],
                'eye_id':eye['id'],'gain_generation':eye['gain_generation'],'gain_signature':eye['gain_signature'],
                'u':statistics.median(w['u'] for w in windows),'v':statistics.median(w['v'] for w in windows),
                **reference,'valid':True,'saturated':False,'split':payload['split'],
                'label':str(payload.get('label',''))[:80],'device_id':device,'board_boot_id':boot,
                'code_id':payload['code_id'],'independent_windows':5,
                'reference_method':payload.get('reference_method','angles'),
                'uv_std':[statistics.stdev(w[k] for w in windows) for k in ('u','v')],
                'raw_file':'points/'+token+'.json','captured_utc':datetime.now().isoformat()}
            with self.lock:
                self._write(sample['raw_file'],{'sample':sample,'reference_request':payload,'windows':windows})
                self.points.setdefault(eye['id'],[]).append(sample)
                self.bundles.pop(eye['id'],None)
                self.capture.update(state='completed',message='采点完成；原始窗口已保存，请移动到下一个独立参考位置')
                self._persist()
        except Exception as error:
            with self.lock: self.capture.update(state='cancelled' if cancel.is_set() else 'error',message=str(error))

    def fit(self,eye_id):
        self.busy()
        with self.lock:
            if self.capture['state']=='running': raise RuntimeError('请等待当前采点结束')
            eye=next((e for e in self.draft['eyes'] if e['id']==eye_id),None)
            if eye is None: raise ValueError('未知光学眼')
            records=self.points.get(eye_id,[])
            data=template(eye_id,eye['gain_generation'],eye['gain_signature'])
            token=uuid.uuid4().hex[:12]
            ref=self.draft['reference']
            data.update(calibration_id='measured_'+token,fit_dataset_id=self.run_ids['training'],
                validation_dataset_id=self.run_ids['holdout'],
                reference={'kind':'independent_instrument','description':ref['description'],
                    'independent_of_optical':True,'uncertainty_deg':ref['uncertainty_deg']})
            data['settings'].update(accepted_rms_error_deg=ref['accepted_rms_error_deg'],
                accepted_max_error_deg=ref['accepted_max_error_deg'],max_incidence_deg=ref['max_incidence_deg'])
            for split in ('training','holdout'): data[split]=[r for r in records if r['split']==split]
            raw=json.dumps(data,sort_keys=True,ensure_ascii=False).encode()
            result=fit_calibration(data)
            result['input_sha256']=hashlib.sha256(raw).hexdigest()
            self._write('calibrations/'+eye_id+'_'+token+'_input.json',data)
            self._write('calibrations/'+eye_id+'_'+token+'.json',result)
            self.bundles[eye_id]=result
            self._persist()
        return self.snapshot()

    def delete_point(self,eye_id,sample_id):
        self.busy()
        with self.lock:
            if self.capture['state']=='running': raise RuntimeError('请先取消采点')
            self.points[eye_id]=[p for p in self.points[eye_id] if p['sample_id']!=sample_id]
            self.bundles.pop(eye_id,None)
            self._persist()  # Raw evidence is retained.
        return self.snapshot()

    def board_command(self,payload):
        self.busy()
        with self.lock:
            if self.capture['state']=='running': raise RuntimeError('请先取消或完成方向采点')
        kind,action=payload.get('kind'),payload.get('action')
        peak = payload.get('peak', 32)
        if kind == 'led' and (isinstance(peak, bool) or not isinstance(peak, int) or not 0 <= peak <= 255):
            raise ValueError('亮度应为0～255的整数')
        allowed={'eye':('dark','flat','save','reload','cancel','rescan'),
            'imu':('calibrate','accel_calibrate','stop'),'led':('led1','led2','both','restore')}
        if kind not in allowed or action not in allowed[kind]: raise ValueError('不支持的校准命令')
        if kind=='eye' and (isinstance(payload.get('eye'),bool) or payload.get('eye') not in (0,1)):
            raise ValueError('眼地址无效')
        if action in ('dark','flat','calibrate','accel_calibrate','led1','led2','both') and payload.get('confirm_setup') is not True:
            raise ValueError('请确认已经按页面提示准备好实物')
        with self.monitor.lock: url,expected=self.monitor.url,self.monitor.device_id
        identity=self.transport(url,'/api/status')
        if identity.get('device_id')!=expected: raise RuntimeError('主板身份不符')
        if kind=='eye' and action in ('dark','flat','save','reload','cancel','rescan'):
            index=payload.get('eye')
            if isinstance(index,bool) or index not in (0,1): raise ValueError('眼地址无效')
            result=self.transport(url,'/api/eyes',{'action':action,'eye':index})
        elif kind=='imu' and action in ('calibrate','accel_calibrate','stop'):
            result=self.transport(url,'/api/nav',{'action':action})
        elif kind=='led' and action in ('led1','led2','both','restore'):
            result=self.transport(url,'/api/led-test',{'mode':action,'profile':'fast','peak':peak,'lease_ms':60000})
        else: raise ValueError('不支持的校准命令')
        return {'accepted':result,'message':'命令已受理；完成及保存状态以设备回读为准'}

    def _beacon_plan(self, duty_percent=10):
        duty=number(duty_percent)
        if not 5<=duty<=50 or abs(duty*10-round(duty*10))>1e-6:
            raise ValueError('亮灯占空比应为5～50%，步进0.1%')
        if self.draft['decoder']['source']!='configured_beacons':
            raise ValueError('请先选择“场地独立信标”解调来源并保存')
        active=[b for b in self.draft['beacons'] if b['enabled']]
        if not 1<=len(active)<=10 or len({b['channel'] for b in active})!=len(active):
            raise ValueError('启用的信标须对应1～10个互不重复的输出通道')
        channels={}
        for b in active:
            frequency=number(b['frequency_hz'])
            if not 1<=frequency<=100 or abs(frequency*1000-round(frequency*1000))>1e-6:
                raise ValueError('R8信标频率应为1～100Hz，步进0.001Hz')
            channels[b['channel']]=frequency
        return [{'channel':i,'frequency_hz':channels.get(i,20),
                 'duty':duty/100,'enabled':i in channels} for i in range(1,11)]

    def _beacon_matches(self, cap, plan, check_duty=False):
        remote={c.get('channel'):c for c in cap.get('channels',[])}
        if len(remote)!=10: return False
        for wanted in plan:
            got=remote.get(wanted['channel'],{})
            if got.get('configured_enabled',got.get('enabled'))!=wanted['enabled']: return False
            if wanted['enabled']:
                if abs(got.get('configured_frequency_hz',got.get('frequency_hz',-1))-wanted['frequency_hz'])>1e-6: return False
                if check_duty and abs(got.get('configured_duty',got.get('duty',-1))-wanted['duty'])>1e-6: return False
        return True

    def _remember_beacon(self, cap, *, command=False):
        with self.lock:
            self.beacon_status['capabilities']=copy.deepcopy(cap)
            self.beacon_status['checked_at']=time.time()
            if command: self.beacon_status['last_command']=copy.deepcopy(cap)
            try: self.beacon_status['plan_matches']=self._beacon_matches(cap,self._beacon_plan())
            except ValueError: self.beacon_status['plan_matches']=False
            self._preview_decoder()

    def _read_beacon(self, target, *, bind=False):
        if not target['url']: raise ValueError('请先填写独立信标控制器IP并保存')
        if not bind and not target['device_id']: raise RuntimeError('请先保存并核对信标身份')
        status=self.transport(target['url'],'/api/status')
        if not isinstance(status.get('device_id'),str) or not status['device_id']: raise RuntimeError('信标接口未返回设备身份')
        if target['device_id'] and target['device_id']!=status['device_id']: raise RuntimeError('信标设备身份与登记值不一致')
        if status.get('project') not in (None,'dumbo_beacon'): raise RuntimeError('目标设备不是独立信标')
        result={'connected':True,'device_id':status['device_id'],'version':status.get('version'),
            'checked_at':time.time(),'message':'身份已读回；未确认控灯协议','control_supported':False,
            'run_supported':False,'status_leds':status.get('status_leds',{}),'device_status':status}
        cap=None
        try:
            cap=self.transport(target['url'],'/api/beacons')
            if cap.get('protocol')=='dumbo_beacons_v1' and cap.get('device_id')==status['device_id']:
                result.update(control_supported=True,capabilities=cap,message='身份和协议已确认')
                result['run_supported']=bool(cap.get('limits',{}).get('run_max_lease_ms'))
        except (OSError,RuntimeError,ValueError): pass
        with self.lock:
            if self.draft['beacon_device']!=target: raise RuntimeError('信标登记已改变，请重新核对')
            self.beacon_status=result
            if bind and not target['device_id']:
                self.draft['beacon_device']['device_id']=status['device_id']; self._persist()
            if result['control_supported']: self._remember_beacon(cap)
        return result

    def probe_beacon(self):
        with self.beacon_control_lock:
            with self.lock: target=copy.deepcopy(self.draft['beacon_device'])
            self._read_beacon(target,bind=True)
        return self.snapshot()

    def connect_devices(self, payload):
        self.busy()
        board=local_url(payload['board_url'])
        beacon=local_url(payload['beacon_url'])
        if board==beacon: raise ValueError('机器人主板和独立信标必须使用不同的设备地址')
        device_id=payload.get('beacon_device_id','')
        if not isinstance(device_id,str): raise ValueError('信标设备ID无效')
        target={'url':beacon,'device_id':device_id.strip()}
        with self.beacon_control_lock:
            with self.lock:
                if self.capture['state']=='running': raise RuntimeError('请先完成或取消当前采点，再切换连接')
                if self.beacon_status.get('capabilities',{}).get('active') and target!=self.draft['beacon_device']:
                    raise RuntimeError('请先关闭信标，再切换控制器地址或身份')
                if target!=self.draft['beacon_device']:
                    self.draft['beacon_device']=target
                    self.revision+=1
                    self._persist()
                    self._preview_decoder()
            def connect_board():
                try:
                    status=self.transport(board,'/api/status')
                    if status.get('device_id')!=self.monitor.device_id:
                        raise RuntimeError('机器人主板身份与登记值不一致')
                    if self.monitor.url!=board: self.monitor.reset(board)
                    return {'connected':True,'device_id':status['device_id'],'url':board,'message':'主板身份已核对'}
                except (OSError,RuntimeError,ValueError) as error:
                    return {'connected':False,'url':board,'message':str(error)}
            def connect_beacon():
                try:
                    result=self._read_beacon(target,bind=True)
                    if not result['control_supported']: raise RuntimeError('信标身份已读到，控灯协议未通过')
                    return {'connected':True,'device_id':result['device_id'],'url':beacon,'message':'信标身份和协议已核对'}
                except (OSError,RuntimeError,ValueError) as error:
                    with self.lock:
                        self.beacon_status.update(connected=False,control_supported=False,run_supported=False,message=str(error))
                    return {'connected':False,'url':beacon,'message':str(error)}
            # Independent reads run together; a timeout on one endpoint does not
            # prevent identifying the other. Connecting sends no lamp command.
            with ThreadPoolExecutor(max_workers=2) as pool:
                board_job=pool.submit(connect_board)
                beacon_job=pool.submit(connect_beacon)
                connections={'board':board_job.result(),'beacon':beacon_job.result()}
        connections['both_connected']=connections['board']['connected'] and connections['beacon']['connected']
        result=self.snapshot(); result['connections']=connections
        return result

    def refresh_beacon(self):
        # Polling is GET-only and never binds a new identity or starts a lamp.
        if not self.beacon_control_lock.acquire(blocking=False): return self.snapshot()
        try:
            with self.lock: target=copy.deepcopy(self.draft['beacon_device'])
            if target['url'] and target['device_id']:
                try: self._read_beacon(target)
                except (OSError,RuntimeError,ValueError) as error:
                    with self.lock:
                        self.beacon_status.update(connected=False,control_supported=False,
                            run_supported=False,message=str(error))
                        self._preview_decoder()
        finally: self.beacon_control_lock.release()
        return self.snapshot()

    def _send_beacon(self, target, payload):
        # POST is sent exactly once. A lost acknowledgement is never retried.
        ack=self.transport(target['url'],'/api/beacons',payload)
        cap=self.transport(target['url'],'/api/beacons')
        if (not ack.get('accepted') or cap.get('device_id')!=target['device_id'] or
                ack.get('device_id',target['device_id'])!=target['device_id'] or
                not ack.get('command_id') or cap.get('applied_command_id')!=ack['command_id']):
            raise RuntimeError('未确认信标命令已实际应用；不会自动重发')
        self._remember_beacon(cap,command=True)
        return cap

    def _beacon_ticket(self, ticket, revision):
        with self.lock:
            if ticket!=self.beacon_generation or revision!=self.revision:
                raise RuntimeError('控灯操作已取消，信标保持关闭')

    def beacon_command(self,payload):
        action=payload.get('action')
        if action not in ('identify','off','run'): raise ValueError('支持辨认、按表运行或全局关闭')
        with self.lock:
            if action=='off':
                self.beacon_generation+=1
                self.capture_cancel.set()
            ticket,revision=self.beacon_generation,self.revision
            known=copy.deepcopy(self.beacon_status); target=copy.deepcopy(self.draft['beacon_device'])
            plan=None
            if action!='off':
                self.busy()
                if self.capture['state']=='running': raise RuntimeError('请先完成或取消当前采点，再切换信标')
                if not known.get('control_supported') or time.time()-known.get('checked_at',0)>30:
                    raise RuntimeError('请先核对支持协议的信标设备（30秒内有效）')
            if action=='run':
                if payload.get('confirm_setup') is not True: raise ValueError('请确认灯头接线和供电后再运行')
                plan=self._beacon_plan(payload.get('duty_percent',10))
                lease=payload.get('lease_ms',10000)
                if isinstance(lease,bool) or not isinstance(lease,int) or not 1000<=lease<=3600000:
                    raise ValueError('运行时间应为1～3600秒，按毫秒整数提交')
            channel=payload.get('channel',1)
            if isinstance(channel,bool) or not isinstance(channel,int) or not 1<=channel<=10: raise ValueError('灯通道应为1～10')
        with self.beacon_control_lock:
            if action!='off': self._beacon_ticket(ticket,revision)
            checked=self._read_beacon(target)
            if not checked['control_supported']: raise RuntimeError('目标设备未确认信标控灯协议')
            try:
                if action=='run':
                    if not checked['run_supported']: raise RuntimeError('信标固件不支持频率配置和限时运行')
                    s=checked['device_status']
                    if not s.get('boot_confirmed') or not s.get('timer_healthy') or s.get('ota_busy'):
                        raise RuntimeError('信标启动/定时器未就绪或正在升级')
                    self._beacon_ticket(ticket,revision)
                    self._send_beacon(target,{'action':'off'})
                    self._beacon_ticket(ticket,revision)
                    cap=self._send_beacon(target,{'action':'configure','channels':plan})
                    if not self._beacon_matches(cap,plan,True): raise RuntimeError('频率、占空比或启用通道回读不一致')
                    self._beacon_ticket(ticket,revision)
                    cap=self._send_beacon(target,{'action':'start','lease_ms':lease})
                    if not cap.get('running') or not self._beacon_matches(cap,plan,True):
                        raise RuntimeError('信标未按当前频率表运行')
                else:
                    if action!='off': self._beacon_ticket(ticket,revision)
                    cap=self._send_beacon(target,{'action':action,'channel':channel,'lease_ms':5000})
                    if action=='off' and cap.get('active'): raise RuntimeError('信标关闭状态尚未确认')
                self._write('beacon_commands/'+datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:6]+'.json',
                    {'action':action,'target':target,'plan':plan,'host_time_s':time.time(),'applied':cap})
            except (OSError,RuntimeError,ValueError):
                if action=='run':
                    try: self._send_beacon(target,{'action':'off'})
                    except (OSError,RuntimeError,ValueError): pass
                raise
        return self.snapshot()

    def handle(self,action,payload):
        if action=='connect': return self.connect_devices(payload)
        if action=='draft': return self.save_draft(payload)
        if action=='import': return self.import_workspace(payload)
        if action=='activate': return self.activate()
        if action=='capture/start': return self.capture_start(payload)
        if action=='capture/cancel': self.capture_cancel.set(); return self.snapshot()
        if action=='point/delete': return self.delete_point(payload['eye_id'],payload['sample_id'])
        if action=='fit': return self.fit(payload['eye_id'])
        if action=='board': return self.board_command(payload)
        if action=='beacon/probe': return self.probe_beacon()
        if action=='beacon/control': return self.beacon_command(payload)
        raise ValueError('未知地面站操作')
