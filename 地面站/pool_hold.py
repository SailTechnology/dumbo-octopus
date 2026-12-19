"""Supervised test overlay. Never starts motion or falls back to a permanent write."""
import copy
import hashlib
import http.client
import json
import math
import time
import uuid

from pool_test import LAMP_IDS, PROFILE_ID, TEST_Z_RANGE_M, Z_REFERENCE
from frequency_plans import inspect_sampling
from vertical_hold import VerticalPID, number, vertical_observation


class PoolHold:
    def __init__(self, app, clock=time.monotonic):
        self.app, self.clock = app, clock
        self.state = {'active':False,'phase':'idle','reason':'','last':{},'log':None}
        self.file = None

    def snapshot(self):
        return copy.deepcopy(self.state)

    def write(self, kind, **fields):
        self.file.write(json.dumps({'kind':kind,'elapsed_s':self.clock()-self.started,**fields},
                                   ensure_ascii=False,allow_nan=False)+'\n')
        self.file.flush()

    def finish(self, reason='操作员结束'):
        if self.state['active']:
            self.state={**self.state,'active':False,'phase':'ended','reason':reason}
            try:
                self.write('end',reason=reason,applied=self.state['applied'])
            except OSError as exc:
                self.state['reason']+='；落盘失败：'+str(exc)
            finally:
                self.file.close()
                self.file=None
        return self.snapshot()

    def check_motion(self, motion):
        if (motion.get('fresh') is not True or motion.get('active') is not True or
            motion.get('pwm_enabled') is not True or motion.get('pool_frequency_available') is not True or
            motion.get('pose_valid') is not True or motion.get('saturated') is not False or
            motion.get('pool_frequency_expired') is not False):
            raise ValueError('运动会话、姿态或调频授权不可用；需未饱和的在运行会话及限时调频固件')
        if (motion.get('device_id'),motion.get('boot_id'),motion.get('session_id'),
                motion.get('parameter_revision')) != self.motion_key:
            raise ValueError('设备、启动、运动会话或参数修订已变')
        config=motion['config']
        if (config.get('inertial_assist') is not False or sorted(config.get('channel',[]))!=[0,1,2,3] or
            abs(number(config.get('frequency_hz'),'板端基础拍频')-self.pid.trim)>.0001):
            raise ValueError('基础配平拍频不匹配、S4参与拍动或第二个垂向辅助环未关闭')
        rpy=motion.get('body_rpy_deg')
        if not isinstance(rpy,list) or len(rpy)!=3:
            raise ValueError('缺少机体坐标系姿态')
        number(rpy[0],'机体横滚')
        number(rpy[1],'机体俯仰（限20度）',-20,20)
        if motion.get('pool_sample_ms')!=self.ack_ms:
            raise ValueError('板端临时拍频记录不是本轮确认的指令，请停止后另起运动会话')

    def check_lights(self):
        b=self.app.beacon.snapshot()
        cap=b['status']
        if (not b['connected'] or cap.get('running') is not True or cap.get('identifying') or
            cap.get('timing_fault') or cap.get('device_id')!=b['target']['device_id']):
            raise ValueError('六灯编码运行或独立灯控回读失效')
        self.app.beacon.matching_plan(cap)

    def start(self, body):
        a=self.app
        if self.state['active']:
            raise ValueError('请先结束本轮垂向试验')
        if a.source!='live':
            raise ValueError('只接真实主板；离线演示或回放不能进入试验')
        delivery=body.get('delivery')
        if delivery not in ('shadow','actuate'):
            raise ValueError('请选择只读观察或系留调频')
        if body.get('z_reference')!=Z_REFERENCE or any(k in body for k in ('mode','target_m','surface_z_m')):
            raise ValueError('垂向试验只接受池底 Z=0、向上为正的 target_z_m；请刷新旧页面')
        target=number(body.get('target_z_m'),'目标离底高度',*TEST_Z_RANGE_M)
        self.pid=VerticalPID(target,trim_hz=body.get('trim_hz',.75),kp=body.get('kp',.6),
                             ki=body.get('ki',0.),kd=body.get('kd',.2))
        self.duration=number(body.get('duration_s',15),'试验时长',5,60)
        station=a.server.station
        with station.lock:
            d=station.draft
            active=[b for b in d['beacons'] if b['enabled']]
            if (d.get('pool',{}).get('id')!=PROFILE_ID or d.get('installation')!='moving_eyes' or
                [(b['channel'],b['id']) for b in active]!=[(n,f'beacon{n}') for n in LAMP_IDS]):
                raise ValueError('需要俯视逆时针 123 / 567 六灯实测工程')
            config=station.export('config')  # Requires both survey and measured hold-out calibration.
            self.station_revision=station.revision
            self.window_s=number(config['optical']['decoder']['window_s'],'解调窗长',.1,10.)
        fusion=a.server.monitor.fusion.snapshot()
        digest=hashlib.sha256(json.dumps(config,sort_keys=True).encode()).hexdigest()
        if (fusion.get('config_hash')!=digest or not fusion.get('config_ready') or not fusion.get('active')
            or not fusion.get('run_id') or not fusion['stream'].get('epoch')):
            raise ValueError('请在标定页应用当前六灯实测配置，确认初态并启动融合')
        self.device=a.device_id
        self.fusion_key=(digest,fusion['run_id'],fusion['stream']['epoch'],fusion['stream']['boot_id'])
        self.stop_epoch=a.server.stop_epoch
        self.ack_ms=0
        motion=a.motion.snapshot()
        self.motion_key=(self.device,body.get('boot_id'),body.get('session_id'),body.get('parameter_revision'))
        if delivery=='actuate':
            if (body.get('confirm_tether_trim') is not True or not fusion.get('recording') or
                any(type(x) is not int or x<=0 for x in self.motion_key[1:]) or
                self.motion_key[1]!=self.fusion_key[3]):
                raise ValueError('请先联合录制，核对板端会话，并确认系留、逐灯标定、展腕配平和升频上升')
            self.check_motion(motion)
            self.check_lights()
            sampling=inspect_sampling(a.server.monitor,a.beacon.plan(),decoder=config['optical']['decoder'])
            rates={eye['eye']:eye['rate_hz'] for eye in sampling['eyes']}
            min_rate=3*max(b['frequency_hz'] for b in active)  # Same constraint as optical_codes.decode.
            if (not sampling['ready'] or any((rates.get(eye['hardware_eye_index']) or 0)<min_rate
                                             for eye in config['optical']['eyes'].values())):
                raise ValueError('实测眼板采样率或灯频分离不足，请先核对逐灯频谱：'+'；'.join(sampling['issues']))
            obs=vertical_observation(fusion)
            number(obs['z_m'],'当前离底高度不在系留试验范围',*TEST_Z_RANGE_M)
            if abs(self.pid.target_z-obs['z_m'])>.10:
                raise ValueError('首次系留目标阶跃不得超过10 cm')
        self.started=self.clock()
        self.first_optical=self.last_sample_time=None
        self.last_progress=self.started
        trial_id=uuid.uuid4().hex
        root=a.workspace.store.root/'vertical_hold'
        root.mkdir(parents=True,exist_ok=True)
        path=root/(trial_id+'.jsonl')
        self.file=path.open('x',encoding='utf-8')
        self.state={'active':True,'phase':'acquiring','delivery':delivery,'reason':'等待两个独立光学窗',
                    'trial_id':trial_id,'log':str(path),'last':{},'applied':0}
        try:
            self.write('start',trial_id=trial_id,delivery=delivery,device=self.device,boot=self.fusion_key[3],
                       session=self.motion_key[2],parameter_revision=self.motion_key[3],fusion_key=self.fusion_key,
                       attitude_mode=fusion.get('attitude_mode'),
                       station_revision=self.station_revision,config_hash=digest,beacons=active,
                       joint_log=fusion.get('record_path'),motion_config=motion.get('config'),
                       z_reference=Z_REFERENCE,target_z_m=self.pid.target_z,test_z_range_m=TEST_Z_RANGE_M,
                       trim_hz=self.pid.trim,kp=self.pid.kp,ki=self.pid.ki,
                       kd=self.pid.kd,duration_s=self.duration,operator_confirmed=delivery=='actuate')
        except (OSError,ValueError):
            self.finish('初始化记录失败')
            raise
        return self.snapshot()

    def step(self):
        if not self.state['active']:
            return
        try:
            a=self.app
            if self.clock()-self.started>=self.duration:
                self.finish('本轮到时');return
            fusion=a.server.monitor.fusion.snapshot()
            stream=fusion['stream']
            if (a.source!='live' or a.device_id!=self.device or a.server.stop_epoch!=self.stop_epoch or
                a.server.station.revision!=self.station_revision or not fusion.get('active') or
                (fusion.get('config_hash'),fusion.get('run_id'),stream.get('epoch'),stream.get('boot_id'))!=self.fusion_key or
                stream.get('diagnostics',{}).get('device_id')!=self.device):
                raise RuntimeError('来源、实测配置、融合会话、设备时基已变或已收到停止请求')
            live=self.state['delivery']=='actuate'
            if live:
                if not fusion['recording']:
                    raise RuntimeError('联合录制已停止')
                self.check_motion(a.motion.snapshot())
                self.check_lights()
            try:
                obs=vertical_observation(fusion)
                number(obs['z_m'],'估计离底高度不在系留试验范围',*TEST_Z_RANGE_M)
            except ValueError as exc:
                e=fusion.get('estimate') or {}
                self.write('rejected',reason=str(exc),time_s=e.get('time_s'),position_m=e.get('p_m'),
                           position_std_m=e.get('position_std_m'),optical_age_s=e.get('optical_age_s'),
                           mode=e.get('mode'),prediction_only=e.get('prediction_only'))
                if live:raise
                self.first_optical=self.last_sample_time=None
                self.pid.reset()
                self.state={**self.state,'phase':'acquiring','reason':str(exc),'last':{}}
                return
            t=obs['time_s']
            if self.last_sample_time==t:
                if self.clock()-self.last_progress>.35:raise ValueError('融合状态停更')
                return
            if self.last_sample_time is not None and not 0<t-self.last_sample_time<=.65:
                raise ValueError('融合时间倒退或采样中断')
            self.last_sample_time,self.last_progress=t,self.clock()
            if self.first_optical is None:self.first_optical=obs['optical_time_s']
            # An overlapping decoder poll or a repeated estimate is not a new optical window.
            if obs['optical_time_s']-self.first_optical < self.window_s:
                self.write('acquiring',**obs)
                self.state={**self.state,'last':obs};return
            if live and abs(obs['z_m']-self.pid.target_z)>(.15 if self.ack_ms else .10):
                raise ValueError('实测融合高度偏离系留试验走廊，请检查升力与水尺')
            out=self.pid.step(t,obs['z_m'],obs['vz_mps'])
            row={**obs,**out}
            self.write('decision',**row)
            if out['rail_time_s']>=4:
                raise ValueError('连续4秒达调频边界且误差未消除，请重测配平及控制余量')
            if live:
                ms=math.floor(t*1000)
                if a.server.stop_epoch!=self.stop_epoch:raise RuntimeError('已收到停止请求')
                result=a.transport(a.server.monitor.url,'/api/motion',dict(action='pool_frequency',
                    device_id=self.device,boot_id=self.motion_key[1],session_id=self.motion_key[2],
                    parameter_revision=self.motion_key[3],sample_ms=ms,frequency_hz=out['hz']),timeout=.6)
                if (result.get('accepted') is not True or result.get('device_id')!=self.device or
                    result.get('protocol')!='dumbo_motion_v1' or result.get('boot_id')!=self.motion_key[1] or
                    result.get('session_id')!=self.motion_key[2] or result.get('parameter_revision')!=self.motion_key[3] or
                    not result.get('pool_frequency_active') or result.get('pool_sample_ms')!=ms or
                    abs(number(result.get('pool_target_hz'),'拍频回读')-out['hz'])>.0001):
                    raise RuntimeError('本次调频未得到相同会话及时标的回读；不重发')
                a.motion.accept(result,a.server.monitor)
                self.ack_ms=ms
                self.write('ack',sample_ms=ms,hz=result['pool_target_hz'],readback_ms=result.get('server_ms'))
            self.state={**self.state,'phase':'regulating' if live else 'shadow','last':row,'reason':'',
                        'applied':self.state['applied']+int(live)}
        except (ValueError,RuntimeError,KeyError,TypeError,ArithmeticError,OSError,http.client.HTTPException) as exc:
            self.finish(str(exc))

    def worker(self):
        while not self.app.stop.wait(.20):
            if self.state['active']:
                with self.app.server.gcs_control:
                    self.step()
