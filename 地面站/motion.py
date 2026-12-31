"""Motion draft + observed board state. Never renew a lease in a worker."""
from __future__ import annotations
import copy
import http.client
import math
import threading
import time

NUMERIC_FIELDS = ('frequency_hz frequency_slew_hz_s amplitude_us twist_us bias_us yaw_rate_dps '
                  'kp_roll kd_roll kp_pitch kd_pitch kp_yaw kd_yaw kz_position kz_velocity kz_accel target_roll_deg target_pitch_deg '
                  'slew_us_s ramp_s duration_s').split()


from parameter_contract import defaults, validate, RECOVERY_FIELDS
from installation import preserve_hardware


SYMMETRIC_CALIBRATION_FIELDS = ('pwm_half_span_us', 'flap_total_deg')
RECOVERY_ID = 'heading-recovery-20261218'
RECHECK_ID = 'heading-recheck-20261218'
PROBE_ID = 'r66_probe_v1'
WINDOW_ID = 'r66_window_v1'
WATER_ID = 'r66_wrist_k4b'
DIRECT_MODE = 'r66_fixed_heading_60s_v1'
WATER_CLEARANCE = 'c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550'
WATER_TASK_SHA256 = '23b5c808f1fbfc2dd1dbc26a7644c92ed38611e980f1599464b7b4aada21cc4f'
# Same allowance for the legacy and online W4 envelopes.
W4_EXTRA_MM = 0.68
WATER_DIRECT = 15
WATER_COORD = 16
WATER_TASK_IDS = (10,11,WATER_DIRECT,WATER_COORD)
WATER_CONTROLLER_ID = 'r66-pilot9-adaptive-v1'
C4_ID = 'r66-c4-972-v1'
C4_SHA = '538f9881866de7aa505bc2a99e50656cf301d54ebe8b8d4d997119855659923a'
C5_ID = 'r66-c5-w480-v1'
C5_PROOF = 'f13b7850c5d52d972e074542802d5071493c9c4df9636436d8d2ca9fa89595c9'
C5_SHA = '7b30c96cc8a4b70b903be896d18f61a30f8cab3ec557ba26a0d8c709ade13ae4'
COORD_ID = 'r66-coord-v1'
MANEUVER_ID = 'r66-maneuver-v1'
FAST_STROKE_ID = 'r66-fast-v1'
WRIST_ASSIST_ID = 'r66-wrist-v2'
LEGACY_ASSIST_ID = 'r66-wrist-v1'
WRIST_AGGRESSION_ID = 'r66-wrist-aggression-v1'
WRIST_VARIABLE_ID = 'r66-wrist-variable-v1'
WRIST_GRASP_ID = 'r66-wrist-grasp-v3'
WRIST_PCT_LIMITS = {'wrist_close_pct': (10,70), 'wrist_hold_pct': (0,30), 'wrist_amp_pct': (1,100)}
WRIST_FIELDS = WRIST_PCT_LIMITS.keys() | {'wrist_assist','wrist_hz','wrist_reverse'}
WRIST_DELAY_ID = 'r66-wrist-delay-v1'
WRIST_OPTIONS = {'wrist_aggression','wrist_variable','wrist_delay_s'}
GRASP_LIMITS = {'grasp_release_cm': (10,100), 'grasp_close_ms': (1000,6000), 'grasp_travel_cm': (10,200)}
GRASP_LIMITS.update({
    'grasp_min_cm': (1,30),
    'grasp_recent_ms': (300,5000),
    'grasp_down_mm_s': (3,100),
    'grasp_stop_mm_s': (1,30),
    'grasp_dwell_ms': (100,3000),
    'grasp_band_mm': (1,20),
    'grasp_drift_mm': (1,15),
    'grasp_break_mm_s': (3,80),
    'grasp_margin_cm': (1,30),
})
GRASP_FIELDS = GRASP_LIMITS.keys() | {'wrist_grasp','wrist_reverse','grasp_auto_release'}
WINDOWS = {6:'short_8',7:'neutral_6'}

TASK_LIMITS = {
    'wait_s': (1,60), 'run_s': (3,120),
    'min_hz': (.2,1.5), 'start_hz': (.8,1.5), 'max_hz': (.8,1.5),
    'a_deg': (25,45), 'b_deg': (20,40),
    'depth_kp': (0,3), 'depth_ki': (0,1), 'depth_kd': (0,4),
    'yaw_kp': (0,.2), 'yaw_kd': (0,.15), 'yaw_pct': (1,100), 'forward_pct': (1,100),
}


def check_wrist_task(trial, wrist, task, staged):
    grasp='wrist_grasp' in task
    if (not staged or trial!=WATER_COORD or wrist!=2 or task['forward_pct']!=0 or task['b_deg']!=40
            or 'maneuver' in task or 'fast_stroke' in task):
        name='抓取' if grasp else '扑腕'
        raise ValueError(f'{name}仅限上传后启动的 #16 展腕、零推进、B 为 40 度，不可叠加机动或快拍')
    limits=GRASP_LIMITS if grasp else WRIST_PCT_LIMITS
    for key,(low,high) in limits.items():
        if type(task[key]) is not int or not low<=task[key]<=high:
            raise ValueError(f'{key} 须为 {low} 至 {high} 的整数')
    if grasp:
        if task['wrist_grasp'] is not True or task['wrist_reverse'] is not False:
            raise ValueError('抓取须用本机方向（500 μs 展开、2500 μs 收拢），请重新生成抓取任务')
        if (task['grasp_min_cm']>=task['grasp_travel_cm'] or
                task['grasp_stop_mm_s']>=task['grasp_down_mm_s'] or
                task['grasp_stop_mm_s']>task['grasp_break_mm_s'] or
                task['grasp_drift_mm']>task['grasp_band_mm']):
            raise ValueError('抓取行程、速度或深度偏移门槛冲突')
        if type(task['grasp_auto_release']) is not bool:
            raise ValueError('自动释放须为布尔值')
        return
    if task['wrist_assist'] is not True or type(task['wrist_reverse']) is not bool:
        raise ValueError('扑腕开关只接受 true，反向须为布尔值')
    if 'wrist_variable' in task and task['wrist_variable'] is not True:
        raise ValueError('无级收腕只接受 true，固定收腕请省略该字段')
    hz=task['wrist_hz']
    if type(hz) not in (int,float) or not .2<=hz<=1.5 or hz!=round(hz,2):
        raise ValueError('腕拍频须为 0.20 至 1.50 Hz，步长 0.01 Hz')
    if 'wrist_delay_s' in task and (type(task['wrist_delay_s']) is not int or not 1<=task['wrist_delay_s']<=15):
        raise ValueError('腕部启动不应期须为 1 至 15 的整数秒')
    level=task.get('wrist_aggression',50)
    if type(level) is not int or not 0<=level<=100:
        raise ValueError('腕部介入激进度须为 0 至 100 的整数')
    if task['wrist_close_pct']+task['wrist_hold_pct']>90:
        raise ValueError('腕收拢与停留之和不能超过 90%')


def check_task(trial, wrist, task, *, staged=False):
    if trial not in WATER_TASK_IDS or not isinstance(task,dict):
        raise ValueError('池试模式或任务字段不正确')
    keys=TASK_LIMITS.keys() | ({'ballast_g','log_enabled'} if staged else set())
    c5='w480_beta_pct' in task
    if c5:
        keys.add('w480_beta_pct')
        if 'route_kind' in task:
            kind=task['route_kind']
            cycle=kind==1
            if (type(kind) is not int or kind not in (1,2) or trial!=WATER_COORD or
                cycle!=('w480_wrist_hz' in task) or (cycle and 'w480_delay_s' not in task) or
                (not cycle and task.get('forward_pct')==0)):
                raise ValueError('组合运动需要整拍扑腕，近底前进需要固定展腕和正前推')
            for k,lo,hi in [('route_cm',10,200),('route_yaw',-180,180)]:
                a=task.get(k)
                if type(a) is not list or len(a)!=(4 if cycle else 1) or any(type(x) is not int or not lo<=x<=hi for x in a):
                    raise ValueError('航段深度或航向不正确')
            d=task['route_cm']
            if cycle and min(d[0]-d[1],d[2]-d[1],d[2]-d[3])<=15:
                raise ValueError('深浅交替，每段落差需超过 15 cm')
            keys.update(('route_kind','route_cm','route_yaw'))
        if 'stop_at_end' in task:
            if task['stop_at_end'] is not True:raise ValueError('到时停机仅接受 true 或省略')
            keys.add('stop_at_end')
        if 'w480_wrist_hz' in task:
            hz=task['w480_wrist_hz']
            if (trial!=WATER_COORD or (not task.get('route_kind') and task.get('forward_pct')!=0) or type(hz) not in (float,int)
                    or not .2<=hz<=1 or round(hz,2)!=hz):
                raise ValueError('W480 整拍扑腕限 #16 零前推，腕频 0.20 至 1.00 Hz')
            keys.add('w480_wrist_hz')
            if 'w480_delay_s' in task:
                if type(task['w480_delay_s']) is not int or not 1<=task['w480_delay_s']<=15:
                    raise ValueError('W480 腕部启动不应期须为 1 至 15 的整数秒')
                keys.add('w480_delay_s')
        if (not staged or wrist!=2 or type(task['w480_beta_pct']) is not int
                or not 0<=task['w480_beta_pct']<=100 or task.get('log_enabled') is not True
                or task.keys() & {'wrist_assist','wrist_grasp','maneuver','fast_stroke'}):
            raise ValueError('W480 从展腕启动，须启用日志，爆发度应为 0 至 100 的整数')
    if 'fast_stroke' in task:
        keys|={'stroke_ratio','lift_ratio'}
    if 'wrist_grasp' in task:
        keys|=GRASP_FIELDS
        if 'grasp_lead_cm' in task:
            lead=task['grasp_lead_cm']
            if (type(lead) is not int or not 1<=lead<=10 or task.get('grasp_auto_release') is not True
                    or type(task.get('grasp_release_cm')) is not int or task['grasp_release_cm']-lead<5):
                raise ValueError('自动释放上浮余量须为 1–10 cm，临时目标深度至少 5 cm')
            keys.add('grasp_lead_cm')
        if 'grasp_c4_beta_pct' in task:
            keys.add('grasp_c4_beta_pct')
            beta=task['grasp_c4_beta_pct']
            if (type(beta) is not int or not 0<=beta<=100 or task.get('log_enabled') is not True
                    or type(task.get('a_deg')) not in (float,int) or task['a_deg']!=42 or task.get('min_hz')!=.2 or task.get('max_hz')!=1.5):
                raise ValueError('C4 抓取须记录日志，爆发度为 0–100 整数，拍频 0.2–1.5 Hz，鳍幅由网络分配')
    elif 'wrist_assist' in task:
        keys|=WRIST_FIELDS | (WRIST_OPTIONS & task.keys())
    if task.keys()-{'maneuver','fast_stroke'}!=keys:
        raise ValueError('池试模式或任务字段不正确')
    if 'wrist_assist' in task or 'wrist_grasp' in task:
        check_wrist_task(trial,wrist,task,staged)
    maneuver=task.get('maneuver',False)
    if type(maneuver) is not bool:
        raise ValueError('机动开关必须为布尔值')
    if maneuver and (not staged or trial not in (WATER_DIRECT,WATER_COORD)):
        raise ValueError('机动仅允许定深锁航或协同任务上传回读后启动')
    if 'fast_stroke' in task and (task['fast_stroke'] is not True or wrist!=2 or
            not maneuver or task.get('log_enabled') is not True):
        raise ValueError('快拍慢回仅限展腕机动任务，且须启用日志')
    if task.get('fast_stroke'):
        for key,upper in (('stroke_ratio',2),('lift_ratio',1.8)):
            if type(task[key]) not in (int,float) or not 1<=task[key]<=upper:
                raise ValueError(f'{key} 倍率须在 1 至 {upper} 之间')
    if staged:
        grams=task['ballast_g']
        if type(task['log_enabled']) is not bool or (grams is not None and
                (type(grams) is not int or not 0<=grams<=5000)):
            raise ValueError('日志开关应为布尔值，配重应为空或 0 至 5000 整数克')
    for key,(low,high) in TASK_LIMITS.items():
        value=task[key]
        if c5 and key in ('a_deg','b_deg'):
            low,high=30,54.9
        if trial==WATER_COORD and key=='forward_pct' and value==0:
            low=0
        if type(value) not in (int,float) or not low<=value<=high:
            raise ValueError(f'{key} 超出范围 {low} 至 {high}')
    if any(type(task[key]) is not int for key in ('wait_s','run_s')):
        raise ValueError('放置和运行时间需为整数秒')
    if not task['min_hz']<=task['start_hz']<=task['max_hz']:
        raise ValueError('起拍频率需在上下限之间')
    if task['depth_kp']==0 or (trial in (WATER_DIRECT,WATER_COORD) and task['yaw_kp']==0):
        raise ValueError('闭环比例增益必须大于零')
    if c5:
        return
    if trial==WATER_COORD:
        if not staged or task['a_deg']<30 or task['b_deg']<30 or (task['forward_pct']==0 and task['b_deg']!=40):
            raise ValueError('协同任务需上传回读，A、B 至少 30 度，零推进时 B 为 40 度')
        return
    max_a=(35 if wrist==2 else 45)-(1.25 if trial==WATER_DIRECT else 0)
    if staged and wrist==2 and trial!=11:
        max_a=45
    if task['a_deg']>max_a or (trial!=11 and (task['a_deg']<30 or task['b_deg']!=40)):
        raise ValueError(f'本模式 A 上限 {max_a} 度；非前进模式要求 A 至少 30 度，B 为 40 度')


def wire_task(task):
    # Old boards use an exact key set. Never treat numeric 0/1 as booleans.
    if (isinstance(task,dict) and 'wrist_assist' not in task and 'wrist_grasp' not in task
            and task.get('maneuver') is False):
        return {k:v for k,v in task.items() if k!='maneuver'}
    return task


def water_state(data):
    for key in ('water_plan','water'):
        plan=data.get(key)
        if isinstance(plan,dict) and 'task' in plan:
            task=wire_task(plan['task'])
            if task is not plan['task']:
                data={**data,key:dict(plan,task=task)}
    return data


def wrist_task(task):
    return task.get('wrist_assist') is True or task.get('wrist_grasp') is True


def bound_task(task):
    return 'w480_beta_pct' in task or task.get('maneuver') is True or wrist_task(task)


def check_water_plan(plan, wire, *, launched=False):
    if not isinstance(plan,dict) or type(plan.get('plan_id')) is not int or not 0<plan['plan_id']<=0xffffffff:
        raise RuntimeError('运行任务缺少有效编号' if launched else '缺少有效板端任务编号，请重新上传')
    expected=dict(id=wire['trial_id'],wrist=wire['wrist'],weight_mn=wire['weight_mn'],
                  w4_extra_um=wire.get('w4_extra_um',0))
    if 'plan_id' in wire:
        expected['plan_id']=wire['plan_id']
    if not launched and bound_task(wire['water_task']):
        expected.update(parameter_revision=wire['parameter_revision'],prior_session=wire['prior_session'])
    task=plan.get('task')
    def matches(k,v):
        if k in ('route_cm','route_yaw'):
            return type(task[k]) is list and all(type(x) is int for x in task[k]) and task[k]==v
        if k in ('route_kind','grasp_lead_cm') or k in WRIST_PCT_LIMITS or k in GRASP_LIMITS or k in ('wrist_aggression','wrist_delay_s','w480_delay_s','w480_beta_pct','grasp_c4_beta_pct'):
            return type(task[k]) is int and task[k]==v
        if wire['water_task'].get('wrist_grasp') is True and k in ('b_deg','forward_pct'):
            return type(task[k]) in (int,float) and task[k]==v
        if k=='wrist_hz':
            return type(task[k]) in (int,float) and .2<=task[k]<=1.5 and math.isclose(task[k],v,rel_tol=1e-7)
        if type(v) in (int,float):
            return type(task[k]) in (int,float) and math.isclose(task[k],v,rel_tol=1e-6)
        return task[k] is v
    if (any(type(plan.get(k)) is not int or plan[k]!=v for k,v in expected.items())
            or not isinstance(task,dict) or task.keys()!=wire['water_task'].keys()
            or not all(matches(k,v) for k,v in wire['water_task'].items())):
        raise RuntimeError('运行任务与上传内容不符' if launched else '板端任务已变化，请重新上传')
    return plan['plan_id']


def check_probe(body, config):
    profile=WINDOWS.get(body['trial_id'])
    if (profile and body.get('confirm_probe_window')!=profile) or (not profile and 'confirm_probe_window' in body):
        raise ValueError('辨识窗口与本次确认不一致')
    axis=body.get('confirm_yaw_probe')
    if (axis not in ('EQ','DW') or 'confirm_yaw_recheck' in body or 'forward_force_demands_n' in body
            or config['unified_yaw_disable_eq']!=(axis!='EQ') or config['unified_yaw_disable_dw']!=(axis!='DW')
            or not all(config[k] for k in ('autonomous','stabilize','depth_hold','unified_bench_frame'))
            or any(config[k] for k in ('inertial_assist','unified_adaptation','unified_heading_gate',
                'unified_yaw_response_dps','unified_yaw_autotrim','unified_yaw_recovery','unified_cruise_refine',
                'unified_yaw_recheck','forward_force_n','yaw_rate_dps'))
            or config['controller_id']!=3 or config['gait_mode']!=1 or config['unified_depth_kp']<=0
            or not 1<=config['unified_frequency_max_hz']<=1.5 or config['unified_identification_mode']!=2
            or config['unified_identification_gait']!=[1,0,0,0,0,0,0,0,45,-30,40,0]):
        raise ValueError('自动辨识需要单通道确认、定深中性步态、零推进和关闭其他反馈')


def recovery_wire_config(config, current):
    wire = dict(config)
    for key in RECOVERY_FIELDS:
        if config[key] and (current.get('yaw_controller_id') not in (RECOVERY_ID,RECHECK_ID) or
                            not all(type(current['config'].get(k)) is bool for k in RECOVERY_FIELDS)):
            raise RuntimeError('失航保护和直行寻优需要匹配 1.2.9 或更新兼容主板，未发送')
        if key not in current['config']:
            del wire[key]
    if wire.get('unified_yaw_recheck') and (current.get('yaw_controller_id')!=RECHECK_ID or
            current['config'].get('unified_yaw_recheck') is not False):
        raise RuntimeError('主动复核需要空闲的 1.2.10 或更新兼容主板，未发送')
    if 'unified_yaw_recheck' not in current['config']:
        wire.pop('unified_yaw_recheck',None)
    return wire


def motion_wire_config(config, current):
    """Adapt only known optional additions against a fresh board readback."""
    reported = current.get('config')
    if not isinstance(reported, dict):
        raise RuntimeError('主板未回读运动配置，请重新读取后再开始')
    wire = recovery_wire_config(preserve_hardware(config, reported),current)
    baseline = defaults()
    for key in ('unified_yaw_disable_eq','unified_yaw_disable_dw','unified_yaw_response_dps',
                'unified_yaw_autotrim','unified_bench_frame','unified_heading_gate',
                'unified_identification_mode','unified_identification_gait'):
        if key not in reported:
            if wire[key] != baseline[key]:
                raise RuntimeError('主板不支持 '+key+'，未发送动作')
            del wire[key]
    if config['unified_bench_frame'] and current.get('yaw_controller_id') not in ('heading-cycle-20261218',RECOVERY_ID,RECHECK_ID):
        raise RuntimeError('R66 独立辨识和闭环需要匹配 1.2.8、1.2.9、1.2.10 或 1.2.11 主板，未发送动作')
    for key in SYMMETRIC_CALIBRATION_FIELDS:
        if key not in reported:
            if config[key] != baseline[key]:
                raise RuntimeError(f'主板不支持自定义 {key}，请升级至 0.8.3-n8r8 或更新兼容固件；尚未发送运动命令')
            del wire[key]
    return wire


class MotionLink:
    def __init__(self, app):
        self.app = app
        self._plan_lock = threading.Lock()
        self._verified_plan = None
        self.observed = {}
        self.received = 0
        self.error = ''
        saved = app.workspace.store.load('motion', defaults())
        if isinstance(saved,dict):
            saved.pop('mount_deg',None) # Installation belongs to board NVS, never to a trial.
            saved.pop('unified_yaw_recheck',None)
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
        if data.get('protocol') != 'dumbo_motion_v1':
            raise RuntimeError('运动接口协议不匹配')
        with a.lock:
            if a.source == 'live' and monitor is a.server.monitor:
                if (a.board or {}).get('boot_id') is not None and data.get('boot_id')!=a.board['boot_id']:
                    return
                if (data.get('boot_id') == self.observed.get('boot_id') and
                    data.get('server_ms', 0) < self.observed.get('server_ms', 0)):
                    return  # An earlier GET must not overwrite a newer command receipt.
                self.observed, self.received, self.error = copy.deepcopy(water_state(data)), time.monotonic(), ''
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
            if (current.get('fresh')
                    and current.get('boot_id')==board.get('boot_id')
                    and (not need_config or isinstance(current.get('config'), dict))):
                return current
        current = self.app.transport(monitor.url, '/api/motion', timeout=1.5)
        self.accept(current, monitor)
        return current

    def trial_readback(self):
        a=self.app
        url=a.require_live()
        with a.lock:
            monitor=a.server.monitor
            device=a.device_id
            boot=(a.board or {}).get('boot_id')
        data=water_state(a.transport(url,'/api/motion',timeout=2))
        with a.lock:
            if (a.server.monitor is not monitor or a.source!='live' or
                    a.device_id!=device or data.get('device_id')!=device or
                    data.get('protocol')!='dumbo_motion_v1' or data.get('boot_id')!=boot or
                    (a.board or {}).get('boot_id')!=boot):
                raise RuntimeError('主板运动状态接口不可用')
        return {key:data.get(key) for key in (
            'device_id','boot_id','session_id','parameter_revision','water_task_version','water_task_sha256',
            'water_c4','water_c4_sha256','water_c5','water_w480_delay','water_c5_proof','water_c5_sha256','water_grasp_lift','water_grasp_release_on_reach','water_grasp_lead','water_route',
            'water_controller','water_allocator','water_maneuver','water_fast_stroke','water_wrist_assist','water_wrist_aggression',
            'water_wrist_variable','water_wrist_delay','overcurrent_stop_supported','water_wrist_grasp','water','water_plan',
            'pool_trial_state','pool_trial_reason','pool_trial_wait_remaining_ms','servo_reason',
            'water_pressure_hz','water_pressure_measured_hz','depth_sensor_valid','depth_sensor_zeroed',
            'water_battery_ready','external_supply_mode','protection_latched','protection_enabled','imu_recording')}

    def read_water_state(self, body, monitor, *, launched=False, response=None):
        a=self.app
        current=water_state(response if response is not None else a.transport(monitor.url,'/api/motion',timeout=1.5))
        if current.get('protocol')!='dumbo_motion_v1' or current.get('water_protocol')!=WATER_ID:
            raise RuntimeError('主板尚未提供当前池试协议')
        # The V3 allocator tag describes package compatibility, not the controller in use.
        if body['trial_id'] in WATER_TASK_IDS:
            if current.get('water_controller')!=WATER_CONTROLLER_ID:
                raise RuntimeError(f'未确认主板九参数自适应网络控制器 {WATER_CONTROLLER_ID}，请检查固件')
            if (current.get('device_id')!=a.device_id or type(current.get('boot_id')) is not int
                    or current['boot_id']!=(a.board or {}).get('boot_id')):
                raise RuntimeError('网络控制器回读设备或开机号不符，请重新核对主板')
        if body['action'] in ('water_upload','water_launch') and current.get('water_task_version')!=3:
            raise RuntimeError('当前固件不支持板端任务包')
        if body['trial_id']==WATER_COORD and current.get('water_allocator')!=COORD_ID:
            raise RuntimeError('当前固件未确认 #16 协同任务包兼容协议')
        if body['trial_id']==WATER_DIRECT and current.get('water_direct_id')!=WATER_DIRECT:
            raise RuntimeError('当前固件不支持定深锁航')
        task=body.get('water_task',{})
        if (current.get('water_route')=='w480-route-v1' and body['action'] in ('water_upload','water_launch')
                and 'w480_beta_pct' not in task and 'grasp_c4_beta_pct' not in task):
            raise RuntimeError('当前主板仅接受 W480 或 C4 池试任务，请重新选择任务')
        if bound_task(task):
            c5='w480_beta_pct' in task
            lift='grasp_c4_beta_pct' in task
            if 'route_kind' in task and current.get('water_route')!='w480-route-v1':
                raise RuntimeError('主板未确认组合运动，请核对 1.9.6 固件')
            if 'grasp_lead_cm' in task and current.get('water_grasp_lead') is not True:
                raise RuntimeError('主板未确认抓持上浮余量，请核对 1.9.6 固件')
            if c5 or lift:
                name,capability,required='C4 抓取' if lift else 'W480 展腕','water_c5',C5_ID
                if 'w480_delay_s' in task and current.get('water_w480_delay') is not True:
                    raise RuntimeError('主板未确认 W480 可调启动不应期，请核对 1.9.4 固件')
                if (lift or 'w480_wrist_hz' in task) and (current.get('water_c4')!=C4_ID or current.get('water_c4_sha256')!=C4_SHA):
                    raise RuntimeError('C4 抓取或整拍扑腕需要匹配的五输入模型')
                if lift and (current.get('water_grasp_lift')!='c4-grasp-v1' or
                             current.get('water_wrist_grasp')!=WRIST_GRASP_ID):
                    raise RuntimeError('主板未确认 C4 抓取上浮能力，请核对固件')
                if (current.get('water_c5_proof')!=C5_PROOF or current.get('water_c5_sha256')!=C5_SHA or
                        type(current.get('protection_enabled')) is not bool or
                        current.get('overcurrent_stop_supported') is not True or
                        not str((a.board or {}).get('version','')).endswith('-n8r8')):
                    raise RuntimeError('W480 要求 N8R8 主板、匹配的模型和几何版本以及独立过流保护回读')
            elif task.get('wrist_grasp') is True:
                name,capability,required='抓取','water_wrist_grasp',WRIST_GRASP_ID
            elif task.get('wrist_assist') is True:
                if current.get('water_c5')==C5_ID:
                    raise RuntimeError('此板使用 W480 整拍扑腕，请重新选择任务，不能沿用旧调幅包')
                name,capability,required='扑腕','water_wrist_assist',WRIST_ASSIST_ID
                if current.get(capability)==LEGACY_ASSIST_ID:
                    required=LEGACY_ASSIST_ID
                elif current.get(capability)==WRIST_ASSIST_ID and 'wrist_delay_s' not in task:
                    raise RuntimeError('当前主板需要设置腕部启动不应期')
            else:
                name,capability,required='机动','water_maneuver',MANEUVER_ID
            if task.get('fast_stroke') and current.get('water_fast_stroke')!=FAST_STROKE_ID:
                raise RuntimeError('未确认主板快拍慢回能力')
            if 'wrist_aggression' in task and current.get('water_wrist_aggression')!=WRIST_AGGRESSION_ID:
                raise RuntimeError('未确认主板可调腕部介入激进度，请恢复标准档 50 或更新 V1 固件')
            if 'wrist_delay_s' in task and required!=WRIST_ASSIST_ID and current.get('water_wrist_delay')!=WRIST_DELAY_ID:
                raise RuntimeError('未确认主板支持腕部启动不应期，请更新固件')
            if 'wrist_variable' in task and current.get('water_wrist_variable')!=WRIST_VARIABLE_ID:
                raise RuntimeError('未确认主板无级收腕能力，请更新 V1 固件')
            if (current.get(capability)!=required or current.get('water_task_sha256')!=WATER_TASK_SHA256
                    or body['clearance_sha256']!=(C5_PROOF if c5 else WATER_TASK_SHA256)):
                raise RuntimeError(f'未确认主板{name}能力或任务协议不匹配，请检查固件和任务包')
            # Placement changes the revision, and the first beat starts a new session.
            expected={'boot_id':body['boot_id']}
            if not launched:
                expected.update(parameter_revision=body['parameter_revision'],session_id=body['prior_session'])
            with a.lock:
                board=a.board or {}
                if (a.source!='live' or a.server.monitor is not monitor or
                        current.get('device_id')!=a.device_id or body['device_id']!=a.device_id or
                        board.get('device_id',a.device_id)!=a.device_id or board.get('boot_id')!=body['boot_id'] or
                        any(type(current.get(k)) is not int or current[k]!=v for k,v in expected.items())):
                    raise RuntimeError(f'{name}任务的主板或会话已变化，请重新上传')
                # /api/motion has the capability; the bound telemetry carries the board family.
                if wrist_task(task) and board.get('version') and not str(board['version']).endswith('-n8r8'):
                    raise RuntimeError(f'{name}仅适用于 V1 N8R8 主板，请核对固件')
        if launched:
            check_water_plan(current.get('water'),body,launched=True)
            if 'grasp_c4_beta_pct' in task:
                water=current['water']
                loaded=water.get('wrist_phase') in ('lift','arrived')
                model=(C4_ID,C4_SHA)
                pulse=water.get('wrist_pwm_us')
                if current.get('pool_trial_state')=='running' and (
                        type(pulse) is not int or not 500<=pulse<=2500 or
                        water.get('network_wrist')!=int(pulse!=500) or
                        (water.get('wrist_phase') in ('seek','touch','done','missed') and pulse!=500)):
                    raise RuntimeError('C4 腕态与 S2 指令不符')
                if ((water.get('model_source'),water.get('model_sha256'))!=model or
                        (loaded and water.get('wrist_pwm_us')!=2500)):
                    raise RuntimeError('抓取阶段、控制模型或收腕指令不符')
            if 'w480_beta_pct' in task:
                water=current['water']
                s2=current.get('water_s2_us')
                moving='w480_wrist_hz' in task and current.get('pool_trial_state')=='running'
                folded=moving and s2!=500
                if ((water.get('model_source'),water.get('model_sha256'))!=((C4_ID,C4_SHA) if folded else (C5_ID,C5_SHA)) or
                        (moving and water.get('network_wrist')!=int(folded)) or
                        not (type(s2) is int and 500<=s2<=2500 and (moving or s2==500))):
                    raise RuntimeError('C5 运行模型或展腕指令不符')
            if current.get('pool_trial_state') not in ('waiting_placement','running'):
                raise RuntimeError('未确认主板进入放置或运行状态')
            return current
        if (current.get('pool_trial_state') not in ('idle','complete','cancelled','failed')
                or current.get('pwm_enabled') is not False or current.get('active') is not False):
            raise RuntimeError('主板仍在执行动作或 PWM 未停')
        return current

    def water_request(self, body, monitor):
        a=self.app
        direct=body['trial_id']==WATER_DIRECT
        tuned='water_task' in body
        upload=body['action']=='water_upload'
        launch=body['action']=='water_launch'
        if body['trial_id']==WATER_COORD and not (upload or launch):
            raise ValueError('协同任务仅允许上传回读后启动')
        required={'device_id','boot_id','parameter_revision','prior_session',
                  'confirm_water','action','trial_id','clearance_sha256'}
        if (upload or launch) and not tuned:
            raise ValueError('缺少任务包')
        if launch:
            required.add('plan_id')
            if type(body.get('plan_id')) is not int or not 0<body['plan_id']<=0xffffffff:
                raise ValueError('缺少已回读的任务编号')
        if tuned:
            required.add('water_task')
            check_task(body['trial_id'],body.get('wrist'),body['water_task'],staged=upload or launch)
            body=dict(body,water_task=wire_task(body['water_task']))
            if 'w4_extra_mm' in body or 'w4_extra_um' in body:
                raise ValueError('任务不接受外部净空参数')
            if body.get('wrist')==2:
                body=dict(body,w4_extra_mm=W4_EXTRA_MM)
        elif direct:
            if set(body)!=required:
                raise ValueError('展腕直启不接受外部参数')
            body=dict(body,wrist=2,weight_mn=70,w4_extra_mm=W4_EXTRA_MM)
        else:
            required.add('clearance_checked')
        required.update(('wrist','weight_mn'))
        extra_um=None
        if body.get('wrist')==2:
            required.add('w4_extra_mm')
            extra=body.get('w4_extra_mm')
            if type(extra) not in (int,float) or not 0<extra<=W4_EXTRA_MM:
                raise ValueError('展腕需核实含测量误差的额外侵入上界，未知或超出 0.68 mm 不布置')
            # The wire format is integral micrometres. Never round an upper bound down.
            extra_um=math.ceil(extra*1000)
        proof=WATER_TASK_SHA256 if upload or launch else WATER_CLEARANCE
        if tuned and 'w480_beta_pct' in body['water_task']:
            proof=C5_PROOF
        if (set(body)!=required or body['confirm_water']!=WATER_ID
                or (body['trial_id'] in (12,13,14) and body['clearance_sha256']!=proof)
                or any(type(body[k]) is not int for k in ('boot_id','parameter_revision','prior_session','weight_mn','wrist'))
                or body['wrist'] not in (1,2) or (not tuned and not direct and body['clearance_checked'] is not True)
                or not ((20<=body['weight_mn']<=150) if tuned else (60<=body['weight_mn']<=95))):
            raise ValueError('组合试验只接受本次确认的装配和负载先验')
        a.busy()
        current=self.read_water_state(body,monitor)
        if body['trial_id'] in (12,13,14) and (current.get('water_rest_ms',0)>0 or
                current.get('water_max_hz')!=1.5 or current.get('water_clearance_sha256')!=proof or
                current.get('boot_id')!=body['boot_id']):
            raise RuntimeError('请等待本轮辨识就绪')
        body=dict(body,clearance_sha256=proof,
                  device_id=current.get('device_id',body.get('device_id')),
                  boot_id=current.get('boot_id',body.get('boot_id')),
                  parameter_revision=current.get('parameter_revision',body.get('parameter_revision')),
                  prior_session=current.get('session_id',body.get('prior_session')))
        wire={k:v for k,v in body.items() if k!='w4_extra_mm'}
        if extra_um is not None:
            wire['w4_extra_um']=extra_um
        if upload:
            if 'grasp_c4_beta_pct' in wire['water_task'] or 'w480_wrist_hz' in wire['water_task']:
                wire['c4_sha256']=C4_SHA
            self.accept(current,monitor)
            previous=current.get('water_plan')
            return wire,previous.get('plan_id') if isinstance(previous,dict) else None
        if launch:
            check_water_plan(current.get('water_plan'),wire)
            verified=self._verified_plan
            bound=(verified and verified[0] is monitor and verified[1]['boot_id']==wire['boot_id']
                   and verified[1]['device_id']==wire['device_id'])
            if bound and (wrist_task(wire['water_task']) or 'w480_beta_pct' in wire['water_task']):
                # A station-wide stop goes through /api/servo, not MotionLink.command.
                if verified[2] is not None and verified[2]!=a.server.stop_epoch:
                    raise RuntimeError('腕部任务上传后已停止，请重新上传')
                # The launch form may contain float32 gains copied from the board.
                check_water_plan(current.get('water_plan'),verified[1])
            elif (bound and verified[1]!=wire) or (bound_task(wire['water_task']) and not bound):
                raise RuntimeError('任务与本站上传回读不符，请重新上传')
        if current.get('imu_recording'):
            raise RuntimeError('主板 IMU 原始采集占用中，请先停止采集')
        # The field grasp3 build mapped the switch to supply checks, unlike 1.7.4/5.
        disabled=current.get('protection_enabled') is False
        guard=not (disabled and current.get('overcurrent_stop_supported') is False)
        if guard and disabled and body['trial_id'] not in WATER_TASK_IDS:
            raise RuntimeError('主板未启用电流保护')
        if guard and current.get('external_supply_mode'):
            raise RuntimeError('池试需要电池供电，主板当前为外接电源模式')
        if current.get('protection_latched'):
            raise RuntimeError('保护锁定：'+str(current.get('servo_reason'))+'，请检查舵机与保护')
        if guard and current.get('water_battery_ready') is not True:
            raise RuntimeError('电池或保护未就绪，请检查供电与保护锁定')
        if current.get('depth_sensor_valid') is not True:
            raise RuntimeError('深度无效，请检查压力计和水面归零')
        if current.get('pose_valid') is not True:
            raise RuntimeError('IMU 姿态无效')
        measured=current.get('water_pressure_measured_hz')
        if current.get('water_pressure_hz') not in (10,20,50):
            raise RuntimeError('压力档位需为 10、20 或 50 Hz')
        if not tuned and (type(measured) not in (int,float) or not math.isfinite(measured) or measured<8):
            raise RuntimeError('双腕态池试需要压力档位 10、20 或 50 Hz，实测至少 8 Hz')
        if body['trial_id']==13:
            p=current.get('yaw_probe') or {}
            if (current.get('pool_trial_state')!='complete' or current.get('pool_trial_id')!=12
                    or p.get('axis')!='K' or p.get('current') is not True or p.get('lock_ready') is not True
                    or type(p.get('baseline_mask')) is not int or p['baseline_mask']!=0 or p.get('reason')!=0
                    or p.get('cycles')!=10 or p.get('step')!=10
                    or p.get('session')!=body['prior_session'] or p.get('stop_revision')!=body['parameter_revision']
                    or p.get('previous_session')!=p['session']-1 or not 6<=p.get('paired_response_dps',0)<=60
                    or (current.get('water') or {}).get('wrist')!=body['wrist']
                    or (current.get('water') or {}).get('weight_mn')!=body['weight_mn']
                    or (current.get('water') or {}).get('pressure_hz')!=current['water_pressure_hz']
                    or (current.get('water') or {}).get('w4_extra_um')!=extra_um):
                raise RuntimeError('需要同腕态、同净空上界、同负载先验、同压力档位的两轮有效 K 辨识，未启动锁航')
        self.accept(current,monitor)
        return wire,None

    def command(self, body, *, request_epoch=None):
        if body.get('action') not in ('water_upload','water_launch'):
            return self._command(body,request_epoch)
        # Serialize only staged transactions. Stop must never wait for a readback.
        if not self._plan_lock.acquire(blocking=False):
            raise RuntimeError('池试任务正在上传或启动，请等待读回')
        try:
            return self._command(body,request_epoch)
        finally:
            self._plan_lock.release()

    def _command(self, body, request_epoch):
        a = self.app
        action = body.get('action')
        if action not in ('start','water_upload','water_launch','pool_trial_start','pool_trial_stop','heartbeat','set_frequency','stop'):
            raise ValueError('不支持的运动命令')
        if a.source != 'live':
            raise RuntimeError('请先连接主板；离线预演不会发送运动命令')
        monitor = a.server.monitor
        probe = action=='pool_trial_start' and type(body.get('trial_id')) is int and body['trial_id'] in (5,6,7)
        water = action in ('pool_trial_start','water_upload','water_launch') and type(body.get('trial_id')) is int and body['trial_id'] in (10,11,12,13,14,WATER_DIRECT,WATER_COORD)
        if action in ('water_upload','water_launch') and not water:
            raise ValueError('任务编号无效')
        if ({'water_task','route_kind','route_cm','route_yaw','grasp_lead_cm','grasp_c4_beta_pct','w480_beta_pct','w480_wrist_hz','w480_delay_s','stop_at_end','c5_beta_pct','maneuver','fast_stroke','stroke_ratio','lift_ratio','confirm_water','wrist',
             'clearance_checked','clearance_sha256','w4_extra_mm','w4_extra_um',*WRIST_FIELDS,*WRIST_OPTIONS,*GRASP_FIELDS} & body.keys()
                and not water and action not in ('stop','pool_trial_stop')):
            raise ValueError('组合试验不兼容其他运动命令')
        if (('confirm_yaw_probe' in body or 'confirm_probe_window' in body) and not probe
                and action not in ('stop','pool_trial_stop')):
            raise ValueError('自动辨识确认仅限池试 5、6、7')
        if water:
            plan,previous_plan_id=self.water_request(body,monitor)
            payload=plan
            if action=='water_launch':
                payload={k:plan[k] for k in ('action','device_id','boot_id','plan_id','parameter_revision','prior_session')}
            if (request_epoch is not None and a.server.stop_epoch!=request_epoch) or (
                    a.source!='live' or a.server.monitor is not monitor):
                raise RuntimeError('已停止或连接已变化，取消本次池试')
            if action in ('water_upload','water_launch'):
                self._verified_plan=None
        elif action in ('start', 'pool_trial_start'):
            confirm = (action=='pool_trial_start' and type(body.get('trial_id')) is int
                       and body['trial_id'] in (1,3) and body.get('confirm_yaw_recheck') is True)
            config = validate(body.get('config'),allow_recheck=confirm)
            if probe:
                check_probe(body,config)
            if 'confirm_yaw_recheck' in body and not config['unified_yaw_recheck']:
                raise ValueError('主动复核确认与本次配置不一致')
            if not probe:a.yield_manual_for_takeover()
            a.busy()
            if probe:
                current=a.transport(monitor.url,'/api/motion',timeout=1.5)
                self.accept(current,monitor)
                if body['trial_id'] in WINDOWS and current.get('yaw_window_protocol')!=WINDOW_ID:
                    raise RuntimeError('短窗或零差动检查需要匹配 1.2.12 主板，未发送')
                if (current.get('yaw_probe_protocol')!=PROBE_ID or current.get('yaw_controller_id')!=RECHECK_ID
                        or current.get('active') is not False or current.get('pwm_enabled') is not False
                        or current.get('pool_trial_state') not in ('idle','complete','cancelled','failed')
                        or body.get('device_id')!=a.device_id or type(body.get('parameter_revision')) is not int
                        or body['parameter_revision']!=current.get('parameter_revision')
                        or (current.get('yaw_probe') or {}).get('rest_ms',0)>0):
                    raise RuntimeError('需要同一台空闲的 1.2.11 或更新兼容主板、当前参数修订及停机后至少 10 秒静置')
            else:
                current = self.command_state(monitor, need_config=True)
            if type(current.get('boot_id')) is not int or (probe and body.get('boot_id')!=current['boot_id']):
                raise RuntimeError('主板启动会话尚未就绪')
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
            payload = dict(action=action,boot_id=current['boot_id'])
            wire=motion_wire_config(config, current)
            if current.get('internal_imu_mount_available') is not True:
                wire['mount_deg']=copy.deepcopy(current.get('config',{}).get('mount_deg',[0,0,0]))
            payload.update(config=wire)
            if action == 'pool_trial_start':
                trial_id=body.get('trial_id')
                if type(trial_id) is not int or not 1<=trial_id<=7:
                    raise ValueError('池试编号必须为 1 至 7')
                if not config['stabilize'] or not config['depth_hold'] or not config['autonomous']:
                    raise ValueError('池试要求启用姿态稳定、深度保持和板载自主运行')
                if config['controller_id']!=3 and abs(config['depth_kp_us_per_m']) < 1e-3:
                    raise ValueError('池试需要非零深度比例增益；当前配置无法跟踪上下目标或抑制前进时的深度漂移')
                config['yaw_rate_dps']=0.0
                payload['config']['yaw_rate_dps']=0.0
                payload['trial_id']=trial_id
                if confirm:payload['confirm_yaw_recheck']=True
                if probe:payload['confirm_yaw_probe']=body['confirm_yaw_probe']
                if trial_id in WINDOWS:payload['confirm_probe_window']=body['confirm_probe_window']
                if trial_id==3:
                    forces=body.get('forward_force_demands_n')
                    if (not isinstance(forces,list) or len(forces)!=2 or
                        any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=10 for v in forces) or
                        not forces[0]<forces[1]):
                        raise ValueError('前进推力必须是递增的两个有效需求')
                    payload['forward_force_demands_n']=forces
        elif action in ('heartbeat', 'set_frequency'):
            current = self.command_state(monitor)
            if current.get('active') is not True or any(type(current.get(k)) is not int for k in ('boot_id','session_id')):
                raise RuntimeError('需要运行中的运动会话')
            payload = dict(action=action,boot_id=current['boot_id'],session_id=current['session_id'])
            if action == 'set_frequency':
                target = body.get('frequency_hz')
                if type(target) not in (int, float) or not math.isfinite(target) or target<=0:
                    raise ValueError('目标频率必须是大于 0 的有限数值')
                if current.get('variable_frequency_available') is not True:
                    raise RuntimeError('当前固件不支持运行中变频，请升级至 0.7.1 或更高版本')
                payload['frequency_hz'] = target
        elif action in ('stop','pool_trial_stop'):
            self._verified_plan=None
            payload = {'action': 'stop'}
        # No retry, and no background renewal after browser close/disconnect.
        result = a.transport(monitor.url, '/api/motion', payload, timeout=1.5)
        if result.get('accepted') is not True:
            raise RuntimeError('主板未接受运动命令')
        verify_live=action in ('water_upload','water_launch') and (
            wrist_task(body['water_task']) or 'w480_beta_pct' in body['water_task'])
        if verify_live:
            name='W480 展腕' if 'w480_beta_pct' in body['water_task'] else '抓取' if body['water_task'].get('wrist_grasp') else '扑腕'
            if any(result.get(k)!=payload[k] for k in ('device_id','boot_id')):
                raise RuntimeError(f'{name}任务回执设备或开机号不符，请核实主板状态，未重发')
        full=result.get('protocol')=='dumbo_motion_v1'
        if full:
            if payload['action']=='stop' and result.get('pwm_enabled') is not False:
                raise RuntimeError('主板尚未确认全部 PWM 停止')
            result=water_state(result)
            if not verify_live:self.accept(result, monitor)
        else:
            # 快通道回执只证明命令完成，不伪造新会话号或刷新旧姿态年龄。
            control = result.get('control') or {}
            receipt = result.get('receipt') or {}
            if (control.get('protocol') != 'dumbo_control_v1'
                    or (payload['action']!='stop' and result.get('boot_id')!=payload.get('boot_id'))
                    or receipt.get('phase') != 'completed'
                    or receipt.get('accepted') is not True):
                raise RuntimeError('运动命令回执身份或执行状态不符')
            if payload['action']=='stop' and control.get('pwm_enabled') is not False:
                raise RuntimeError('主板尚未确认全部 PWM 停止')
            result = {**result, 'motion_state_pending': True}
        if action=='water_upload' and bound_task(payload['water_task']):
            # ControlClient.send already did an independent motion GET; a fast receipt did not.
            response=result if verify_live and full and 'control' in result else None
            current=self.read_water_state(payload,monitor,response=response)
            plan_id=check_water_plan(current.get('water_plan'),payload)
            if plan_id==previous_plan_id:
                raise RuntimeError('未读回新的板端任务编号，请重新上传')
            if request_epoch is not None and a.server.stop_epoch!=request_epoch:
                raise RuntimeError('上传回读期间已停止，请重新上传')
            self.accept(current,monitor)
            launch=dict(copy.deepcopy(payload),action='water_launch',plan_id=plan_id)
            self._verified_plan=(monitor,launch,request_epoch)
        elif verify_live:
            try:
                current=self.read_water_state(plan,monitor,launched=True,response=result if full else None)
            except (OSError,RuntimeError,ValueError,http.client.HTTPException) as error:
                raise RuntimeError(f'{name}启动已受理，回读未确认：{error}。请核实主板状态，未重发') from error
            self.accept(current,monitor)
        if verify_live:
            result={**result,**current,'motion_state_pending':False}
        if action in ('water_upload','water_launch'):
            task=body['water_task']
            wrist_mode='无级收腕，最快' if task.get('wrist_variable') else '扑腕'
            if 'wrist_delay_s' in task:
                wrist_mode=f"腕部启动不应期 {task['wrist_delay_s']} s，{wrist_mode}"
            duration=(f"{wrist_mode} {task['wrist_hz']:.2f} Hz，介入激进度 {task.get('wrist_aggression',50)}，水面下 0.20 m，手动停止，提醒 {task['run_s']} s"
                      if task.get('wrist_assist') else f"运行 {task['run_s']} s")
            if task.get('wrist_grasp'):
                duration='抓取，'+', '.join(f'{k}={task[k]}' for k in GRASP_LIMITS)
                if 'grasp_c4_beta_pct' in task:
                    duration+=f"，C4 五输入抓取 β {task['grasp_c4_beta_pct']}%，自动释放 {task['grasp_auto_release']}"
            if 'w480_beta_pct' in task:
                mode=f"整拍扑腕，启动不应期 {task.get('w480_delay_s',1)} s" if 'w480_wrist_hz' in task else '固定展腕'
                if 'route_kind' in task:
                    mode+=(' 两潜两浮' if task['route_kind']==1 else ' 近底前进')+f" 深度 {task['route_cm']} cm，航向 {task['route_yaw']}°，前推 {task['forward_pct']}%"
                end='到时停机' if task.get('stop_at_end') else '仅提醒，手动停止'
                duration=f"W480 {mode}，爆发度 {task['w480_beta_pct']}%，{task['run_s']} s {end}"
            a.workspace.event('池试任务已上传' if action=='water_upload' else '已启动板端任务',
                              detail=f"项目 {body['trial_id']}，{duration}，配重 {task['ballast_g']} g，日志 {task['log_enabled']}")
        elif action in ('start','pool_trial_start'):
            if not probe and not water:self.save({**config,'unified_yaw_recheck':False})
            wait=payload.get('water_task',{}).get('wait_s',20)
            a.workspace.event('板载池试已受理' if action=='pool_trial_start' else '板载运动启动命令已完成',
                              detail=f'设定放置 {wait} s，实际倒计时以主板为准' if action=='pool_trial_start' else '')
        elif action == 'stop':
            a.workspace.event('发生器与全部 PWM 已停止')
        elif action == 'set_frequency':
            a.workspace.event('发生器目标频率已更新', detail=f"会话 {body['session_id']}；目标 {target:g} Hz")
        return result
