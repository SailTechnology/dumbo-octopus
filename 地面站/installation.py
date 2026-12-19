"""Device-bound installation settings; trial presets never own these values."""
import copy
import hashlib
import json
import math
from pathlib import Path
from core import validate_servos
from parameter_contract import defaults, validate, same, with_recovery_defaults

HARDWARE_FIELDS = ('channel', 'direction', 'center_us', 'trim_us', 'min_us',
                   'max_us', 'pwm_half_span_us', 'flap_total_deg')


def hardware(config):
    return {k: copy.deepcopy(config[k]) for k in HARDWARE_FIELDS}


def preserve_hardware(config, current):
    result = copy.deepcopy(config)
    for key in HARDWARE_FIELDS:
        if key in current:
            result[key] = copy.deepcopy(current[key])
    return result


def validate_eyes(value):
    if not isinstance(value, dict) or set(value) != {'left_eye', 'rpy_deg', 'position_mm'}:
        raise ValueError('双眼安装字段不完整或含未知字段')
    if type(value['left_eye']) is not int or value['left_eye'] not in (0, 1):
        raise ValueError('左眼须为硬件 eye0 或 eye1，右眼自动使用另一只')
    for key, limit in (('rpy_deg', 360), ('position_mm', 100000)):
        rows = value[key]
        if not isinstance(rows, list) or len(rows) != 2:
            raise ValueError('双眼安装需要两组数据')
        for row in rows:
            if not isinstance(row, list) or len(row) != 3:
                raise ValueError('每只眼需要三个分量')
            if any(v is not None and (type(v) not in (int, float) or not math.isfinite(v) or abs(v) > limit) for v in row):
                raise ValueError('双眼安装数值无效；未知值请留空')
    return copy.deepcopy(value)


class InstallationService:
    def __init__(self, app):
        self.app = app
        self.current = None

    def baseline(self):
        records = []
        root = Path(self.app.workspace.store.root)/'installation_baselines'
        for path in sorted(root.glob('*.json')):
            try:
                record = json.loads(path.read_text(encoding='utf-8'))
                if (record.get('kind') != 'dumbo_installation_baseline' or
                    record.get('schema_version') != 1 or not isinstance(record.get('device_id'), str)):
                    raise ValueError('版本或设备标识无效')
                motion = record.get('motion') or {}
                if set(motion)-set(HARDWARE_FIELDS):
                    raise ValueError('含未知安装字段')
                validate({**defaults(), **motion})
                if record.get('eyes') is not None:
                    validate_eyes(record['eyes'])
                imu = record.get('imu')
                if imu is not None and (set(imu) != {'angles_deg'} or
                    not isinstance(imu['angles_deg'], list) or len(imu['angles_deg']) != 3 or
                    any(type(v) not in (int, float) or not math.isfinite(v) or abs(v)>360 for v in imu['angles_deg'])):
                    raise ValueError('IMU 安装值无效')
                servos = record.get('servos')
                if servos:
                    validate_servos(dict(schema=1, kind='servo_draft', channels=[
                        dict(id=s['servo'], label=s['label'], parameters=s['parameters']) for s in servos]))
                records.append(record)
            except (ValueError, TypeError, KeyError) as error:
                raise RuntimeError(f'固定参数档案损坏，原文件已保留：{path}') from error
        # A connected board may only see its own baseline. Offline preview of
        # a single record never impersonates a live device or a saved NVS read.
        device = self.app.device_id if getattr(self.app, 'source', None) == 'live' else ''
        if device:
            return next((r for r in records if r['device_id'] == device), None)
        return records[0] if len(records) == 1 else None

    def snapshot(self):
        if self.current and getattr(self.app, 'source', None) == 'live' and self.current['device_id'] == self.app.device_id:
            return dict(copy.deepcopy(self.current), baseline=self.baseline())
        return dict(device_id='', boot_id=None, revision='', imu=None, motion=None,
                    eyes=None, eyes_supported=False, saved={}, errors=['请连接设备并读取安装参数'],
                    storage_path=str(self.app.workspace.store.root), baseline=self.baseline())

    def _check_identity(self, response, device, boot):
        if response.get('device_id') != device or response.get('boot_id') != boot:
            raise RuntimeError('安装参数读取期间设备或启动会话改变，请重新读取')

    def read(self):
        a = self.app
        url = a.require_live()
        board = a.parameters.board()
        device, boot = board['device_id'], board['boot_id']
        imu = a.transport(url, '/api/imu/mount', timeout=3)
        self._check_identity(imu, device, boot)
        errors = []
        supported = True
        eye_board = None
        try:
            eye_board = a.transport(url, '/api/installation', timeout=3)
        except Exception as error:
            # Only a real 404 denotes an older firmware. Timeouts must not
            # masquerade as a successfully read default installation.
            if getattr(error, 'code', None) == 404 or getattr(error, 'status', None) == 404:
                supported = False
                errors.append('当前固件尚无双眼安装存储接口；升级后可保存到主板')
            else:
                raise
        if eye_board is not None:
            self._check_identity(eye_board, device, boot)
            eyes = validate_eyes(eye_board['eyes'])
            if eye_board.get('load_error') not in (None, 'ESP_OK', 'ESP_ERR_NVS_NOT_FOUND'):
                errors.append('主板双眼存档读取异常：' + str(eye_board['load_error']))
        else:
            draft = a.server.station.draft
            eyes = dict(left_eye=draft.get('left_eye', 0),
                        rpy_deg=[copy.deepcopy(e['rpy_deg']) for e in draft['eyes']],
                        position_mm=[[None if v is None else v*1000 for v in e['position_m']] for e in draft['eyes']])
        config = board.get('config', {})
        if any(k not in config for k in HARDWARE_FIELDS):
            raise RuntimeError('主板没有完整的舵机安装参数，请先升级兼容固件')
        if board.get('parameter_load_error') not in (None, 'ESP_OK', 'ESP_ERR_NVS_NOT_FOUND'):
            errors.append('主板运动参数存档读取异常：' + str(board['parameter_load_error']))
        result = dict(device_id=device, boot_id=boot, imu=dict(angles_deg=imu['angles_deg'], saved=imu.get('saved') is True),
                      motion=hardware(config), eyes=eyes, eyes_supported=supported,
                      saved=dict(imu=imu.get('saved') is True, motion=board.get('parameters_saved') is True,
                                 eyes=bool(eye_board and eye_board.get('saved'))),
                      storage_path=str(a.workspace.store.root), errors=errors)
        binding = dict(device_id=device, boot_id=boot, parameter_revision=board['parameter_revision'],
                       imu=result['imu'], motion=result['motion'], eyes=result['eyes'],
                       eyes_revision=eye_board.get('revision') if eye_board else None)
        result['revision'] = hashlib.sha256(json.dumps(binding, sort_keys=True, allow_nan=False).encode()).hexdigest()
        self.current = result
        self.board, self.eye_board = board, eye_board
        if supported and eye_board.get('saved') is True:
            self._use_eyes(eyes)
        a.workspace.store.save('installation_' + hashlib.sha256(device.encode()).hexdigest()[:20],
                               dict(kind='dumbo_installation', schema_version=1, **result))
        return self.snapshot()

    def _use_eyes(self, eyes):
        station = self.app.server.station
        draft = copy.deepcopy(station.draft)
        changed = draft.get('left_eye', 0) != eyes['left_eye']
        draft['left_eye'] = eyes['left_eye']
        for i, eye in enumerate(draft['eyes']):
            position = [None if v is None else v/1000 for v in eyes['position_mm'][i]]
            changed |= eye['position_m'] != position or eye['rpy_deg'] != eyes['rpy_deg'][i]
            eye.update(position_m=position, rpy_deg=copy.deepcopy(eyes['rpy_deg'][i]),
                       label='左眼' if i == eyes['left_eye'] else '右眼')
        if changed:
            draft['geometry_confirmed'] = False
            station.save_draft(draft)

    def air_check(self, body, epoch):
        a = self.app
        servo = body.get('servo')
        if type(servo) is not int or not 0 <= servo < 5:
            raise ValueError('需要物理通道 S0 至 S4')
        url = a.require_live()
        start = body['action'] == 'air_start'
        current = self.read() if start else self.current
        if (not current or not current.get('revision') or
                any(body.get(k) != current[k] for k in ('device_id', 'boot_id', 'revision'))):
            raise RuntimeError('校向基准已改变，请重新读取安装参数')
        device, boot = current['device_id'], current['boot_id']
        program = a.servo_live.program_status()
        self._check_identity(program, device, boot)
        if program.get('air_supported') is not True:
            raise RuntimeError('主板不支持限时校向，未发送动作')
        if start:
            a.busy()
            if body.get('unloaded') is not True:
                raise ValueError('需要确认空载和机械间隙')
            if any(s.get(k) is not False for s in (program, self.board) for k in ('active','pwm_enabled')):
                raise RuntimeError('校向需要所有 PWM 关闭')
            if epoch != a.server.stop_epoch or url != a.require_live():
                raise RuntimeError('启动已取消')
            rev = program['revision']
            ack = a.transport(url, '/api/servo-program', dict(
                action='air_direction', servo=servo, unloaded=True, device_id=device, boot_id=boot,
                expected_revision=rev, parameter_revision=self.board['parameter_revision']), timeout=3)
            self._check_identity(ack, device, boot)
            if ack.get('accepted') is not True:
                raise RuntimeError('校向启动未确认，不重发')
            program = a.servo_live.program_status()
            self._check_identity(program, device, boot)
        else:
            rev = body.get('before')
            if type(rev) is not int or program.get('session_id') != body.get('session_id'):
                raise RuntimeError('校向会话已改变')
        active = program.get('active')
        if (type(active) is not bool or program.get('servo') != servo or
                program.get('mode') != 'air_direction' or program.get('driver_ok') is not True or
                program.get('revision') != rev + (1 if active else 2) or
                program.get('pwm_enabled') is not active or
                program.get('reason') != ('air_direction' if active else 'air_complete')):
            raise RuntimeError('校向被中断或回中停机未确认，请核实输出')
        if not active:
            board = a.parameters.board()
            self._check_identity(board, device, boot)
            motion = current['motion']
            center = math.floor(motion['center_us'][servo]+motion['trim_us'][servo]+.5)
            if (board.get('pwm_enabled') is not False or board.get('active') is not False or
                    board.get('parameter_revision') != self.board['parameter_revision'] or
                    program.get('pulse_us') != center):
                raise RuntimeError('校向结束时标定或输出状态不符')
        return dict(active=active, servo=servo, before=rev, session_id=program['session_id'])

    def command(self, body, epoch=None):
        action = body.get('action')
        if action in ('air_start','air_status'):
            return self.air_check(body, epoch)
        if action == 'read':
            return self.read()
        if action not in ('save_imu', 'save_motion', 'save_eyes'):
            raise ValueError('未知安装参数操作')
        current = self.read()
        if any(body.get(k) != current[k] for k in ('device_id', 'boot_id', 'revision')):
            raise RuntimeError('设备、启动会话或安装参数已改变，请重新读取后合并')
        a = self.app
        a.busy()
        if self.board.get('active') is not False or self.board.get('pwm_enabled') is not False:
            raise RuntimeError('保存安装参数前请停止全部 PWM')
        value = body.get('value')
        if action == 'save_imu':
            if not isinstance(value, dict) or set(value) != {'angles_deg'}:
                raise ValueError('IMU 安装字段无效')
            a.motion.mount(dict(device_id=current['device_id'], boot_id=current['boot_id'], **value))
        elif action == 'save_motion':
            if not isinstance(value, dict) or set(value) != set(HARDWARE_FIELDS):
                raise ValueError('舵机安装字段不完整或含未知字段')
            config = validate({**with_recovery_defaults(self.board['config']), **value})
            a.parameters.command(dict(action='save_hardware', draft_revision=a.parameters.revision(),
                device_id=current['device_id'], boot_id=current['boot_id'],
                parameter_revision=self.board['parameter_revision'], config=config))
        else:
            if not current['eyes_supported']:
                raise RuntimeError('请先升级包含双眼安装接口的固件；尚未写入')
            eyes = validate_eyes(value)
            a.server.station.busy()
            epoch = a.server.stop_epoch
            payload = dict(device_id=current['device_id'], boot_id=current['boot_id'],
                           revision=self.eye_board['revision'], eyes=eyes)
            if epoch != a.server.stop_epoch:
                raise RuntimeError('已被停止请求取消')
            result = a.transport(a.server.monitor.url, '/api/installation', payload, timeout=4)
            check = a.transport(a.server.monitor.url, '/api/installation', timeout=3)
            self._check_identity(check, current['device_id'], current['boot_id'])
            if result.get('accepted') is not True or check.get('saved') is not True or not same(eyes, check.get('eyes')):
                raise RuntimeError('双眼安装写后独立读回不一致；不会自动重发')
        return self.read()
