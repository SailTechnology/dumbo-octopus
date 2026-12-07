"""Independent beacon controller, sharing the optical station's frequency plan."""
import copy
import math
import time
from core import finite, text_value
from frequency_plans import infer_plan, inspect_sampling


class BeaconLink:
    def __init__(self, app):
        self.app = app
        self.target = app.workspace.store.load('beacon_connection', {'url': '', 'device_id': ''})
        self.duties = app.workspace.store.load('beacon_duties', {})
        self.status = {}
        self.checked = 0
        self.error = ''
        self.device_status = {}
        self.device_checked = 0
        self.control_enabled = False
        self.continuous = False
        self.renew_at = 0
        self.run_lease_ms = 3600000

    def sync_target(self):
        target = self.app.server.station.draft['beacon_device']
        if target != self.target:
            self.target = copy.deepcopy(target)
            self.status, self.checked = {}, 0
            self.device_status, self.device_checked = {}, 0
            self.error = '标定工作台的信标目标已改变，请重新核对身份'

    def plan(self):
        draft = self.app.server.station.draft
        rows = []
        for channel in range(1, 11):
            original = next((x for x in draft['beacons'] if x['channel'] == channel), None)
            rows.append({**copy.deepcopy(original or {'id': f'beacon{channel}', 'label': f'信标 {channel}',
                'enabled': False, 'channel': channel, 'frequency_hz': 8, 'position_m': [None]*3}),
                'duty': self.duties.get(str(channel), .25)})
        return rows

    def snapshot(self):
        self.sync_target()
        age = time.monotonic()-self.checked if self.checked else None
        return {'target': self.target, 'connected': age is not None and age < 4 and not self.error,
                'age_s': age, 'status': copy.deepcopy(self.status), 'device_status': copy.deepcopy(self.device_status),
                'error': self.error, 'plan': self.plan(),'continuous':self.continuous}

    def poll(self):
        if not self.target.get('url') or not self.checked:
            return
        try:
            self.verify()
            if self.continuous and not self.status.get('running'):
                self.continuous=False
            if self.continuous and time.monotonic()>=self.renew_at:
                self.post({'action':'start','lease_ms':self.run_lease_ms},self.app.server.stop_epoch)
                self.renew_at=time.monotonic()+self.run_lease_ms/2000
            if time.monotonic()-self.device_checked>2:
                status=self.app.transport(self.target['url'], '/api/status')
                if status.get('device_id')!=self.target['device_id']:
                    raise RuntimeError('信标状态身份不符')
                self.device_status,self.device_checked=status,time.monotonic()
            self.error = ''
        except (OSError, RuntimeError, ValueError) as error:
            self.error = str(error)

    def verify(self):
        self.sync_target()
        if not self.target.get('url') or not self.target.get('device_id'):
            raise RuntimeError('请先连接并核对独立信标')
        cap = self.app.transport(self.target['url'], '/api/beacons')
        if cap.get('device_id') != self.target['device_id'] or cap.get('protocol') != 'dumbo_beacons_v1':
            self.checked = 0
            raise RuntimeError('信标设备身份或协议不符')
        self.status, self.checked = cap, time.monotonic()
        self.error = ''
        self.app.server.station.beacon_status.update(connected=True,control_supported=True,
            run_supported=bool(cap.get('limits',{}).get('run_max_lease_ms')),device_id=self.target['device_id'],
            checked_at=time.time(),capabilities=copy.deepcopy(cap),device_status=copy.deepcopy(self.device_status))
        return cap

    def connect(self, payload, *, allow_read_only=False):
        from viewer import board_url
        target = {'url': board_url(payload.get('url', '')), 'device_id':payload.get('device_id','')}
        status = self.app.transport(target['url'], '/api/status')
        if not target['device_id']:
            known=self.app.workspace.store.load('beacon_connection',{})
            target['device_id']=known.get('device_id') if known.get('url')==target['url'] else status.get('device_id')
        target['device_id']=text_value(target['device_id'],'信标设备 ID',64)
        if status.get('device_id') != target['device_id']:
            raise ValueError('信标身份不符')
        if target['device_id'] == self.app.device_id:
            raise ValueError('信标应为独立设备，不能指向机器人主控')
        cap = self.app.transport(target['url'], '/api/beacons')
        if cap.get('protocol') != 'dumbo_beacons_v1' or cap.get('device_id') != target['device_id']:
            raise ValueError('设备未提供兼容信标协议')
        draft = copy.deepcopy(self.app.server.station.draft)
        draft['beacon_device'] = target
        self.app.server.station.save_draft(draft)
        self.target, self.status, self.checked = target, cap, time.monotonic()
        self.device_status,self.device_checked,self.error=status,time.monotonic(),''
        self.control_enabled=True
        self.app.workspace.store.save('beacon_connection', target)
        self.app.server.station.beacon_status = {'connected': True, 'control_supported': True,
            'device_id': target['device_id'], 'checked_at': time.time(), 'capabilities': cap,
            'run_supported': bool(cap.get('limits', {}).get('run_max_lease_ms')),
            'version': status.get('version'), 'device_status': status,
            'message': '已由统一地面站核对信标身份和协议'}
        self.app.workspace.event('独立信标已连接', detail=target['device_id'])
        return self.snapshot()

    def save(self, payload):
        rows = payload.get('channels')
        if not isinstance(rows, list) or len(rows) != 10:
            raise ValueError('需要十路信标配置')
        clean, frequencies, duties = [], [], {}
        for i, row in enumerate(rows, 1):
            if not isinstance(row, dict) or type(row.get('channel')) is not int or row['channel'] != i or not isinstance(row.get('enabled'), bool):
                raise ValueError('信标通道应按 1～10 排列，启用状态需为布尔值')
            freq = row.get('frequency_hz')
            if freq is None and not row['enabled']:
                freq = 8
            finite(freq, '信标频率 Hz', 1, 100)
            if abs(freq*1000-round(freq*1000)) > 1e-6:
                raise ValueError('当前信标频率分辨率为 0.001 Hz')
            duty = finite(row.get('duty'), '亮灯占空比', .05, .5)
            if abs(duty*1000-round(duty*1000)) > 1e-6:
                raise ValueError('占空比分辨率为 0.001')
            if row['enabled']:
                frequencies.append(freq)
            position = row.get('position_m')
            if not isinstance(position, list) or len(position) != 3:
                raise ValueError('信标坐标应为三个分量')
            for value in position:
                if value is not None:
                    finite(value, '信标坐标 m', -1000, 1000)
            clean.append({'id': text_value(row.get('id'), '信标 ID', 40), 'label': text_value(row.get('label'), '信标名称', 40),
                          'channel': i, 'enabled': row['enabled'], 'frequency_hz': freq, 'position_m': position})
            duties[str(i)] = duty
        plan = infer_plan(clean)
        draft = copy.deepcopy(self.app.server.station.draft)
        draft['beacons'] = clean
        draft['decoder']['source'] = 'configured_beacons'
        if 'decoder' in payload:
            decoder=payload['decoder']
            if not isinstance(decoder,dict) or set(decoder)-{'window_s','update_interval_ms'}:raise ValueError('解调设置无效')
            draft['decoder'].update(copy.deepcopy(decoder))
        self.app.server.station.save_draft(draft)
        self.duties = duties
        self.app.workspace.store.save('beacon_duties', duties)
        self.app.workspace.event('信标逐路设置已保存', detail='已保留所有通道的手动数值；未控制灯光')
        return self.snapshot()

    def post(self, request, epoch=None):
        self.verify()
        if request['action'] != 'off' and epoch is not None and epoch != self.app.server.stop_epoch:
            raise RuntimeError('控灯操作已被较新的关闭请求取消')
        response = self.app.transport(self.target['url'], '/api/beacons', request)
        if response.get('accepted') is not True or type(response.get('command_id')) is not int:
            raise RuntimeError('信标未受理命令')
        check = self.verify()
        if check.get('applied_command_id') != response['command_id']:
            raise RuntimeError('未回读到匹配的信标应用 ID；输出状态待确认')
        self.app.server.station._remember_beacon(check, command=True)
        return check

    def matching_plan(self, cap):
        applied = {row['channel']: row for row in cap.get('channels', [])}
        for row in self.plan():
            saved = applied.get(row['channel'], {})
            frequency = row['frequency_hz']
            # Disabled, unspecified channels use the same harmless draft default
            # for transmission and comparison.
            if frequency is None and not row['enabled']:
                frequency = 8
            if saved.get('configured_enabled') != row['enabled'] or abs(saved.get('configured_frequency_hz', -1)-frequency) > .0006 or abs(saved.get('configured_duty', -1)-row['duty']) > .0006:
                raise RuntimeError('信标应用配置与接收频率方案不同；请先下发配置并回读')

    def command(self, payload):
        action = payload.get('action')
        if action not in ('off', 'identify', 'configure', 'start', 'run'):
            raise ValueError('不支持的信标动作')
        epoch = self.app.server.stop_epoch
        if self.app.source != 'live' and not self.control_enabled:
            raise RuntimeError('请先连接独立信标')
        station = self.app.server.station
        if action != 'off':
            station.busy()
            if station.capture.get('state') == 'running':
                raise RuntimeError('请先完成或取消当前标定点，再改变信标')
        else:
            station.capture_cancel.set()
        cap = self.verify()
        if action == 'off':
            self.continuous=False
            if self.post({'action': 'off'}).get('active'):
                raise RuntimeError('信标关闭状态尚未确认')
        elif action == 'identify':
            channel = payload.get('channel')
            if type(channel) is not int or not 1 <= channel <= 10:
                raise ValueError('辨认通道必须为 1～10')
            self.post({'action': 'identify', 'channel': channel, 'lease_ms': 5000}, epoch)
        elif action == 'configure':
            infer_plan(self.plan())
            if cap.get('active'):
                self.post({'action':'off'})
            channels = [{'channel': row['channel'], 'frequency_hz': row['frequency_hz'] or 8,
                         'duty': row['duty'], 'enabled': row['enabled']} for row in self.plan()]
            self.matching_plan(self.post({'action': 'configure', 'channels': channels}, epoch))
        else:
            lease = payload.get('lease_ms',cap.get('limits',{}).get('run_max_lease_ms',3600000))
            if type(lease) is not int or not 1000 <= lease <= 3600000:
                raise ValueError('运行租约为 1～3600 秒')
            if action == 'run':
                # Old and new pages share this transaction, plan and cancellation.
                if 'duty_percent' in payload:
                    percent = finite(payload['duty_percent'], '占空比 %', 5, 50)
                    self.duties = {str(i): percent/100 for i in range(1, 11)}
                    self.app.workspace.store.save('beacon_duties', self.duties)
                device = self.app.transport(self.target['url'], '/api/status')
                if device.get('device_id') != self.target['device_id'] or not device.get('boot_confirmed') or not device.get('timer_healthy') or device.get('ota_busy'):
                    raise RuntimeError('信标启动/定时器未就绪或正在升级')
                channels = [{'channel': r['channel'], 'frequency_hz': r['frequency_hz'] or 8,
                             'duty': r['duty'], 'enabled': r['enabled']} for r in self.plan()]
                try:
                    self.post({'action': 'off'})
                    self.matching_plan(self.post({'action': 'configure', 'channels': channels}, epoch))
                    result = self.post({'action': 'start', 'lease_ms': lease}, epoch)
                    self.matching_plan(result)
                    if not result.get('running'):
                        raise RuntimeError('信标未按频率表运行')
                except (OSError, RuntimeError, ValueError):
                    try:
                        self.post({'action': 'off'})
                    except (OSError, RuntimeError, ValueError):
                        pass
                    raise
                self.app.workspace.event('信标按表运行', detail=f'{lease/1000:g} 秒 · 配置、应用 ID 与接收方案已核对')
                self.continuous=payload.get('continuous') is True
                self.run_lease_ms=lease
                self.renew_at=time.monotonic()+lease/2000
                return self.snapshot()
            if cap.get('active'):
                raise RuntimeError('信标已运行；请先停止')
            self.matching_plan(cap)
            self.post({'action': 'start', 'lease_ms': lease}, epoch)
        self.app.workspace.event('信标命令已应用', detail=f'{action} · 应用 ID {self.status.get("applied_command_id")}；GPIO 状态回读')
        return self.snapshot()
