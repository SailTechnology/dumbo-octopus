"""Independent beacon controller, sharing the optical station's frequency plan."""
import copy
import math
import re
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
        self.sample_run = app.workspace.store.load('pool_sample_beacon', {})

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
                epoch=self.app.server.stop_epoch
                with self.app.server.gcs_control:
                    if self.continuous and self.status.get('running') and not self.owns_sample(self.status,self.sample_run):
                        self.post({'action':'start','lease_ms':self.run_lease_ms},epoch)
                        self.renew_at=time.monotonic()+self.run_lease_ms/2000
            if time.monotonic()-self.device_checked>2:
                status=self.app.transport(self.target['url'], '/api/status')
                if status.get('device_id')!=self.target['device_id']:
                    raise RuntimeError('信标状态身份不符')
                self.device_status,self.device_checked=status,time.monotonic()
            self.error = ''
        except (OSError, RuntimeError, ValueError) as error:
            self.error = str(error)

    def verify(self, target=None):
        self.sync_target()
        if target is not None and self.target != target:
            raise RuntimeError('独立信标连接已改变；不向新目标发命令')
        if not self.target.get('url') or not self.target.get('device_id'):
            raise RuntimeError('请先连接并核对独立信标')
        target = target or self.target
        cap = self.app.transport(target['url'], '/api/beacons')
        if cap.get('device_id') != target['device_id'] or cap.get('protocol') != 'dumbo_beacons_v1':
            self.checked = 0
            raise RuntimeError('信标设备身份或协议不符')
        changed = (self.status.get('mode'),self.status.get('applied_command_id')) != (cap.get('mode'),cap.get('applied_command_id'))
        self.status, self.checked = cap, time.monotonic()
        self.error = ''
        self.app.server.station.beacon_status.update(connected=True,control_supported=True,
            run_supported=bool(cap.get('limits',{}).get('run_max_lease_ms')),device_id=self.target['device_id'],
            checked_at=time.time(),capabilities=copy.deepcopy(cap),device_status=copy.deepcopy(self.device_status))
        if changed:
            self.app.server.station._remember_beacon(cap)  # Includes R8-local lease expiry.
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

    def post(self, request, epoch=None, *, target=None, require=None):
        before=self.verify(target)
        if require is not None and not require(before):
            raise RuntimeError('信标从上一次回读后已改变，未发送命令')
        target = target or self.target
        if request['action'] != 'off' and epoch is not None and epoch != self.app.server.stop_epoch:
            raise RuntimeError('控灯操作已被较新的关闭请求取消')
        response = self.app.transport(target['url'], '/api/beacons', request)
        if response.get('accepted') is not True or type(response.get('command_id')) is not int:
            raise RuntimeError('信标未受理命令')
        check = self.verify(target)
        if check.get('applied_command_id') != response['command_id']:
            raise RuntimeError('未回读到匹配的信标应用 ID；输出状态待确认')
        self.app.server.station._remember_beacon(check, command=True)
        return check

    def matching_plan(self, cap, rows=None):
        applied = {row['channel']: row for row in cap.get('channels', [])}
        if rows is not None and (len(cap.get('channels',[]))!=10 or set(applied)!=set(range(1,11))):
            raise RuntimeError('R8 未回读十路唯一通道')
        for row in self.plan() if rows is None else rows:
            saved = applied.get(row['channel'], {})
            frequency = row['frequency_hz']
            # Disabled, unspecified channels use the same harmless draft default
            # for transmission and comparison.
            if frequency is None and not row['enabled']:
                frequency = 8
            if saved.get('configured_enabled') is not row['enabled'] or not abs(saved.get('configured_frequency_hz', -1)-frequency) <= .0006 or not abs(saved.get('configured_duty', -1)-row['duty']) <= .0006:
                raise RuntimeError('信标应用配置与接收频率方案不同；请先下发配置并回读')

    @staticmethod
    def owns_sample(cap, receipt):
        if not receipt or cap.get('running') is not True:
            return False
        return (cap.get('device_id') == receipt.get('beacon_device_id') and
                cap.get('applied_command_id') == receipt.get('beacon_command_id') and
                any(c.get('enabled') is True and c.get('phase_start_us') == receipt.get('beacon_phase_start_us')
                    for c in cap.get('channels', [])))

    def finish_sample(self, receipt):
        """Only turn off the same R8 modulation run. Never follow a changed target."""
        target = dict(self.target)
        if target.get('device_id') != receipt.get('beacon_device_id'):
            raise RuntimeError('信标身份已切换，未发送关灯')
        cap = self.verify(target)
        if cap.get('active') is False:
            return '信标已回读关闭'
        if not self.owns_sample(cap, receipt):
            raise RuntimeError('当前信标输出不是本轮，未发送关灯')
        if self.post({'action':'off'}, target=target,require=lambda c:self.owns_sample(c,receipt)).get('active') is not False:
            raise RuntimeError('信标关闭未确认')
        return '本轮信标已回读关闭'

    def start_pool_encoding(self, expected_id, lamps, lease, minimum_left, epoch, board_key=None):
        """Use the same finite, verified modulation for a light-only check or a board run."""
        self.sync_target()
        target = dict(self.target)
        if (not isinstance(expected_id,str) or not re.fullmatch('[0-9a-f]{12}',expected_id)
                or target.get('device_id') != expected_id or expected_id == self.app.device_id):
            raise RuntimeError('请先连接独立 R8 并核对本轮信标身份')
        cap = self.verify(target)
        if self.continuous or cap.get('active') is not False:
            raise RuntimeError('信标已有输出；请先结束辨认或手动关灯，再开始采样')
        health = self.app.transport(target['url'],'/api/status')
        if (health.get('device_id') != expected_id or health.get('boot_confirmed') is not True
                or health.get('timer_healthy') is not True or health.get('ota_busy') is not False
                or cap.get('timing_fault') is not False or cap.get('outputs_locked') is not False):
            raise RuntimeError('R8 未就绪、输出锁定或定时故障；未启动采样')
        if cap.get('limits',{}).get('run_max_lease_ms',0) < lease:
            raise RuntimeError('R8 单次租约不支持所需时长')
        channels = [dict(channel=r['channel'],frequency_hz=r['frequency_hz'] or 8,
                         duty=r['duty'],enabled=r['enabled']) for r in lamps]
        configured=self.post({'action':'configure','channels':channels},epoch,target=target,
                             require=lambda c:c.get('active') is False and c.get('applied_command_id')==cap['applied_command_id'])
        self.matching_plan(configured,lamps)
        sent = time.monotonic()
        try:
            cap = self.post({'action':'start','lease_ms':lease},epoch,target=target,
                            require=lambda c:c.get('active') is False and c.get('applied_command_id')==configured['applied_command_id'])
        except Exception as exc:
            raise RuntimeError(f'R8 启动未确认；未启动主板、不重发，可能已进入 {lease/1000:g} 秒有限租约：{exc}') from exc
        on = sorted((c for c in cap.get('channels',[]) if c.get('enabled')),key=lambda c:c['channel'])
        if not on or type(on[0].get('phase_start_us')) is not int or on[0]['phase_start_us'] <= 0:
            raise RuntimeError('R8 有限租约已发送，但无可核对的运行相位；未启动主板，请核对或关灯')
        receipt = dict(beacon_device_id=expected_id,beacon_command_id=cap['applied_command_id'],
                       beacon_phase_start_us=on[0]['phase_start_us'])
        try:
            if (cap.get('running') is not True or cap.get('identifying') is not False or cap.get('timing_fault') is not False
                    or [c['channel'] for c in on] != [r['channel'] for r in lamps if r['enabled']]
                    or not all(c.get('phase_start_us')==receipt['beacon_phase_start_us'] for c in on)):
                raise RuntimeError('六路编码启用/相位回读不符')
            self.matching_plan(cap,lamps)
            for c in on:
                if c.get('frequency_hz')!=c['configured_frequency_hz'] or c.get('duty')!=c['configured_duty']:
                    raise RuntimeError('R8 当前载频或占空比与配置不一致')
            # Conservatively charge the entire start/readback round-trip to the lease.
            budget = cap.get('lease_remaining_ms',0)-(time.monotonic()-sent)*1000
            if not math.isfinite(budget) or budget < minimum_left:
                raise RuntimeError('R8 回读过迟，剩余租约不足')
            if board_key is not None:
                self.sample_run = {**board_key,**receipt}
                self.app.workspace.store.save('pool_sample_beacon',self.sample_run)
        except Exception as exc:
            try: self.finish_sample(receipt)
            except Exception as stop: raise RuntimeError(f'{exc}；关闭未确认：{stop}') from exc
            raise
        return receipt, [c['frequency_hz'] for c in on], sent+min(lease,cap['lease_remaining_ms'])/1000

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
        if action != 'off' and self.owns_sample(cap,self.sample_run):
            raise RuntimeError('本轮板载采样占用六灯；请先取消采样或显式关灯')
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
