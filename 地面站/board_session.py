"""主板唯一后台遥测调度；不启动 viewer 或 fusion 的网络线程。"""
import copy
import http.client
import math
import time
import threading

from device_transport import BoardHTTPError, DeviceTransport

RECOVERY_NAMES=('yaw_recovery_enabled','yaw_recovery_state','yaw_lost','yaw_losses',
                'yaw_capped','yaw_limit_n','cruise_refine_enabled','cruise_refined','yaw_weak_cycles')
RECHECK_NAMES=('yaw_recheck_state','yaw_recheck_step','yaw_recheck_reason',
               'yaw_recheck_ratio','yaw_recheck_drive_dps')
GRASP_PHASES=('seek','touch','grasp','secure','lift','arrived','release','done','missed')
WRIST_PHASES=('delay','ready','prepare','close','hold','open','recover')+GRASP_PHASES


def normalize_compact1(data):
    if data.get('format') != 'compact1':
        return data
    result = dict(data)
    layouts = {
        'power': ('external_supply','battery_valid','supply_valid','pack_v','cell1','cell2','valid_mask','current_a','bus_v'),
        'protection': ('enabled','latched','reason','fault_channel','limit_a'),
        'imu': ('ready','pose_valid','age_ms','rpy_deg','rate_dps','temp_c','nav_state'),
        'actuators': ('pwm_enabled','pwm_hz','active_servo','pulse_us','reason'),
        'motion': ('active','session_id','elapsed_ms','current_hz','target_hz','phase_rad','saturated','reason','missed_deadlines'),
        'sweep': ('active','session_id','revision','servo','position','half_period_s','reason'),
        'leds': ('state','battery_state','onboard_rgb','external_rgb'),
        'eyes': ('online','frame_hz'),
        'pool_sample': ('state','session_id','remaining_ms','counts'),
    }
    for key, fields in layouts.items():
        values = data.get(key)
        if not isinstance(values, list) or len(values) != len(fields):
            raise ValueError(f'compact1 遥测字段 {key} 长度错误')
        result[key] = dict(zip(fields, values))
    if data.get('ocp') == 0:
        result['protection']['overcurrent_stop_supported'] = False
    for group, field, length in (('power','current_a',5), ('power','bus_v',5),
                                 ('protection','limit_a',5), ('imu','rpy_deg',3),
                                 ('imu','rate_dps',3), ('actuators','pulse_us',5),
                                 ('leds','onboard_rgb',3), ('leds','external_rgb',3),
                                 ('eyes','online',2), ('eyes','frame_hz',2),
                                 ('pool_sample','counts',3)):
        value = result[group][field]
        if not isinstance(value, list) or len(value) != length:
            raise ValueError(f'compact1 遥测字段 {group}.{field} 长度错误')
    result['power']['cell_v'] = [result['power']['cell1'], result['power']['cell2']]
    if 'yaw_cycle' in data:
        names=('heading_valid','target_yaw_deg','yaw_error_deg','yaw_response_dps',
               'yaw_eq_prior_enabled','yaw_cycle_state','yaw_target_dps','yaw_cycle_dps',
               'yaw_bias_dps','yaw_trim_updates','yaw_channel_command','forward_fraction')
        values=data['yaw_cycle']
        if (not isinstance(values,list) or len(values)!=len(names) or
                any(type(v) is not bool if i in (0,4) else
                    type(v) not in (float,int) or not math.isfinite(v) for i,v in enumerate(values))):
            raise ValueError('compact1 航向遥测无效')
        result['motion'].update(zip(names,values))
    progress=[(key,trial,cycles) for key,trial,cycles in
              (('probe_progress',5,19),('short_progress',6,8),('neutral_progress',7,6)) if key in data]
    if len(progress)>1:raise ValueError('辨识进度冲突')
    if 'wrist_progress' in data and 'water_progress' not in data:
        raise ValueError('S2 腕部遥测缺少池试进度')
    if 'water_progress' in data:
        p=data['water_progress']
        if (progress or 'yaw_recovery' in data or not isinstance(p,list) or len(p)!=14
                or any(type(p[i]) is not int for i in (0,1,2,3,4,7,13)) or p[13] not in (1,2)
                or any(type(p[i]) not in (int,float) or not math.isfinite(p[i]) for i in (5,6,8,9,10,11))
                or type(p[12]) is not bool or p[0] not in (10,11,12,13,14,15,16) or not 1<=p[1]<=6
                or (p[0]==15 and (p[5]!=0 or p[7]!=0))
                or not 0<=p[2]<={12:10,14:6}.get(p[0],0) or not 0<=p[3]<=(60000 if p[0] in (10,11,15,16) else 20000)
                or (p[3] and p[1]!=1) or not 0<=p[4]<=10001 or not 0<=p[5]<=60
                or not 0<=p[6]<=60 or not 0<=p[7]<=(0xffffffff if p[0] in (10,11,16) else 10)
                or abs(p[8])>(130.001 if p[0] in (10,11,15,16) else 40)
                or (p[0]==16 and ((p[6]!=0 and not 12<=p[6]<=18) or
                                    (p[5]!=p[6] if p[7] else p[5]!=0)))):
            raise ValueError('R66 组合试验进度无效')
        state=('idle','waiting_placement','running','complete','failed','cancelled','centering')[p[1]]
        m=result['motion']
        m.update(pool_trial_id=p[0],pool_trial_state=state,pool_trial_wait_remaining_ms=p[3],
                 pool_trial_depth_control_enabled=True,water_rest_ms=p[4],
                 water_progress=dict(step=p[2],gain_dps=p[5],effective_dps=p[6],updates=p[7],trim_mn=p[8],wrist=p[13]),
                 depth_hold_active=p[12],depth_sensor_valid=p[12],
                 depth_sensor_m=p[9] if p[12] else None,depth_m=p[9] if p[12] else None,
                 depth_target_m=p[10] if p[12] else None,depth_error_m=p[9]-p[10] if p[12] else None,
                 depth_rate_mps=p[11] if p[12] else None,yaw_feedback_enabled=p[0] in (13,15,16) and p[12] and p[6]>0)
        if 'wrist_progress' in data:
            w=data['wrist_progress']
            if (p[0]!=16 or p[13]!=2 or not isinstance(w,list) or len(w)!=4
                    or w[0] not in WRIST_PHASES
                    or type(w[1]) is not int or w[1]<0 or type(w[2]) is not int or not 500<=w[2]<=2500
                    or type(w[3]) not in (int,float) or not math.isfinite(w[3])):
                raise ValueError('S2 腕部遥测无效')
            if w[0] in GRASP_PHASES and (w[1]>1 or 'wrist_timing' in data):
                raise ValueError('S2 抓取收拢次数无效或混入腕拍时序')
            m['water_progress'].update(wrist_phase=w[0],wrist_strokes=w[1],wrist_pwm_us=w[2],wrist_trim_mn=w[3])
    if 'wrist_timing' in data:
        m=result['motion']
        timing=data['wrist_timing']
        if (m['active'] is not True or m.get('pool_trial_state')!='running' or 'wrist_progress' not in data
                or not isinstance(timing,list) or len(timing)!=3):
            raise ValueError('S2 无级收腕遥测无效')
        close_ms,cycle_ms,stroke_pct=timing
        # The board latches all three commands together at the start of a stroke.
        if (type(close_ms) is not int or type(cycle_ms) is not int or type(stroke_pct) not in (int,float)
                or (any(timing) and not (0<close_ms<=7000 and close_ms<cycle_ms<=10000
                                         and 0<stroke_pct<=100 and stroke_pct==round(stroke_pct,1)))):
            raise ValueError('S2 无级收腕指令无效')
        m['water_progress'].update(wrist_close_ms=close_ms,wrist_cycle_ms=cycle_ms,wrist_stroke_pct=stroke_pct)
    if 'z' in data:
        # Compact depth: 0 unzeroed, 1 zeroed but stale, 2 fresh; mm; Hz.
        d=data['z']
        if (not isinstance(d,list) or len(d)!=3 or not all(type(x) is int for x in d)
                or d[0] not in (0,1,2)):
            raise ValueError('compact1 深度数据错误')
        result['motion'].update(depth_sensor_valid=d[0]==2,depth_sensor_zeroed=d[0]>0,
                                depth_sensor_m=d[1]*.001 if d[0]==2 else None,water_pressure_hz=d[2])
    if progress:
        key,trial,cycles=progress[0]
        p=data[key]
        if (not isinstance(p,list) or len(p)!=4 or 'yaw_recovery' in data or
                type(p[0]) is not int or not 1<=p[0]<=6 or p[1] not in ('EQ','DW') or
                type(p[2]) is not int or not 0<=p[2]<=cycles or type(p[3]) is not int or
                not 0<=p[3]<=20000 or (p[0]!=1 and p[3])):
            raise ValueError('compact1 自动辨识进度无效')
        stage=('idle','waiting_placement','running','complete','failed','cancelled','centering')[p[0]]
        result['motion'].update(pool_trial_id=trial,pool_trial_state=stage,pool_trial_wait_remaining_ms=p[3],
                                probe_progress=dict(axis=p[1],step=p[2]))
    if 'yaw_recovery' in data:
        values=data['yaw_recovery']
        if ('yaw_cycle' not in data or not isinstance(values,list) or len(values)!=len(RECOVERY_NAMES)
                or any(type(values[i]) is not bool for i in (0,2,4,6,7))
                or any(type(values[i]) is not int or not 0<=values[i]<=limit
                       for i,limit in ((1,3),(3,0xffffffff),(8,2)))
                or type(values[5]) not in (float,int) or not 0<=values[5]<=10
                or values[4]!=(values[5]>0) or (values[7] and not values[6])
                or (not values[0] and any(values[1:]))):
            raise ValueError('compact1 失航保护遥测无效')
        result['motion'].update(zip(RECOVERY_NAMES,values))
    if 'yaw_recheck' in data:
        values=data['yaw_recheck']
        if (result['motion'].get('yaw_recovery_enabled') is not True or not isinstance(values,list)
                or len(values)!=len(RECHECK_NAMES)
                or any(type(values[i]) is not int or not 0<=values[i]<=limit
                       for i,limit in enumerate((5,12,7)))
                or type(values[3]) not in (float,int) or not 0<=values[3]<=2
                or type(values[4]) not in (float,int) or not -4<=values[4]<=4):
            raise ValueError('compact1 主动复核遥测无效')
        result['motion'].update(zip(RECHECK_NAMES,values),yaw_recheck_enabled=True)
    return result


class BoardSession:
    def __init__(self, app, monitor):
        self.app, self.monitor = app, monitor
        self.mode = 'probe'
        self.next_telemetry = self.next_motion = self.next_status = 0.0
        self.next_eyes = self.next_eye_meta = 0.0
        self.eye_active = False
        self.cursor_initialized = False
        self.pending = {'/api/parameters'}
        self.generation = 0
        self.refreshing = False
        self.retry_at = 0.

    def initialize(self, boot):
        self._refresh(boot, self.generation, ('/api/parameters',))

    def refresh_after_restart(self, boot):
        self._refresh(boot, self.generation, ('/api/status','/api/ptk','/api/parameters'))

    def _bind_control(self, data):
        transport, m = self.app.transport, self.monitor
        if isinstance(transport, DeviceTransport) and data.get('control_protocol'):
            transport.bind(m.url, data['device_id'], data['control_protocol'])
        client = getattr(transport, 'command_client', None)
        if client:
            client.set_fast_state(data)

    def _refresh(self, boot, generation, paths):
        """Retry failed GETs independently. A late reply cannot revive an old session."""
        a, m = self.app, self.monitor
        try:
            for path in paths:
                try:
                    data = self.request(path)
                    with a.lock:
                        if (a.source!='live' or m is not a.server.monitor or self.generation!=generation
                                or (a.board or {}).get('boot_id')!=boot):
                            return
                        if data.get('boot_id',boot)!=boot:
                            continue
                        if path=='/api/status':
                            for key in ('pool_sample_protocol','control_protocol'):
                                if key in data:a.board[key]=data[key]
                            for key in ('profile_storage_supported','endstop_probe_supported','direct_target_updates','all_channel_direct_target_updates'):
                                if key in (data.get('servo_test') or {}):
                                    a.board.setdefault('servo_test',{})[key]=data['servo_test'][key]
                            self._bind_control(a.board)
                        elif path=='/api/ptk':
                            a.capability=copy.deepcopy(data)
                        else:
                            a.motion.accept(data,m)
                        self.pending.discard(path)
                except (OSError,RuntimeError,ValueError,KeyError,TypeError,http.client.HTTPException):
                    continue
        finally:
            with a.lock:
                if self.generation==generation:
                    self.refreshing=False
                    self.retry_at=time.monotonic()+2

    def _schedule_refresh(self, boot):
        with self.app.lock:
            if not self.pending or self.refreshing or time.monotonic()<self.retry_at:
                return
            paths=tuple(p for p in ('/api/status','/api/ptk','/api/parameters') if p in self.pending)
            self.refreshing=True
            threading.Thread(target=self._refresh,args=(boot,self.generation,paths),
                             daemon=True,name='board-refresh').start()

    def request(self, path):
        transport=self.app.transport
        if isinstance(transport, DeviceTransport):
            return transport(self.monitor.url, path, timeout=1, priority=False)
        return transport(self.monitor.url, path, timeout=1)

    def accept_board(self, data, now):
        a, m = self.app, self.monitor
        incoming_device=data.get('device_id')
        if not isinstance(incoming_device,str) or not incoming_device:
            raise ValueError('主板未返回设备身份')
        if a.source != 'live' or m is not a.server.monitor:
            return
        with a.lock:
            previous = copy.deepcopy(a.board or {})
            changed_device=a.device_id!=incoming_device
            if (not changed_device and data.get('boot_id') is not None and data.get('boot_id') == previous.get('boot_id') and
                isinstance(data.get('server_ms'),(int,float)) and isinstance(previous.get('server_ms'),(int,float)) and
                data['server_ms'] < previous['server_ms']):
                return
            rebooted=changed_device or bool(previous and (
                (data.get('boot_id') is not None and previous.get('boot_id') is not None and data['boot_id']!=previous['boot_id']) or
                (isinstance(data.get('uptime_ms'),(int,float)) and isinstance(previous.get('uptime_ms'),(int,float)) and data['uptime_ms']<previous['uptime_ms']) or
                (data.get('version') and previous.get('version') and data['version']!=previous['version'])))
            a.device_id=m.device_id=incoming_device
            if rebooted:
                self.generation+=1
                self.pending={'/api/status','/api/ptk','/api/parameters'}
                self.refreshing=False
                self.retry_at=0.
                self.cursor_initialized=False
                a.ptk_bridges.clear()
                a.ptk=None
                a.readbacks={}
                a.capability={}
                a.motion.observed={}
                a.motion.received=0
                if isinstance(a.transport,DeviceTransport):
                    a.transport.bind(m.url,incoming_device)
        if rebooted:
            a.servo_live.bind(incoming_device,restart=True)
        if self.mode == 'new':
            # 将精简遥测转换为旧状态的展示字段；未提供的值保持未知。
            data = copy.deepcopy(data)
            same_session = (previous.get('device_id') == data.get('device_id') and
                            type(previous.get('boot_id')) is int and previous.get('boot_id') == data.get('boot_id') and
                            previous.get('version') == data.get('version'))
            if same_session:
                for key in ('pool_sample_protocol','control_protocol'):
                    if key in previous and key not in data:
                        data[key] = previous[key]
            p = data.get('power') or {}
            currents, buses = p.get('current_a') or [], p.get('bus_v') or []
            mask = p.get('valid_mask', 0)
            p['fresh'] = bool(p.get('battery_valid') or p.get('supply_valid'))
            p['channels'] = [dict(servo=i, valid=bool(mask & (1 << i)), age_ms=0,
                                  current_a=currents[i] if i < len(currents) else None,
                                  bus_v=buses[i] if i < len(buses) else None) for i in range(5)]
            data['servo_pwm_enabled'] = (data.get('actuators') or {}).get('pwm_enabled')
            cells = p.get('cell_v') or []
            data['servo_group'] = {'power_mode': 'external_supply' if p.get('external_supply') is True else ('battery' if p.get('external_supply') is False else None),
                                   'battery_valid':p.get('battery_valid'), 'supply_valid':p.get('supply_valid'),
                                   'pack_v':p.get('pack_v'), 'cell1_v':cells[0] if len(cells)>0 else None,
                                   'cell2_v':cells[1] if len(cells)>1 else None,
                                   'protection':copy.deepcopy(data.get('protection') or {})}
            actuator = data.get('actuators') or {}
            protection = data.get('protection') or {}
            pulses = actuator.get('pulse_us') or []
            active_servo = actuator.get('active_servo')
            previous_servo = copy.deepcopy(previous.get('servo_test') or {}) if same_session else {}
            data['servo_test'] = {**previous_servo, 'direct_target_updates':True, 'all_channel_direct_target_updates':True,
                                  'enabled':actuator.get('pwm_enabled'), 'servo':active_servo,
                                  'pulse_us':pulses[active_servo] if type(active_servo) is int and 0 <= active_servo < len(pulses) else None,
                                  'protection':copy.deepcopy(protection)}
            data['status_leds'] = data.get('leds') or {}
            imu = data.get('imu') or {}
            rates = imu.get('rate_dps')
            gyro = ([math.radians(value) for value in rates] if isinstance(rates,list) and len(rates)==3 and
                    all(type(value) in (int,float) and math.isfinite(value) for value in rates) else None)
            nav = {'fresh': bool(imu.get('pose_valid')), 'age_ms': imu.get('age_ms', 999999),
                   'rpy': imu.get('rpy_deg'), 'temperature_c': imu.get('temp_c'), 'gyro_rps':gyro}
            motion = dict(data.get('motion') or {}, device_id=a.device_id,
                          boot_id=data.get('boot_id'), server_ms=data.get('server_ms'))
            for key in ('parameter_revision','parameters_saved'):
                if key in data: motion[key]=data[key]
            motion.update(body_rpy_deg=imu.get('rpy_deg'), body_rate_dps=imu.get('rate_dps'),
                          pose_valid=imu.get('pose_valid'), pose_age_ms=imu.get('age_ms',999999),
                          pwm_enabled=actuator.get('pwm_enabled'), pulse_us=pulses,servo_reason=actuator.get('reason'),
                          current_frequency_hz=motion.get('current_hz'), target_frequency_hz=motion.get('target_hz'))
            with a.lock:
                prior = a.motion.observed if a.motion.observed.get('boot_id') == motion.get('boot_id') else {}
                if (motion.get('server_ms') or 0) >= (prior.get('server_ms') or 0):
                    merged = {**prior, **motion}
                    if 'water_progress' in motion:
                        for key in ('probe_progress','yaw_probe','water','pool_trial_reason','pool_trial_stage',
                                    'target_wrench','predicted_wrench','allocation_residual','allocation_flags',
                                    'gait_parameters','roll_braking','depth_rejected'):
                            merged.pop(key,None)
                    elif 'probe_progress' in motion:
                        for key in ('water_progress','water','yaw_probe'):
                            merged.pop(key,None)
                    elif prior.get('pool_trial_id') in (5,6,7,10,11,12,13,14,15,16):
                        for key in ('probe_progress','yaw_probe','pool_trial_id','pool_trial_state','pool_trial_stage',
                                    'pool_trial_wait_remaining_ms','pool_trial_reason','water_progress','water'):
                            merged.pop(key,None)
                    if 'yaw_recovery_enabled' not in motion:
                        for key in RECOVERY_NAMES:
                            merged.pop(key,None)
                    if 'yaw_recheck_state' not in motion:
                        for key in (*RECHECK_NAMES,'yaw_recheck_enabled'):
                            merged.pop(key,None)
                    if ('parameter_revision' in motion and prior.get('parameter_revision') != motion['parameter_revision']):
                        merged.pop('config', None)
                    a.motion.observed, a.motion.received, a.motion.error = merged, now, ''
            a.servo_live.observe_summary(data.get('sweep'),data.get('boot_id'))
            online = (data.get('eyes') or {}).get('online') or []
            eyes = {'started': True, 'eyes': [{'index': i, 'online': bool(v)} for i, v in enumerate(online[:2])]}
        else:
            nav = data.get('navigation') or {}
            eyes = None
        with a.lock:
            if a.source != 'live' or m is not a.server.monitor: return
            a.board, a.board_at = data, now
            if self.mode=='new':
                self._bind_control(data)
        with m.lock:
            m.board = copy.deepcopy(data)
            m.navigation = copy.deepcopy(nav)
            m.imu = {'fresh': bool(nav.get('fresh')), 'age_ms': nav.get('age_ms', 999999),
                     'rpy': nav.get('rpy', nav.get('rpy_deg')),
                     'quaternion_wxyz': nav.get('quaternion_wxyz'),
                     'gyro_rps': nav.get('gyro_rps'), 'accel_mps2': nav.get('accel_mps2')}
            m.imu_received = now
            if eyes is not None:
                old = m.eyes or {}
                old_items = old.get('eyes', [])
                for item in eyes['eyes']:
                    previous = next((x for x in old_items if x.get('index',x.get('eye')) == item['index']), {})
                    item.update({k:v for k,v in previous.items() if k not in ('index','online')})
                m.eyes = {**old, **eyes}
            m.last_ok, m.error = now, ''
        if rebooted and self.mode=='new' and type(data.get('boot_id')) is int:
            self._schedule_refresh(data['boot_id'])

    def poll_eyes(self, now):
        a, m = self.app, self.monitor
        realtime = bool(getattr(getattr(a, 'realtime_navigation', None), 'collecting', False))
        with a.lock:
            active = realtime or (a.view_page == 'optical' and now < a.view_expires)
        if not active:
            self.eye_active = self.cursor_initialized = False
            return
        if not self.eye_active:
            self.eye_active = True
            self.next_eye_meta = self.next_eyes = 0
        if now >= self.next_eye_meta:
            self.next_eye_meta = now + 2
            eyes = self.request('/api/eyes')
            if not eyes.get('started') or not isinstance(eyes.get('eyes'), list): return
            with m.lock:
                m.eyes = eyes
                m.last_state = now
        with m.lock:
            meta = m.eyes or {}
            online = any(e.get('online') for e in meta.get('eyes', []))
            capacity = meta.get('frame_batch_max')
            binary_capacity = meta.get('binary_frame_batch_max')
            binary = type(binary_capacity) is int and binary_capacity >= 128
            limit = min(512, binary_capacity) if binary else (
                min(128, capacity) if type(capacity) is int and capacity > 0 else 64)
            cursor = m.cursor
        with a.lock:
            if not realtime and (a.view_page != 'optical' or time.monotonic() >= a.view_expires):
                self.eye_active = self.cursor_initialized = False
                return
        if not online or now < self.next_eyes: return
        # Leave headroom over 500 rows/s without a busy catch-up loop.
        self.next_eyes = time.monotonic() + (.05 if realtime else (.2 if limit >= 128 else .25))
        after = cursor if self.cursor_initialized else 0
        wire_format = '&format=binary' if binary else ''
        batch = self.request(f'/api/eyes/frames?after={after}&limit={limit if self.cursor_initialized else 1}{wire_format}')
        with m.lock:
            if m is not a.server.monitor: return
            boot, latest = batch.get('boot_id'), batch['latest_seq']
            if (m.boot_id is not None and boot != m.boot_id) or batch.get('cursor_ahead'):
                m._restart(boot)
                self.cursor_initialized = False
                self.next_eye_meta = 0
                return
            m.boot_id = boot
            if not self.cursor_initialized:
                m.cursor = latest
                self.cursor_initialized = True
                return
            if batch.get('lost', 0):
                # Consume the retained prefix and account only for overwritten rows.
                m.lost += batch['lost']
                m.cursor += batch['lost']
            avdd = float((m.eyes or {}).get('nominal_avdd_v', 2.8))
            if not math.isfinite(avdd) or not 1 <= avdd <= 5.5: raise ValueError('ADC 参考电压无效')
            for item in batch.get('frames', []):
                raw, times, counters = item['raw_ch'], item['read_us_ch'], item['counter_ch']
                if (item['eye'] not in (0, 1) or len(raw) != 4 or len(times) != 4 or len(counters) != 4 or
                    item['seq'] <= m.cursor or any(type(x) is not int or not -8388608 <= x <= 8388607 for x in raw) or
                    any(x >= y for x, y in zip(times, times[1:])) or
                    any((y-x) % 256 != 1 for x, y in zip(counters, counters[1:]))):
                    raise ValueError('光学帧校验失败')
                frame = dict(seq=item['seq'], eye=item['eye'], t_us=times[-1],
                             volts=[raw[i]*avdd/8388608 for i in (1, 0, 3, 2)], raw=raw,
                             read_us_ch=times, counter_ch=counters, boot_id=m.boot_id,
                             board_boot_id=batch.get('board_boot_id'), host_ms=int(time.time()*1000))
                m.frames.append(frame)
                m.fusion.eye_frame(frame)
                m.cursor = item['seq']; m.received += 1
                m.last_frame = m.last_frame_by_eye[item['eye']] = time.monotonic()
            if limit < 128 and m.cursor < latest:
                m.lost += latest - m.cursor
                m.cursor = latest
            if binary and m.cursor < latest:
                self.next_eyes = 0
        # The realtime worker owns the decoder while collecting. Repeating the
        # legacy fit here would block the sole board telemetry scheduler.
        if not realtime:
            m.update_codes()

    def step(self):
        now = time.monotonic()
        if self.app.source != 'live' or self.monitor is not self.app.server.monitor: return
        try:
            if self.mode != 'legacy' and now >= self.next_telemetry:
                self.next_telemetry = now + .2
                try:
                    data = self.request('/api/telemetry')
                except BoardHTTPError as exc:
                    if exc.status != 404: raise
                    self.mode = 'legacy'
                else:
                    if data.get('protocol') != 'dumbo_telemetry_v1': raise ValueError('遥测协议不匹配')
                    data = normalize_compact1(data)
                    self.mode = 'new'
                    self.accept_board(data, time.monotonic())
                    self._schedule_refresh(data.get('boot_id'))
            if self.mode == 'legacy':
                if now >= self.next_motion:
                    self.next_motion = now + .3
                    self.app.motion.accept(self.request('/api/motion'),self.monitor)
                if now >= self.next_status:
                    self.next_status = now + 1.5
                    self.accept_board(self.request('/api/status'), time.monotonic())
            if self.mode != 'probe': self.poll_eyes(time.monotonic())
        except (OSError, RuntimeError, ValueError, KeyError, TypeError, IndexError, http.client.HTTPException) as exc:
            with self.monitor.lock: self.monitor.error = str(exc)
