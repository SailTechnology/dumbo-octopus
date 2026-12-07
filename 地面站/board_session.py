"""主板唯一后台遥测调度；不启动 viewer 或 fusion 的网络线程。"""
import copy
import http.client
import math
import time
import threading

from device_transport import BoardHTTPError, DeviceTransport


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
    return result


class BoardSession:
    def __init__(self, app, monitor):
        self.app, self.monitor = app, monitor
        self.mode = 'probe'
        self.next_telemetry = self.next_motion = self.next_status = 0.0
        self.next_eyes = self.next_eye_meta = 0.0
        self.eye_active = False
        self.cursor_initialized = False
        self.initialized = False

    def initialize(self, boot):
        """连接后各读取一次；失败不重复拉取，也不虚构设备参数。"""
        a, m = self.app, self.monitor
        try:
            data = self.request('/api/parameters')
            with a.lock:
                if (a.source == 'live' and m is a.server.monitor and (a.board or {}).get('boot_id') == boot and
                    data.get('device_id') == a.device_id and data.get('boot_id') == boot):
                    a.motion.accept(data,m)
        except (OSError,RuntimeError,ValueError,KeyError,TypeError,http.client.HTTPException):
            pass

    def refresh_after_restart(self, boot):
        """重启时仅一轮重取；两次 hello 与当前缓存共同约束回包归属。"""
        a, m = self.app, self.monitor
        try:
            first=self.request('/api/hello')
            status=self.request('/api/status')
            capability=self.request('/api/ptk')
            params=self.request('/api/parameters')
            last=self.request('/api/hello')
            if any(h.get('device_id')!=a.device_id or h.get('boot_id')!=boot for h in (first,last)):
                return
            if (status.get('device_id')!=a.device_id or status.get('version')!=last.get('version') or
                capability.get('device_id')!=a.device_id or params.get('device_id')!=a.device_id or params.get('boot_id')!=boot):
                return
            with a.lock:
                if a.source!='live' or m is not a.server.monitor or (a.board or {}).get('boot_id')!=boot:
                    return
                for key in ('pool_sample_protocol','control_protocol'):
                    if key in status: a.board[key]=status[key]
                for key in ('profile_storage_supported','endstop_probe_supported','direct_target_updates','all_channel_direct_target_updates'):
                    if key in (status.get('servo_test') or {}):
                        a.board.setdefault('servo_test',{})[key]=status['servo_test'][key]
                a.capability=copy.deepcopy(capability)
                a.motion.accept(params,m)
        except (OSError,RuntimeError,ValueError,KeyError,TypeError,http.client.HTTPException):
            pass

    def request(self, path):
        transport=self.app.transport
        if isinstance(transport, DeviceTransport):
            return transport(self.monitor.url, path, timeout=1, priority=False)
        return transport(self.monitor.url, path, timeout=1)

    def accept_board(self, data, now):
        a, m = self.app, self.monitor
        if data.get('device_id') != a.device_id:
            raise ValueError('主板身份不匹配')
        if a.source != 'live' or m is not a.server.monitor:
            return
        with a.lock:
            previous = copy.deepcopy(a.board or {})
            if (data.get('boot_id') is not None and data.get('boot_id') == previous.get('boot_id') and
                isinstance(data.get('server_ms'),(int,float)) and isinstance(previous.get('server_ms'),(int,float)) and
                data['server_ms'] < previous['server_ms']):
                return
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
                          pwm_enabled=actuator.get('pwm_enabled'), pulse_us=pulses,
                          current_frequency_hz=motion.get('current_hz'), target_frequency_hz=motion.get('target_hz'))
            with a.lock:
                prior = a.motion.observed if a.motion.observed.get('boot_id') == motion.get('boot_id') else {}
                if (motion.get('server_ms') or 0) >= (prior.get('server_ms') or 0):
                    merged = {**prior, **motion}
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
            previous = a.board or {}
            rebooted=bool(previous and ((data.get('boot_id') is not None and previous.get('boot_id') is not None and data['boot_id'] != previous['boot_id']) or
                             (isinstance(data.get('uptime_ms'),(int,float)) and isinstance(previous.get('uptime_ms'),(int,float)) and data['uptime_ms'] < previous['uptime_ms']) or
                             (data.get('version') and previous.get('version') and data['version'] != previous['version'])))
            if rebooted:
                for bridge in a.ptk_bridges.values(): bridge.invalidate()
                a.readbacks = {}
                a.capability = {}
            a.board, a.board_at = data, now
            transport = a.transport
            if self.mode == 'new' and getattr(transport, 'command_client', None):
                transport.command_client.set_fast_state(data)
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
            threading.Thread(target=self.refresh_after_restart,args=(data['boot_id'],),daemon=True,name='board-reboot-refresh').start()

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
                    if not self.initialized:
                        self.initialized=True
                        threading.Thread(target=self.initialize,args=(data.get('boot_id'),),daemon=True,name='board-initial-parameters').start()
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
