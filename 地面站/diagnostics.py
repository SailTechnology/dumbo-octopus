"""按需读取主板维护信息，不加入遥测轮询。"""
import time


FIELDS = ('version', 'uptime_ms', 'rssi_dbm', 'wifi_connected',
          'wifi_disconnects', 'last_wifi_disconnect_reason',
          'reset_reason', 'reset_reason_name', 'internal_heap_bytes',
          'internal_heap_min_bytes', 'psram_bytes', 'psram_free_bytes')


def read(app, *, crash=False):
    url = app.require_live()
    with app.lock:
        monitor, device = app.server.monitor, app.device_id
        boot = (app.board or {}).get('boot_id')
    data = app.transport(url, '/api/status', timeout=2)
    if data.get('device_id') != device:
        raise RuntimeError('主板诊断响应身份不匹配')
    if boot is not None and data.get('boot_id') is not None and data['boot_id'] != boot:
        raise RuntimeError('主板已重启，请等待遥测更新后重新读取诊断')
    result=dict(device_id=device, boot_id=data.get('boot_id'), read_at=time.time(),
                **{key: data.get(key) for key in FIELDS})
    if crash:
        if not boot or data.get('boot_id')!=boot:
            raise RuntimeError('尚未确认主板启动编号')
        for name,fields in (
            ('motion', ('session_id','parameter_revision','active','pwm_enabled','pulse_us','reason',
                        'servo_reason','pool_trial_state','pool_trial_reason','water','water_task_version',
                        'water_pressure_hz','water_pressure_measured_hz','water_battery_ready','depth_sensor_valid',
                        'pose_valid','imu_recording','protection_latched','protection_enabled','timing')),
            ('crash', ('available','http_stack_min_free_bytes','core','exception','pc','sp','return_pc',
                       'exc_cause','exc_vaddr','elf_sha256','stack_min_free_bytes','internal_largest_block_bytes'))):
            item=app.transport(url,'/api/'+name,timeout=2)
            if item.get('device_id')!=device or item.get('boot_id')!=boot:
                if name=='crash' and 'device_id' not in item and 'boot_id' not in item:
                    result['crash']={'available':None,'reason':'旧固件无身份字段，未关联异常记录'}
                    continue
                raise RuntimeError('主板已切换或重启，未合并诊断')
            result[name]={key:item.get(key) for key in fields}
    with app.lock:
        if (app.source != 'live' or app.device_id != device or
                app.server.monitor is not monitor or (app.board or {}).get('boot_id') != boot):
            raise RuntimeError('读取期间主板连接已切换')
    return result
