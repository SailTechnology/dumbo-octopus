"""按需读取主板维护信息，不加入遥测轮询。"""
import time


FIELDS = ('version', 'uptime_ms', 'rssi_dbm', 'wifi_connected',
          'wifi_disconnects', 'last_wifi_disconnect_reason',
          'reset_reason', 'reset_reason_name', 'internal_heap_bytes',
          'internal_heap_min_bytes', 'psram_bytes', 'psram_free_bytes')


def read(app):
    url = app.require_live()
    with app.lock:
        monitor, device = app.server.monitor, app.device_id
        boot = (app.board or {}).get('boot_id')
    data = app.transport(url, '/api/status', timeout=2)
    if data.get('device_id') != device:
        raise RuntimeError('主板诊断响应身份不匹配')
    if boot is not None and data.get('boot_id') is not None and data['boot_id'] != boot:
        raise RuntimeError('主板已重启，请等待遥测更新后重新读取诊断')
    with app.lock:
        if (app.source != 'live' or app.device_id != device or
                app.server.monitor is not monitor or (app.board or {}).get('boot_id') != boot):
            raise RuntimeError('读取期间主板连接已切换')
    return dict(device_id=device, boot_id=data.get('boot_id'), read_at=time.time(),
                **{key: data.get(key) for key in FIELDS})
