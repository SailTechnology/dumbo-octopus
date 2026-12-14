"""Read board ring buffers with identity, boot and pagination checks."""
import json
import time
from http.client import HTTPException
from urllib.parse import urlencode

def fetch(app,kind='events',after=0,end=0,limit=100):
    if kind not in ('events','samples'):raise ValueError('日志类别无效')
    if any(type(v) is not int or v<0 for v in (after,end,limit)) or not 1<=limit<=250:raise ValueError('日志游标无效')
    if app.source!='live':raise RuntimeError('请连接主板后读取板载日志')
    if kind=='samples':limit=min(limit,25)
    data=app.transport(app.server.monitor.url,'/api/movement-log?'+urlencode(dict(kind=kind,after=after,end=end,limit=limit)),timeout=10)
    if data.get('device_id')!=app.device_id or not isinstance(data.get('rows'),list):raise RuntimeError('日志设备身份或格式不匹配')
    return data

def sync_clock(app):
    current=fetch(app,limit=1)
    result=app.transport(app.server.monitor.url,'/api/movement-log/clock',dict(device_id=app.device_id,boot_id=current['boot_id'],utc_ms=round(time.time()*1000)),timeout=3)
    if result.get('accepted') is not True:raise RuntimeError('日志校时未确认')
    check=fetch(app,limit=1)
    if check['boot_id']!=current['boot_id'] or check.get('clock_synced') is not True:raise RuntimeError('主板已重启或校时未生效')
    return check

def export(app, *, checkpoint=None):
    # Pin each ring's end sequence; samples continue recording while downloading.
    header=fetch(app,limit=1);boot=header['boot_id'];frames=[]
    frames.append(dict(type='header',kind='dumbo_board_movement_log',schema=1,device_id=app.device_id,boot_id=boot,
                       storage=header['storage'],clock_synced=header['clock_synced'],utc_offset_ms=header.get('utc_offset_ms'),
                       window_s=header.get('window_s',0),sample_hz=header.get('sample_hz',1),
                       model_reference_id=header.get('model_reference_id'),model_reference_sha256=header.get('model_reference_sha256'),
                       geometry_inventory_sha256=header.get('geometry_inventory_sha256'),motion_source_sha256=header.get('motion_source_sha256'),
                       pwm_semantics=header.get('pwm_semantics'),attitude_mode=header.get('attitude_mode'),
                       sample_retention=header.get('sample_retention')))
    for kind in ('events','samples'):
        after=0;end=0
        for _ in range(400):
            for attempt in range(3):
                try:
                    page=fetch(app,kind,after,end)
                    break
                except (OSError,HTTPException,json.JSONDecodeError):
                    if attempt==2:raise
                    time.sleep(.15)
            if page['boot_id']!=boot:raise RuntimeError('导出时主板重启，请重新读取')
            if page.get('gap'):raise RuntimeError('导出期间旧日志被覆盖，请重新导出')
            if end and page['end']!=end:raise RuntimeError('日志末序号改变')
            if kind=='samples':
                first=after+1 if after else page.get('oldest_available',1)
                if not after:
                    frames[0].update(sample_first=first,sample_end=page['end'],
                                     sample_capacity_wrapped=page.get('capacity_wrapped',False))
                cursor=first+len(page['rows'])-1
                if ([r['seq'] for r in page['rows']]!=list(range(first,cursor+1))
                        or cursor!=page['next'] or cursor>page['end']
                        or bool(page['more'])!=(cursor<page['end'])):
                    raise RuntimeError('运动日志序号不连续或样本已过期，无法确认完整导出')
            if checkpoint:checkpoint(kind,after,page)
            end=page['end'];frames.extend(dict(type=kind[:-1],**row) for row in page['rows'])
            if not page['more']:break
            if page['next']<=after:raise RuntimeError('日志游标没有前进')
            after=page['next']
        else:raise RuntimeError('日志分页未完成')
    # One clock anchor for the entire export, even if someone resynchronizes mid-export.
    offset=header.get('utc_offset_ms')
    for row in frames[1:]:row['utc_ms']=row['uptime_ms']+offset if offset is not None else None
    return ('\n'.join(json.dumps(row,ensure_ascii=False,allow_nan=False) for row in frames)+'\n').encode('utf-8')
