"""Read board ring buffers with identity, boot and pagination checks."""
import json
import re
import tempfile
import time
from http.client import HTTPException
from pathlib import Path
from urllib.parse import urlencode
from movement_wire import PAGE_SIZE, decode_page

def fetch(app,kind='events',after=0,end=0,limit=100,*,binary=False):
    if kind not in ('events','samples'):raise ValueError('日志类别无效')
    if any(type(v) is not int or v<0 for v in (after,end,limit)) or not 1<=limit<=250:raise ValueError('日志游标无效')
    if app.source!='live':raise RuntimeError('请连接主板后读取板载日志')
    if kind=='samples':limit=min(limit,PAGE_SIZE if binary else 25)
    query=dict(kind=kind,after=after,end=end,limit=limit)
    if binary:query['format']='DML1'
    data=app.transport(app.server.monitor.url,'/api/movement-log?'+urlencode(query),timeout=10)
    if data.get('device_id')!=app.device_id or not isinstance(data.get('rows'),list):raise RuntimeError('日志设备身份或格式不匹配')
    if binary and '_wire' not in data:raise RuntimeError('主板未返回已校验的运动日志二进制页')
    return data

def sync_clock(app):
    current=fetch(app,limit=1)
    result=app.transport(app.server.monitor.url,'/api/movement-log/clock',dict(device_id=app.device_id,boot_id=current['boot_id'],utc_ms=round(time.time()*1000)),timeout=3)
    if result.get('accepted') is not True:raise RuntimeError('日志校时未确认')
    check=fetch(app,limit=1)
    if check['boot_id']!=current['boot_id'] or check.get('clock_synced') is not True:raise RuntimeError('主板已重启或校时未生效')
    return check

def _cached(path,device,boot,first,end):
    # A later export can extend, never shrink, the pinned range of a page.
    try:
        with path.open('rb') as f:
            identity=f.readline(160).decode('ascii').rstrip('\n')
            page=decode_page(f.read(65537),identity)
    except (OSError,ValueError,RuntimeError):
        return None
    if (page['device_id']!=device or page['boot_id']!=boot or page['end']>end or
            not page['rows'] or page['rows'][0]['seq']!=first):
        return None
    page.update(end=end,more=page['next']<end)
    return page

def _save(path,wire):
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent,delete=False) as f:
        temp=Path(f.name)
        f.write(wire)
    try:
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)

def export(app, *, checkpoint=None, cache_dir=None, progress=None):
    # Pin each ring's end sequence; samples continue recording while downloading.
    header=fetch(app,limit=1);boot=header['boot_id'];frames=[]
    device=header['device_id']
    fast=header.get('sample_format')=='DML1' and getattr(app.transport,'movement_binary',False)
    if fast:
        start,stop=header.get('sample_first'),header.get('sample_end')
        if (not re.fullmatch('[A-Za-z0-9_-]{1,12}',device) or type(boot)!=int or not 0<boot<=0xffffffff or
                type(stop)!=int or stop<0 or type(start)!=int or start!=max(1,stop-7999)):
            raise RuntimeError('运动日志快照范围异常')
        if cache_dir:cache_dir=Path(cache_dir)/f'{device}-{boot}'
    reused=0
    frames.append(dict(type='header',kind='dumbo_board_movement_log',schema=1,device_id=app.device_id,boot_id=boot,
                       storage=header['storage'],clock_synced=header['clock_synced'],utc_offset_ms=header.get('utc_offset_ms'),
                       window_s=header.get('window_s',0),sample_hz=header.get('sample_hz',1),
                       model_reference_id=header.get('model_reference_id'),model_reference_sha256=header.get('model_reference_sha256'),
                       yaw_controller_id=header.get('yaw_controller_id'),yaw_model_id=header.get('yaw_model_id'),
                       water_protocol=header.get('water_protocol'),water_clearance_sha256=header.get('water_clearance_sha256'),
                       water_lift_prior=header.get('water_lift_prior'),
                       geometry_inventory_sha256=header.get('geometry_inventory_sha256'),motion_source_sha256=header.get('motion_source_sha256'),
                       pwm_semantics=header.get('pwm_semantics'),attitude_mode=header.get('attitude_mode'),
                       sample_retention=header.get('sample_retention')))
    if header.get('accel_source'):
        frames[0]['accel_source']=header['accel_source']
    frames[0]['sample_transfer']='DML1' if fast else 'json'
    for kind in ('events','samples'):
        binary=fast and kind=='samples'
        after=0
        end=(stop if binary else header['end'] if kind=='events' else 0)
        if kind=='samples' and header.get('sample_end')==0:
            frames[0].update(sample_first=1,sample_end=0,sample_capacity_wrapped=False)
            if progress:progress(0,0,0,True)
            continue
        for _ in range(400):
            if app.source!='live' or app.device_id!=device:raise RuntimeError('导出时设备已切换')
            page=path=None
            if binary and cache_dir:
                first=after+1 if after else start
                path=cache_dir/f'{first}.dml1'
                page=_cached(path,device,boot,first,end)
            cached=page is not None
            if not cached:
                for attempt in range(3):
                    try:
                        page=fetch(app,kind,after,end,binary=binary)
                        break
                    except (OSError,HTTPException,json.JSONDecodeError):
                        if attempt==2:raise
                        time.sleep(.15)
            if page['device_id']!=device or page['boot_id']!=boot:raise RuntimeError('导出时设备已切换或主板重启，请重新读取')
            if page.get('gap'):raise RuntimeError('导出期间旧日志被覆盖，请重新导出')
            if end and page['end']!=end:raise RuntimeError('日志末序号改变')
            if kind=='samples':
                first=after+1 if after else (start if binary else page.get('oldest_available',1))
                if not after:
                    frames[0].update(sample_first=first,sample_end=page['end'],
                                     sample_capacity_wrapped=first>1 if binary else page.get('capacity_wrapped',False))
                cursor=first+len(page['rows'])-1
                if ([r['seq'] for r in page['rows']]!=list(range(first,cursor+1))
                        or cursor!=page['next'] or cursor>page['end']
                        or bool(page['more'])!=(cursor<page['end'])):
                    raise RuntimeError('运动日志序号不连续或样本已过期，无法确认完整导出')
                if binary:
                    wire=page.pop('_wire')
                    if cached:reused+=len(page['rows'])
                    elif path:_save(path,wire)
                if progress:progress(cursor-frames[0]['sample_first']+1,page['end']-frames[0]['sample_first']+1,reused,fast)
            if checkpoint:checkpoint(kind,after,page)
            end=page['end'];frames.extend(dict(type=kind[:-1],**row) for row in page['rows'])
            if not page['more']:break
            if page['next']<=after:raise RuntimeError('日志游标没有前进')
            after=page['next']
        else:raise RuntimeError('日志分页未完成')
    if fast:
        final=fetch(app,limit=1)
        if (final['device_id']!=device or final['boot_id']!=boot or
                final.get('sample_end')!=stop or final.get('sample_first')!=start):
            raise RuntimeError('设备、开机号或运动日志范围已变化，已保留分页，请停机后重新导出')
    # One clock anchor for the entire export, even if someone resynchronizes mid-export.
    offset=header.get('utc_offset_ms')
    for row in frames[1:]:row['utc_ms']=row['uptime_ms']+offset if offset is not None else None
    return ('\n'.join(json.dumps(row,ensure_ascii=False,allow_nan=False,separators=(',',':')) for row in frames)+'\n').encode('utf-8')
