"""Manual optical recording; reuse the live monitor and stream files to disk."""
from collections import deque
import copy
import csv
import json
import threading
import time

from bench_handheld_position import ShortControlClient, log_viewer, utc_now
from bench_led_codes import diagnostics, preflight, await_output, write_json, CaptureCancelled
from optical_codes import QUADRANT_CHANNELS, decode

LEASE_MS = 120000
REFRESH_S = 30.0


def run(args):
    monitor = args.monitor
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = ShortControlClient(args.url)
    stop = args.cancel_event
    started = time.monotonic()
    callback = args.progress_callback
    logger_stop = threading.Event()
    logger = None
    stats = {'records': 0, 'request_errors': 0, 'valid_position_records': 0, 'position_reasons': {}}
    summary = {'started_utc': utc_now(), 'device_id': args.device_id, 'url': args.url,
               'mode': 'both', 'stop_mode': 'manual', 'requested_seconds': None,
               'motion_plan': args.motion_plan, 'motion_plan_is_ground_truth': False,
               'raw_capture_source': 'existing_viewer_monitor', 'rows': 0,
               'complete': False, 'cancelled': False, 'led_touched': False,
               'restore_verified': False, 'brightness_changes': [], 'viewer_log': stats,
               'evidence_limit': '未标定方向和几何，仅保存原始数据；间断明确记录，不补造采样。'}
    touched, failure, owned = False, None, None
    tail = deque(maxlen=4096)
    gaps, cursor, last_boot, last_stamp = 0, 0, None, None
    try:
        if stop.is_set():
            raise CaptureCancelled()
        callback('preflight', {})
        before = diagnostics(client, output, 'before')
        summary['before'] = before
        preflight(before, args.device_id)
        if before['status'].get('version') != '0.6.7-n8r8':
            raise RuntimeError('手动录制及0～255调光需要主板0.6.7-n8r8固件')
        avdd = before['eyes'].get('nominal_avdd_v', 2.8)
        with monitor.lock:
            cursor = monitor.cursor
            initial_lost = monitor.lost
        if stop.is_set():
            raise CaptureCancelled()
        peak = args.get_peak()
        touched = summary['led_touched'] = True
        command = client.request('/api/led-test', {'mode': 'both', 'profile': 'fast',
                                  'peak': peak, 'lease_ms': LEASE_MS})
        owned = command['command_id']
        applied = await_output(client, command, args.device_id, cancel_event=stop)
        summary.update(peak=peak, initial_command=applied, profile='fast', frequencies_hz=[8,13])
        callback('applied', {'applied_monotonic': time.monotonic(), 'command': applied})
        logger = threading.Thread(target=log_viewer,
            args=(monitor, output, args.device_id, logger_stop, started, stats), daemon=True)
        logger.start()
        last_refresh = last_flush = time.monotonic()
        with (output/'01_both.csv').open('x', encoding='utf-8-sig', newline='') as csv_file, \
                (output/'01_both.jsonl').open('x', encoding='utf-8') as raw_file, \
                (output/'events.jsonl').open('x', encoding='utf-8') as events:
            writer = csv.writer(csv_file)
            writer.writerow(['boot_id','seq','eye']+[f'read_us_ch{i}' for i in range(4)]+
                            [f'counter_ch{i}' for i in range(4)]+[f'raw_ch{i}' for i in range(4)]+
                            [f'voltage_{q}_V' for q in 'ABCD'])

            def event(kind, data):
                events.write(json.dumps({'type':kind,'host_utc':utc_now(),'data':data},ensure_ascii=False)+'\n')

            event('led_applied', applied)
            while not stop.is_set():
                now = time.monotonic()
                with monitor.lock:
                    if (monitor.generation != args.monitor_generation or monitor.url != args.url or
                            (monitor.board or {}).get('device_id') != args.device_id):
                        raise RuntimeError('采集连接或设备身份已改变，已保留本轮数据')
                    batch = [copy.deepcopy(f) for f in monitor.frames if f['seq'] > cursor][:2048]
                    lost = monitor.lost
                    led = copy.deepcopy(monitor.led or {})
                with monitor.fusion.lock:
                    if not monitor.fusion.record_file or str(monitor.fusion.record_path) != args.joint_record_path:
                        raise RuntimeError('本轮联合记录已被结束，正在关闭光学记录并恢复灯光')
                if led.get('server_time_us',0) > applied.get('server_time_us',0):
                    if led.get('device_id') != args.device_id or not led.get('active') or led.get('command_id') != owned:
                        raise RuntimeError('测试灯已退出或被其他命令替换，已保存本轮数据')
                if lost != initial_lost:
                    event('transport_lost', {'before':initial_lost,'after':lost})
                    initial_lost = lost
                for frame in batch:
                    if frame['seq'] != cursor+1:
                        gaps += 1
                        event('sequence_gap', {'after':cursor,'next':frame['seq']})
                        tail.clear()
                    cursor = frame['seq']
                    if frame['eye'] != 0:
                        continue
                    if frame['read_us_ch'][0] < applied['phase_start_us']:
                        continue
                    if last_boot is not None and (frame['boot_id'] != last_boot or frame['read_us_ch'][0] <= last_stamp):
                        gaps += 1
                        event('clock_discontinuity', {'boot_before':last_boot,'boot_after':frame['boot_id']})
                        tail.clear()
                    last_boot, last_stamp = frame['boot_id'], frame['read_us_ch'][-1]
                    raw = frame['raw']
                    raw_file.write(json.dumps(frame,ensure_ascii=False,separators=(',',':'))+'\n')
                    writer.writerow([frame['boot_id'],frame['seq'],frame['eye'],*frame['read_us_ch'],
                                     *frame['counter_ch'],*raw,*[raw[ch]*avdd/8388608 for ch in QUADRANT_CHANNELS]])
                    summary['rows'] += 1
                    tail.append(frame)
                requested = args.get_peak()
                if requested != peak or now-last_refresh >= REFRESH_S:
                    current = client.request('/api/led-test')
                    if current.get('device_id') != args.device_id or current.get('command_id') != owned or not current.get('active'):
                        raise RuntimeError('灯光控制权已改变，未覆盖新的灯光命令')
                    command = client.request('/api/led-test', {'mode':'both','profile':'fast',
                        'peak':requested,'lease_ms':LEASE_MS,'renew_command_id':owned})
                    owned = command['command_id']
                    applied = await_output(client,command,args.device_id,cancel_event=stop)
                    if requested != peak:
                        summary['brightness_changes'].append({'elapsed_s':now-started,'peak':requested,
                                                               'command_id':owned})
                        tail.clear()
                    peak = requested
                    summary['peak'] = peak
                    event('led_refresh',applied)
                    callback('brightness',{'command':applied})
                    last_refresh = time.monotonic()
                if now-last_flush >= .5:
                    for handle in (csv_file, raw_file, events):
                        handle.flush()
                    last_flush = now
                stop.wait(.04)
        summary['cancelled'] = True
        summary['capture_complete'] = True
    except CaptureCancelled:
        summary['cancelled'] = True
    except BaseException as error:
        failure = error
        summary['error'] = str(error) or type(error).__name__
    finally:
        if touched:
            try:
                callback('restoring', {})
                state = client.request('/api/led-test')
                if state.get('device_id') != args.device_id:
                    raise RuntimeError('设备身份变化，未发送恢复命令')
                if owned is not None and state.get('active') and state.get('command_id') != owned:
                    raise RuntimeError('灯光命令已被替换，未覆盖新命令')
                command = client.request('/api/led-test', {'mode':'restore'})
                summary['restore'] = await_output(client,command,args.device_id,restore=True)
                summary['restore_verified'] = True
                callback('restored', {'restore_verified':True})
            except BaseException as error:
                failure = failure or error
                summary['restore_error'] = str(error)
        logger_stop.set()
        if logger:
            logger.join(4)
            if logger.is_alive():
                summary['viewer_log_error'] = '记录线程未正常关闭'
        summary.update(finished_utc=utc_now(), elapsed_seconds=time.monotonic()-started,
                       sequence_gap_events=gaps, complete=bool(summary.get('capture_complete') and not failure
                                                              and summary['restore_verified']))
        summary['last_decode'] = decode(tail,eye=0,window_s=.75,frequencies=(8,13)) if tail else None
        summary['after'] = diagnostics(client,output,'after')
        write_json(output/'summary.json',summary)
        client.close()
    return 1 if failure else 0
