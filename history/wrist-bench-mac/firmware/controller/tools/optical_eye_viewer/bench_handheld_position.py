"""有时限的手持双灯几何试验：两灯同时闪烁，固定 peak=32，默认采集 75 秒。

显式运行才操作实物。逐通道原始数据和读完时间由既有 bench 采集器保存；
本机位置结果仅为未标定模型估算。动作计划不是实测位置、角度或精度真值。
"""
import argparse
import copy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit

from bench_led_codes import (
    Client, ERROR_COUNTERS, QUADRANT_CHANNELS, await_output, capture_stage,
    diagnostics, preflight, write_json,
    CaptureCancelled, check_cancel,
)

PEAK = 32
MODE = "both"
MAX_SECONDS = 100.0


class ShortControlClient:
    """Release every board control/diagnostic connection, without POST retries."""
    def __init__(self, url):
        self.client = Client(url)

    def request(self, path, payload=None, text=False):
        try:
            return self.client.request(path, payload, text)
        finally:
            self.client.close()

    def close(self):
        self.client.close()


class MonitorCaptureClient(ShortControlClient):
    """Reuse the viewer's complete raw sweeps during a UI-owned trial.

    No board HTTP connection is opened for the capture loop. Startup and
    restoration retain direct short GET confirmation and one-shot POSTs.
    """
    def __init__(self, url, monitor, device_id, generation, joint_path):
        super().__init__(url)
        self.url = url
        self.monitor, self.device_id = monitor, device_id
        self.generation, self.joint_path = generation, str(joint_path)
        self.capturing = False
        self.confirmed_led = None
        self.confirmed_led_at = 0.0
        with monitor.lock:
            self.initial_lost = monitor.lost
        with monitor.fusion.lock:
            diagnostics = monitor.fusion.stream.get('diagnostics', {})
            self.initial_imu_errors = {key: diagnostics.get(key, 0) for key in ('lost', 'gaps', 'resets')}

    def _check_joint(self):
        fusion = self.monitor.fusion
        with fusion.lock:
            if not fusion.record_file or str(fusion.record_path) != self.joint_path:
                raise RuntimeError("本轮联合记录已停止或被替换，正在结束测试并恢复灯效")
            diagnostics = fusion.stream.get('diagnostics', {})
            if any(diagnostics.get(key, 0) != value for key, value in self.initial_imu_errors.items()):
                raise RuntimeError("本轮IMU发生丢样或时基重置，正在结束测试并恢复灯效")
            if not fusion.last_received or time.monotonic()-fusion.last_received > 2.5:
                raise RuntimeError("本轮完整IMU数据流已过期，正在结束测试并恢复灯效")

    def request(self, path, payload=None, text=False):
        parsed = urlsplit(path)
        frames_request = payload is None and parsed.path == '/api/eyes/frames'
        led_request = payload is None and path == '/api/led-test' and self.capturing
        if not frames_request and not led_request:
            return super().request(path, payload, text)
        self._check_joint()
        now = time.monotonic()
        with self.monitor.lock:
            monitor = self.monitor
            if (monitor.generation != self.generation or monitor.url != self.url
                    or (monitor.board or {}).get('device_id', '').lower() != self.device_id):
                raise RuntimeError("本机采集连接或主板身份已改变")
            if not monitor.last_ok or now - monitor.last_ok > 2.5:
                raise RuntimeError("本机原始采集数据已过期")
            if monitor.lost != self.initial_lost:
                raise RuntimeError("本机原始采集发现丢帧，本轮不能作为连续记录")
            if led_request:
                led = monitor.led or {}
                confirmed = self.confirmed_led or {}
                if (led.get('server_time_us', 0) < confirmed.get('server_time_us', 0)
                        and now-self.confirmed_led_at <= 1.5):
                    # Direct startup acknowledgement can be slightly newer
                    # than the auxiliary worker's current board-time anchor.
                    return copy.deepcopy(confirmed)
                board_now = monitor.board_time_anchor + max(0, now-monitor.board_time_received)
                stamp = led.get('server_time_us', 0) / 1e6
                if stamp <= 0 or not -.05 <= board_now-stamp <= 1.5:
                    raise RuntimeError("测试灯状态已过期，不能确认编码命令仍有效")
                return copy.deepcopy(led)
            query = parse_qs(parsed.query)
            after = int(query.get('after', [monitor.cursor])[0])
            limit = min(2048, max(1, int(query.get('limit', [64])[0])))
            selected = []
            for item in reversed(monitor.frames):
                if item['seq'] <= after:
                    break
                selected.append(item)
            selected.reverse()
            selected = selected[:limit]
            raw = [{**copy.deepcopy(item), 'raw_ch': list(item['raw'])} for item in selected]
            return {'boot_id': monitor.boot_id, 'board_boot_id': (monitor.eyes or {}).get('board_boot_id'),
                    'latest_seq': monitor.cursor, 'cursor_ahead': after > monitor.cursor,
                    'lost': max(0, raw[0]['seq']-after-1) if raw else 0, 'frames': raw}


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def log_viewer(url, output, device_id, stop, started, stats):
    """Log estimates only; UI trials read the same in-process monitor."""
    client = None
    cursor = generation = 0
    try:
        monitor = url if hasattr(url, 'snapshot') else None
        client = None if monitor is not None else Client(url)
        with (output / "viewer_position.jsonl").open("x", encoding="utf-8") as stream:
            while not stop.is_set():
                begin = time.monotonic()
                record = {"host_utc": utc_now(), "elapsed_seconds": begin - started}
                try:
                    if monitor is not None:
                        # No old raw history is needed for the estimate log.
                        with monitor.lock:
                            cursor, generation = monitor.cursor, monitor.generation
                        live = monitor.snapshot(cursor, generation)
                    else:
                        live = client.request(f"/api/live?after={cursor}&generation={generation}")
                    generation = live["generation"]
                    cursor = live["cursor"]
                    board = live.get("board") or {}
                    if board.get("device_id") not in (None, device_id):
                        raise RuntimeError("本机监视器连接的设备与本次实板不一致")
                    record.update(
                        generation=generation, cursor=cursor,
                        connection={key: live.get(key) for key in (
                            "app_id", "url", "connected", "connection_state", "error", "age_ms",
                            "state_age_ms", "frame_age_ms", "received", "lost", "restarts",
                            "transport_errors", "consecutive_errors", "last_request_ms")},
                        board={key: board.get(key) for key in (
                            "device_id", "version", "uptime_ms", "reset_reason", "reset_reason_name",
                            "rssi_dbm", "wifi_disconnects", "last_wifi_disconnect_reason")},
                        codes=live.get("codes"), position_estimate=live.get("position_estimate"),
                        tracking=live.get('tracking'), imu=live.get('imu'), led=live.get('led'),
                        position_geometry=live.get("position_geometry"),
                    )
                    stats["records"] += 1
                    position = live.get("position_estimate") or {}
                    reason = str(position.get("reason", "missing"))
                    stats["position_reasons"][reason] = stats["position_reasons"].get(reason, 0) + 1
                    if position.get("valid"):
                        stats["valid_position_records"] += 1
                except Exception as error:
                    record["request_error"] = str(error) or type(error).__name__
                    stats["request_errors"] += 1
                record["request_ms"] = (time.monotonic() - begin) * 1000
                stream.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
                stream.flush()
                stop.wait(max(0, .1 - (time.monotonic() - begin)))
    except BaseException as error:
        stats["fatal_error"] = str(error) or type(error).__name__
    finally:
        if client:
            client.close()


def diagnostic_changes(before, after):
    before_eyes, after_eyes = before.get("eyes", {}), after.get("eyes", {})
    first = (before_eyes.get("eyes") or [{}])[0]
    last = (after_eyes.get("eyes") or [{}])[0]
    same_boot = before_eyes.get("boot_id") is not None and before_eyes.get("boot_id") == after_eyes.get("boot_id")
    before_status, after_status = before.get("status", {}), after.get("status", {})
    wifi_before, wifi_after = before_status.get("wifi_disconnects"), after_status.get("wifi_disconnects")
    return {
        "same_boot": same_boot, "boot_id_before": before_eyes.get("boot_id"),
        "boot_id_after": after_eyes.get("boot_id"),
        "eye_error_counters_before": {key: first.get(key) for key in ERROR_COUNTERS},
        "eye_error_counters_after": {key: last.get(key) for key in ERROR_COUNTERS},
        "eye_error_deltas": {key: last[key] - first[key] if same_boot and isinstance(first.get(key), (int, float))
                             and isinstance(last.get(key), (int, float)) else None for key in ERROR_COUNTERS},
        "wifi_disconnects_before": wifi_before, "wifi_disconnects_after": wifi_after,
        "wifi_disconnect_delta": wifi_after - wifi_before if same_boot and isinstance(wifi_before, int)
                                 and isinstance(wifi_after, int) else None,
        "uptime_ms_before": before_status.get("uptime_ms"), "uptime_ms_after": after_status.get("uptime_ms"),
        "reset_reason_after": after_status.get("reset_reason_name"),
    }


def run(args):
    if not math.isfinite(args.seconds) or not 4 <= args.seconds <= MAX_SECONDS:
        raise ValueError("采集时长必须为4～100秒")
    if len(args.device_id) != 12 or any(c not in "0123456789abcdef" for c in args.device_id):
        raise ValueError("设备ID无效")
    cancel_event = getattr(args, "cancel_event", None)
    callback = getattr(args, "progress_callback", None)

    def progress(stage, details=None):
        if callback is not None:
            try:
                callback(stage, details or {})
            except BaseException:
                pass  # UI progress must never interrupt hardware restoration.

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    monitor = getattr(args, 'monitor', None)
    if monitor is None:
        client = ShortControlClient(args.url)
    else:
        client = MonitorCaptureClient(args.url, monitor, args.device_id,
                                      args.monitor_generation, args.joint_record_path)
    started = time.monotonic()
    logger_stop = threading.Event()
    logger = None
    logger_stats = {"records": 0, "request_errors": 0, "valid_position_records": 0, "position_reasons": {}}
    summary = {
        "started_utc": utc_now(), "url": args.url, "viewer_url": args.viewer_url,
        "device_id": args.device_id, "mode": MODE, "peak": PEAK, "requested_seconds": args.seconds,
        "motion_plan": args.motion_plan, "motion_plan_is_ground_truth": False,
        "evidence_limit": "手持动作没有同步位置或角度真值；位置为名义空气/等距双灯模型估算，不代表实测精度。",
        "timestamp_meaning": "per-channel host I2C completion, not simultaneous exposure",
        "quadrant_channel_abcd": list(QUADRANT_CHANNELS), "complete": False,
        "capture_complete": False, "restore_verified": False, "viewer_log": logger_stats,
        "cancelled": False, "led_touched": False,
        "raw_capture_source": "existing_viewer_monitor" if monitor is not None else "direct_board_cli",
    }
    touched, failure = False, None
    owned_command_id = None
    before = {}
    try:
        write_json(output / "summary.json", summary)
        check_cancel(cancel_event)
        progress("preflight")
        before = diagnostics(client, output, "before")
        summary["before"] = before
        preflight(before, args.device_id)
        check_cancel(cancel_event)
        boot_id = before["eyes"]["boot_id"]
        avdd = float(before["eyes"].get("nominal_avdd_v", 2.8))
        if not math.isfinite(avdd) or not 1 <= avdd <= 5.5:
            raise RuntimeError("ADC 名义参考电压异常")
        info = client.request("/api/eyes/frames?limit=1")
        if info["boot_id"] != boot_id:
            raise RuntimeError("启动前主板发生重启")
        cursor = info["latest_seq"]
        check_cancel(cancel_event)
        logger = threading.Thread(target=log_viewer,
                                  args=(monitor if monitor is not None else args.viewer_url,
                                        output, args.device_id, logger_stop, started, logger_stats),
                                  name="handheld-viewer-log", daemon=True)
        logger.start()
        check_cancel(cancel_event)
        touched = True  # A POST may apply even if its response is lost.
        summary["led_touched"] = True
        payload = {"mode": MODE, "peak": PEAK, "lease_ms": math.ceil((args.seconds + 12) * 1000)}
        if before['status'].get('version') in ('0.6.4-n8r8', '0.6.5-n8r8', '0.6.6-n8r8', '0.6.7-n8r8'):
            payload['profile'] = 'fast'
        command = client.request("/api/led-test", payload)
        owned_command_id = command["command_id"]
        applied = await_output(client, command, args.device_id, cancel_event=cancel_event)
        if payload.get('profile') == 'fast' and applied.get('profile') != 'fast':
            raise RuntimeError('主板未确认快速编码档位')
        summary['profile'] = applied.get('profile','slow')
        summary['frequencies_hz'] = [led.get('frequency_hz') for led in applied.get('leds',[])]
        progress("applied", {"applied_monotonic": time.monotonic(), "command": applied})
        if monitor is not None:
            # Startup confirmation is direct; subsequent checks use the
            # auxiliary worker's regularly refreshed LED metadata.
            client.confirmed_led = copy.deepcopy(applied)
            client.confirmed_led_at = time.monotonic()
            client.capturing = True
        print(f"手持采集开始：both / peak={PEAK} / {args.seconds:g} 秒；动作计划不作为位置真值。", flush=True)
        summary["stage"] = capture_stage(client, output, 1, MODE, applied, boot_id, cursor,
                                         args.seconds, avdd, args.device_id, cancel_event=cancel_event)
        summary["capture_complete"] = bool(summary["stage"]["complete"])
    except CaptureCancelled:
        summary["cancelled"] = True
    except BaseException as error:
        failure = error
        summary["error"] = str(error) or type(error).__name__
    finally:
        if monitor is not None:
            client.capturing = False
        if touched:
            try:
                progress("restoring")
                identity = client.request("/api/led-test")
                if identity.get("device_id") != args.device_id:
                    raise RuntimeError("设备身份变化，未发送恢复命令")
                if (owned_command_id is not None and identity.get("active")
                        and identity.get("command_id") != owned_command_id):
                    raise RuntimeError("灯光命令已被其他测试替换，未覆盖新命令；请检查主板测试状态")
                command = client.request("/api/led-test", {"mode": "restore"})
                await_output(client, command, args.device_id, restore=True)
                restored = client.request("/api/led-test")
                if (restored.get("device_id") != args.device_id or restored.get("active")
                        or restored.get("mode") != "restore" or restored.get("command_id") != command["command_id"]
                        or restored.get("output_command_id") != command["command_id"]):
                    raise RuntimeError("恢复命令后的 GET 验证未通过")
                summary["restore"] = restored
                summary["restore_verified"] = True
                progress("restored", {"restore_verified": True})
            except BaseException as error:
                summary["restore_error"] = str(error) or type(error).__name__
                failure = failure or error
        logger_stop.set()
        if logger:
            logger.join(timeout=4)
            if logger.is_alive():
                logger_stats["fatal_error"] = "本机结果记录线程未在 HTTP 超时内退出"
        summary["after"] = diagnostics(client, output, "after")
        summary["diagnostic_changes"] = diagnostic_changes(before, summary["after"])
        changes = summary["diagnostic_changes"]
        if summary["capture_complete"] and (not changes["same_boot"] or
                any(value is not None and value != 0 for value in changes["eye_error_deltas"].values())):
            summary["diagnostic_error"] = "本轮发生重启或眼板错误计数变化，请检查原始记录"
            failure = failure or RuntimeError(summary["diagnostic_error"])
        if logger_stats.get("fatal_error") or (logger is not None and not logger_stats["records"] and not summary["cancelled"]):
            summary["viewer_log_error"] = logger_stats.get("fatal_error", "本机监视器未返回任何结果记录")
            failure = failure or RuntimeError(summary["viewer_log_error"])
        summary["complete"] = bool(summary["capture_complete"] and summary["restore_verified"] and not failure)
        summary["finished_utc"] = utc_now()
        summary["elapsed_seconds"] = time.monotonic() - started
        write_json(output / "summary.json", summary)
        client.close()
    print(json.dumps({"output": str(output), "complete": summary["complete"],
                      "capture_complete": summary["capture_complete"], "restore_verified": summary["restore_verified"],
                      "viewer_records": logger_stats["records"], "error": summary.get("error"),
                      "restore_error": summary.get("restore_error"), "diagnostic_error": summary.get("diagnostic_error"),
                      "viewer_log_error": summary.get("viewer_log_error")}, ensure_ascii=False), flush=True)
    return 1 if failure else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://172.20.10.11", help="主板地址")
    parser.add_argument("--viewer-url", default="http://127.0.0.1:8765", help="本机只读监视器地址")
    parser.add_argument("--device-id", default="ac276ed30abc")
    parser.add_argument("--seconds", type=float, default=75, help="采集时长，默认 75 秒，范围 4..100 秒")
    parser.add_argument("--output", type=Path, required=True, help="必须新建的结果目录，禁止覆盖")
    parser.add_argument("--motion-plan", default="固定光学眼，移动主板、双灯及IMU；先静止10秒，再小幅左右、上下、靠近和远离；无同步位置角度真值",
                        help="只记录动作计划，不自动分动作或将其作为真值")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 4 <= args.seconds <= MAX_SECONDS:
        parser.error("seconds 必须为 4..100 秒；本脚本固定 both 模式、peak=32")
    if len(args.device_id) != 12 or any(char not in "0123456789abcdef" for char in args.device_id.lower()):
        parser.error("device-id 必须为 12 位十六进制字符")
    args.device_id = args.device_id.lower()
    if args.output.exists():
        parser.error("结果目录已存在；请选择新目录")
    # Validate URLs before creating output or opening any network connection.
    try:
        Client(args.url).close()
        Client(args.viewer_url).close()
    except ValueError as error:
        parser.error(str(error))
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
