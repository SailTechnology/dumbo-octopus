"""Local lifecycle for manually started and stopped two-LED recordings.

Importing or constructing the manager does not access hardware. Only start()
dispatches the existing bounded bench runner. Closing a browser tab has no
effect on this worker; shutdown() requests cancellation and waits briefly.
"""
from __future__ import annotations

import copy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import threading
import time
from types import SimpleNamespace
import uuid


DURATION_S = None
JOINT_RECORD_LIMIT_S = None
ACTIVE_STATES = frozenset(("starting", "running", "stopping"))
MOTION_PLAN = "固定光学眼，移动主板、双灯及IMU；先静止10秒，再小幅左右、上下、靠近和远离；没有同步位置、距离或角度真值"


def _workspace_output_root():
    module = Path(__file__).resolve()
    workspace = module.parents[4]
    expected = workspace / "firmware" / "controller" / "tools" / "optical_eye_viewer"
    if expected.resolve() != module.parent:
        raise RuntimeError("无法确认光学眼测试结果的工作区目录")
    return workspace / "outputs" / "optical_eye_trials"


def _default_runner(args):
    from manual_trial import run
    return run(args)


class TrialManager:
    """Thread-safe coordinator; no manager or monitor lock spans bench I/O.

    runner/output_root/clock can be injected by offline tests. They are not
    exposed as HTTP parameters. recording covers the entire busy lifecycle,
    including startup and restoration, so changing board URL can be blocked.
    """
    def __init__(self, monitor, *, viewer_url="http://127.0.0.1:8765",
                 runner=None, output_root=None, clock=None):
        self.monitor = monitor
        self.viewer_url = viewer_url
        self._runner = runner or _default_runner
        self._output_root = Path(output_root).resolve() if output_root is not None else _workspace_output_root()
        self._clock = clock or time.monotonic
        self._lock = threading.Lock()
        self._thread = None
        self._cancel = threading.Event()
        self._state = "idle"
        self._message = "尚未开始测试"
        self._output = None
        self._connection = None
        self._applied_at = None
        self._ended_at = None
        self._restore_verified = False
        self._final_summary = None
        self._csv_ready = False
        self._token = None
        self._joint_path = None
        self._peak = 32
        self._applied_peak = None

    def _connection_snapshot(self):
        # Never enter this method with the manager lock held. The HTTP layer
        # may already hold monitor.lock while asking for a trial snapshot.
        now = self._clock()
        with self.monitor.lock:
            board = dict(self.monitor.board or {})
            eyes = self.monitor.eyes or {}
            eye_list = eyes.get("eyes") or []
            selected = next((i for i, eye in enumerate(eye_list)
                             if eye.get("online") and eye.get("fresh")), None)
            first_eye = dict(eye_list[selected]) if selected is not None else {}
            value = {
                "url": self.monitor.url,
                "device_id": board.get("device_id"),
                "expected_device_id": self.monitor.device_id,
                "generation": self.monitor.generation,
                "error": self.monitor.error,
                "last_ok": self.monitor.last_ok,
                "last_state": self.monitor.last_state,
                "last_frame": self.monitor.last_frame_by_eye[selected] if selected is not None else None,
                "eye_online": first_eye.get("online"),
                "eye_fresh": first_eye.get("fresh"),
                "eye_index": selected,
            }
        device = value["device_id"]
        if not isinstance(device, str) or not re.fullmatch(r"[0-9a-fA-F]{12}", device):
            raise ValueError("尚未确认主板身份，请等待连接成功")
        expected = value["expected_device_id"]
        if expected and (not isinstance(expected, str) or expected.lower() != device.lower()):
            raise ValueError("当前主板身份与指定设备不一致")
        value["device_id"] = device.lower()
        if (value["error"] or not value["eye_online"] or not value["eye_fresh"] or
                any(not stamp or not 0 <= now - stamp <= maximum for stamp, maximum in (
                    (value["last_ok"], 2.5), (value["last_state"], 2.5), (value["last_frame"], 1.5)))):
            raise ValueError("主板连接或光学眼数据不新鲜，请等待恢复后再开始")
        return {key: value[key] for key in ("url", "device_id", "generation")}

    @staticmethod
    def validate_peak(peak):
        if isinstance(peak, bool) or not isinstance(peak, int) or not 0 <= peak <= 255:
            raise ValueError('亮度应为0～255的整数')
        return peak

    def set_peak(self, peak):
        peak = self.validate_peak(peak)
        with self._lock:
            if self._state == 'stopping':
                raise RuntimeError('正在停止录制，请稍后调整亮度')
            self._peak = peak
        return self.snapshot()

    def desired_peak(self):
        with self._lock:
            return self._peak

    def start(self, peak=None):
        if peak is not None:
            peak = self.validate_peak(peak)
        # Reserve before reading the monitor: concurrent starts and URL changes
        # see a busy lifecycle even while freshness validation is in progress.
        with self._lock:
            if self._state in ACTIVE_STATES or (self._thread and self._thread.is_alive()):
                raise RuntimeError("测试正在进行或恢复灯效，请勿重复开始")
            token = uuid.uuid4().hex
            name = datetime.now().strftime("%Y%m%d_%H%M%S_") + token[:12]
            self._token = token
            self._output = self._output_root / name
            self._cancel = threading.Event()
            self._state = "starting"
            self._message = "正在核对连接与主板状态"
            self._applied_at = self._ended_at = None
            self._restore_verified = False
            self._final_summary = None
            self._csv_ready = False
            self._connection = None
            self._thread = None
            self._joint_path = None
            self._applied_peak = None
            if peak is not None:
                self._peak = peak
        try:
            connection = self._connection_snapshot()
            self._output_root.mkdir(parents=True, exist_ok=True)
            fusion = getattr(self.monitor, 'fusion', None)
            if fusion is None:
                raise RuntimeError("完整IMU采集服务不可用，不能启动联合测试")
            # start_recording refuses an existing recording/active filter and
            # returns this newly opened file under the runtime lock.
            joint = fusion.start_recording(JOINT_RECORD_LIMIT_S)
            if not joint.get('recording') or not joint.get('record_path'):
                raise RuntimeError("联合记录未返回有效的本轮文件句柄")
            with self._lock:
                self._joint_path = joint['record_path']
                self._connection = connection
                worker = threading.Thread(target=self._work, args=(token, connection, self._output, self._cancel),
                                          name="optical-eye-trial", daemon=True)
                self._thread = worker
                worker.start()
        except Exception as error:
            failed = {"complete": False, "led_touched": False,
                      "restore_verified": False, "error": str(error)}
            self._end_joint(failed)
            self._finish(token, self._output, failed, str(error))
            raise
        return self.snapshot()

    def stop(self):
        with self._lock:
            if self._state in ACTIVE_STATES:
                self._cancel.set()
                self._state = "stopping"
                self._message = "已请求停止，正在结束采集并核对灯效恢复"
        return self.snapshot()

    def shutdown(self, timeout=4.0):
        """Cancel and bounded-join; a timeout is never reported as restoration."""
        self.stop()
        with self._lock:
            worker = self._thread
        if worker and worker is not threading.current_thread():
            worker.join(timeout=max(0.0, float(timeout)))
        return self.snapshot()

    def _progress(self, token, stage, details):
        details = details if isinstance(details, dict) else {}
        now = self._clock()
        with self._lock:
            if token != self._token or self._state not in ACTIVE_STATES:
                return
            if stage == "preflight":
                if not self._cancel.is_set():
                    self._message = "正在检查主板、光学眼与测试灯"
            elif stage == "applied":
                stamp = details.get("applied_monotonic", now)
                if not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or not 0 <= now - stamp <= 10:
                    stamp = now
                # This is GET-confirmed output time, not a synchronized optical
                # phase timestamp; raw phase_start_us remains in bench records.
                self._applied_at = float(stamp)
                self._applied_peak = details.get('command', {}).get('peak', self._peak)
                if not self._cancel.is_set():
                    self._state = "running"
                    self._message = "两灯编码测试中，正在保存光学及完整六轴IMU原始数据"
            elif stage == 'brightness':
                self._applied_peak = details.get('command', {}).get('peak')
            elif stage == "restoring":
                self._ended_at = now
                self._state = "stopping"
                self._message = "正在恢复普通灯效并核对结果"
            elif stage == "restored" and details.get("restore_verified") is True:
                self._restore_verified = True
                self._state = "stopping"
                self._message = "灯效已恢复，正在保存测试结果"

    @staticmethod
    def _read_summary(output):
        try:
            value = json.loads((output / "summary.json").read_text(encoding="utf-8-sig"))
            return value if isinstance(value, dict) else None
        except (OSError, ValueError):
            return None

    def _work(self, token, connection, output, cancel):
        error = None
        result = None
        return_code = None
        try:
            if cancel.is_set():
                result = {"complete": False, "cancelled": True, "led_touched": False,
                          "restore_verified": False}
            else:
                current = self._connection_snapshot()
                if current != connection:
                    raise RuntimeError("开始前连接或主板身份已改变，请重新开始测试")
                args = SimpleNamespace(url=connection["url"], device_id=connection["device_id"],
                    viewer_url=self.viewer_url, seconds=DURATION_S, output=output,
                    motion_plan=MOTION_PLAN, cancel_event=cancel,
                    monitor=self.monitor, monitor_generation=connection['generation'],
                    joint_record_path=self._joint_path,
                    get_peak=self.desired_peak,
                    progress_callback=lambda stage, details: self._progress(token, stage, details))
                return_code = self._runner(args)
        except BaseException as exc:
            error = str(exc) or type(exc).__name__
        finally:
            result = result or self._read_summary(output)
            if result is None:
                result = {"complete": False, "cancelled": cancel.is_set(),
                          "led_touched": self._applied_at is not None, "restore_verified": False}
                error = error or "采集器未保存可读取的最终摘要"
            if return_code not in (None, 0):
                error = error or f"采集器退出码为 {return_code}"
            self._end_joint(result)
            self._finish(token, output, result, error)

    def _end_joint(self, result):
        """Close only the exact recording opened by this trial, never a later one."""
        path = self._joint_path
        if path is None:
            return
        fusion = self.monitor.fusion
        try:
            with fusion.lock:
                if fusion.record_file and str(fusion.record_path) == path:
                    final = fusion.stop_recording()
                else:
                    final = fusion.snapshot()
                record = final.get('last_record')
                if not record or record.get('path') != path:
                    raise RuntimeError("本轮联合记录未得到匹配的关闭结果；未停止其他记录")
                if not record.get('sha256'):
                    raise RuntimeError("本轮联合记录缺少文件校验值")
                result['joint_record'] = copy.deepcopy(record)
                result['joint_record']['purpose'] = 'raw_six_axis_and_optical_not_calibrated_trajectory'
                result['joint_record']['stream_at_close'] = copy.deepcopy(final.get('stream'))
        except Exception as exc:
            result['joint_record_error'] = str(exc) or type(exc).__name__
            result['joint_record_path'] = path
            result['complete'] = False

    def _finish(self, token, output, result, manager_error=None):
        result = copy.deepcopy(result)
        errors = [str(result[key]) for key in ("error", "restore_error", "diagnostic_error", "viewer_log_error", "joint_record_error")
                  if result.get(key)]
        if manager_error:
            errors.insert(0, manager_error)
            result["manager_error"] = manager_error
        restored = result.get("restore_verified") is True
        cancelled = result.get("cancelled") is True
        touched = result.get("led_touched")
        if errors:
            state, message = "error", "测试未正常完成：" + "；".join(dict.fromkeys(errors))
        elif cancelled and touched is False:
            state, message = "stopped", "已取消，测试灯尚未启动"
        elif cancelled and restored:
            state, message = "stopped", "已停止，普通灯效已恢复"
        elif result.get("complete") is True and restored:
            state, message = "completed", "测试完成，普通灯效已恢复"
        elif not restored:
            state, message = "error", "测试已结束，但未确认普通灯效恢复，请检查主板"
        else:
            state, message = "error", "灯效已恢复，但采集未正常完成，请查看摘要"
        finished = datetime.now(timezone.utc).isoformat()
        result.setdefault("finished_utc", finished)
        result["trial_manager"] = {"state": state, "message": message,
                                   "duration_s": DURATION_S, "finished_utc": finished}
        try:
            output.mkdir(parents=True, exist_ok=True)
            summary_path = output / "summary.json"
            summary_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            (output / "manager_status.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            state = "error"
            message += f"；结果持久化失败：{exc}"
            result["trial_manager"].update(state=state, message=message)
        csv_ready = (output / "01_both.csv").is_file()
        with self._lock:
            if token != self._token:
                return
            self._state, self._message = state, message
            self._restore_verified = restored
            self._ended_at = self._ended_at or self._clock()
            self._final_summary = result
            self._csv_ready = csv_ready

    def snapshot(self):
        now = self._clock()
        with self._lock:
            elapsed = 0.0 if self._applied_at is None else max(0.0, (self._ended_at or now) - self._applied_at)
            return {"state": self._state, "elapsed_s": round(elapsed, 3),
                    "remaining_s": None, "duration_s": None, 'stop_mode':'manual',
                    'peak':self._peak, 'applied_peak':self._applied_peak,
                    'min_peak':0, 'max_peak':255,
                    "message": self._message, "recording": self._state in ACTIVE_STATES,
                    "output_name": self._output.name if self._output else None,
                    "restore_verified": self._restore_verified,
                    "led_touched": (self._final_summary or {}).get("led_touched"),
                    "joint_recording_requested": self._joint_path is not None,
                    "joint_record": copy.deepcopy((self._final_summary or {}).get('joint_record')),
                    "download_ready": self._csv_ready and self._state not in ACTIVE_STATES,
                    "summary_url": "/api/trial/summary" if self._output else None,
                    "download_url": "/api/trial/export.csv"}

    def summary(self):
        with self._lock:
            value, output = self._final_summary, self._output
            if value is not None:
                return copy.deepcopy(value)
        return self._read_summary(output) if output else None

    def export_csv(self):
        with self._lock:
            if self._state in ACTIVE_STATES or self._output is None:
                return None
            path = self._output / "01_both.csv"
        try:
            return path.read_bytes()
        except OSError:
            return None
