#!/usr/bin/env python3
"""腕部单舵机拍动调试台。

本工具不修改、不烧录固件，只通过主板现有的单路舵机接口
（/api/status、/api/servo、/api/servos）产生一段可快速调整的拍动：

  端点 A --(拍动)--> 端点 B --(可设保持)--> 端点 B --(释放)--> 端点 A

拍动频率决定整周期；B 端保持时间和释放阶段占有效时间的比例决定
回程快慢。所有位置参数都是 PWM 指令脉宽，不是机械角度反馈。

用法：
  python3 firmware/controller/tools/wrist_flap_debug.py --url http://172.20.10.2 --open
"""

from __future__ import annotations

import argparse
import collections
import datetime as _dt
import http.client
import json
import math
import re
import shutil
import signal
import sys
import threading
import time
import uuid
import webbrowser
from dataclasses import asdict, dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse

APP_TITLE = "腕部拍动调试"
APP_VERSION = "1.0"
DEFAULT_URL = "http://172.20.10.2"
DEFAULT_PORT = 8877
DEFAULT_TICK_HZ = 50.0
DEFAULT_PULSE_MIN = 500
DEFAULT_PULSE_MAX = 2500
MIN_FREQUENCY_HZ = 0.02
MAX_FREQUENCY_HZ = 5.0
MIN_RELEASE_FRACTION = 0.05
MAX_RELEASE_FRACTION = 0.95
MIN_SPAN_US = 20

PROJECT_ROOT = Path(__file__).resolve().parents[3]


class BoardError(RuntimeError):
    """主板返回非 200，或返回体无法识别。"""

    def __init__(self, status: int, detail: str, data: Optional[dict] = None):
        self.status = status
        self.detail = detail
        self.data = data or {}
        message = f"主板 HTTP {status}"
        if isinstance(data, dict):
            reason = data.get("reason") or data.get("error")
            if reason:
                message += f"：{reason}"
        elif detail:
            message += f"：{detail[:180]}"
        super().__init__(message)


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} 必须是数值")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} 必须是数值")
    if not math.isfinite(number):
        raise ValueError(f"{name} 必须是有限数值")
    return number


def _integer(value: Any, name: str) -> int:
    number = _finite(value, name)
    if not number.is_integer():
        raise ValueError(f"{name} 必须是整数")
    return int(number)


def _bool(value: Any, default: bool) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        lowered = value.strip().lower()
        if lowered in ("true", "1", "yes", "on"):
            return True
        if lowered in ("false", "0", "no", "off"):
            return False
    raise ValueError("布尔参数格式不正确")


@dataclass
class FlapConfig:
    servo: int = 0
    frequency_hz: float = 0.5
    endpoint_a_us: int = 1500
    endpoint_b_us: int = 2200
    release_fraction: float = 0.67
    hold_s: float = 0.15
    hold_a_s: float = 0.2
    easing: str = "linear"
    auto_stop_s: float = 30.0
    max_current_a: float = 2.5
    enable_protection: bool = True

    def as_dict(self) -> Dict[str, Any]:
        data = asdict(self)
        data["release_pct"] = round(self.release_fraction * 100.0, 3)
        period = 1.0 / self.frequency_hz
        hold_b = min(period * 0.8, max(0.0, self.hold_s))
        hold_a = min(max(0.0, self.hold_a_s), max(0.0, period * 0.8 - hold_b))
        active = period - hold_a - hold_b
        drive = active * (1.0 - self.release_fraction)
        release = active * self.release_fraction
        data.update(
            period_ms=period * 1000.0,
            hold_ms=hold_b * 1000.0,
            hold_b_ms=hold_b * 1000.0,
            hold_a_ms=hold_a * 1000.0,
            active_ms=active * 1000.0,
            drive_ms=drive * 1000.0,
            release_ms=release * 1000.0,
            release_speed_ratio=(1.0 - self.release_fraction) / self.release_fraction,
            slope_ratio=self.release_fraction / (1.0 - self.release_fraction),
        )
        return data


def validate_config(payload: Any, pulse_min: int = DEFAULT_PULSE_MIN,
                    pulse_max: int = DEFAULT_PULSE_MAX,
                    base: Optional[FlapConfig] = None) -> FlapConfig:
    """校验网页/CLI 发来的配置，返回规范化对象。"""
    if not isinstance(payload, dict):
        raise ValueError("配置必须是 JSON 对象")
    base = base or FlapConfig()

    servo = _integer(payload.get("servo", base.servo), "舵机通道")
    if servo < 0 or servo > 4:
        raise ValueError("舵机通道只能是 S0～S4")

    frequency = _finite(payload.get("frequency_hz", base.frequency_hz), "拍动频率")
    if not MIN_FREQUENCY_HZ <= frequency <= MAX_FREQUENCY_HZ:
        raise ValueError(f"拍动频率应在 {MIN_FREQUENCY_HZ:g}～{MAX_FREQUENCY_HZ:g} Hz")

    pulse_min = int(pulse_min)
    pulse_max = int(pulse_max)
    if pulse_min >= pulse_max:
        raise ValueError("脉宽下限必须小于上限")

    endpoint_a = _integer(payload.get("endpoint_a_us", base.endpoint_a_us), "端点 A")
    endpoint_b = _integer(payload.get("endpoint_b_us", base.endpoint_b_us), "端点 B")
    for name, value in (("端点 A", endpoint_a), ("端点 B", endpoint_b)):
        if not pulse_min <= value <= pulse_max:
            raise ValueError(f"{name} 必须在 {pulse_min}～{pulse_max} μs")
    if abs(endpoint_b - endpoint_a) < MIN_SPAN_US:
        raise ValueError(f"两个端点至少相差 {MIN_SPAN_US} μs；否则腕部不会明显动作")

    if "release_fraction" in payload:
        release = _finite(payload["release_fraction"], "释放占比")
        if release > 1.0 and release <= 100.0:
            release /= 100.0
    elif "release_pct" in payload:
        release = _finite(payload["release_pct"], "释放占比") / 100.0
    else:
        release = base.release_fraction
    if "slope_ratio" in payload:
        ratio = _finite(payload["slope_ratio"], "下降/上升时间比")
        if not 0.05 <= ratio <= 20.0:
            raise ValueError("下降/上升时间比应在 0.05～20")
        release = ratio / (1.0 + ratio)
    if not MIN_RELEASE_FRACTION <= release <= MAX_RELEASE_FRACTION:
        raise ValueError(
            f"释放阶段应占有效时间的 {MIN_RELEASE_FRACTION*100:.0f}%～{MAX_RELEASE_FRACTION*100:.0f}%"
        )

    if "hold_ms" in payload:
        hold = _finite(payload["hold_ms"], "B 端保持时间") / 1000.0
    else:
        hold = _finite(payload.get("hold_s", base.hold_s), "B 端保持时间")
    if "hold_a_ms" in payload:
        hold_a = _finite(payload["hold_a_ms"], "A 端停顿时间") / 1000.0
    else:
        hold_a = _finite(payload.get("hold_a_s", base.hold_a_s), "A 端停顿时间")
    period = 1.0 / frequency
    if hold < 0.0 or hold_a < 0.0 or hold + hold_a > 0.8 * period:
        raise ValueError(
            f"A/B 两端停顿之和应在 0～{0.8 * period:.3f} s（不超过周期的 80%）"
        )

    easing = str(payload.get("easing", base.easing)).strip().lower()
    aliases = {
        "linear": "linear", "直线": "linear", "匀速": "linear",
        "sine": "sine", "sin": "sine", "正弦": "sine",
        "smooth": "smooth", "smoothstep": "smooth", "平滑": "smooth",
    }
    if easing not in aliases:
        raise ValueError("速度曲线只能是 linear / sine / smooth")
    easing = aliases[easing]

    auto_stop = _finite(payload.get("auto_stop_s", base.auto_stop_s), "最长运行时间")
    if auto_stop != 0.0 and not 0.5 <= auto_stop <= 600.0:
        raise ValueError("最长运行时间应为 0（不限）或 0.5～600 秒")

    max_current = _finite(payload.get("max_current_a", base.max_current_a), "停止电流")
    if not 0.1 <= max_current <= 3.5:
        raise ValueError("停止电流应在 0.1～3.5 A")

    enable_protection = _bool(payload.get("enable_protection"), base.enable_protection)

    return FlapConfig(
        servo=servo,
        frequency_hz=frequency,
        endpoint_a_us=endpoint_a,
        endpoint_b_us=endpoint_b,
        release_fraction=release,
        hold_s=hold,
        hold_a_s=hold_a,
        easing=easing,
        auto_stop_s=auto_stop,
        max_current_a=max_current,
        enable_protection=enable_protection,
    )


def ease(progress: float, kind: str) -> float:
    progress = min(1.0, max(0.0, progress))
    if kind == "sine":
        return 0.5 - 0.5 * math.cos(math.pi * progress)
    if kind == "smooth":
        return progress * progress * (3.0 - 2.0 * progress)
    return progress


def waveform(phase: float, release_fraction: float, easing: str = "linear",
             hold_fraction: float = 0.0, hold_a_fraction: float = 0.0) -> Tuple[float, str]:
    """返回 (0=A, 1=B) 和当前阶段。

    一个周期：A 端停顿 -> 拍动到 B -> B 端保持 -> 释放回 A。两个保持
    占整周期的比例先扣掉，剩余时间再按 release_fraction 分成拍动/释放。
    """
    p = phase % 1.0
    hold_b = min(0.8, max(0.0, hold_fraction))
    hold_a = min(max(0.0, 0.8 - hold_b), max(0.0, hold_a_fraction))
    active = 1.0 - hold_a - hold_b
    release = min(MAX_RELEASE_FRACTION, max(MIN_RELEASE_FRACTION, release_fraction))
    drive = active * (1.0 - release)
    release_time = active * release
    if p < hold_a:
        return 0.0, "hold_a"
    p -= hold_a
    if p < drive:
        return ease(p / drive, easing), "drive"
    if p < drive + hold_b:
        return 1.0, "hold_b"
    return 1.0 - ease((p - drive - hold_b) / release_time, easing), "release"


def pulse_at(phase: float, config: FlapConfig) -> int:
    value, _ = waveform(phase, config.release_fraction, config.easing,
                        config.hold_s * config.frequency_hz,
                        config.hold_a_s * config.frequency_hz)
    pulse = config.endpoint_a_us + (config.endpoint_b_us - config.endpoint_a_us) * value
    return int(round(pulse))


def sweep_parameters(endpoint_a_us: int, endpoint_b_us: int) -> Dict[str, int]:
    """把 A→B 映射成板载对称 sweep 的六参数。

    固件从 neutral 位置起步，脉冲为 (min_pulse+max_pulse)/2；把
    min_pulse 放到 2*A-B、neutral=min_angle，使起步脉冲正好是 A，
    最高点是 B。min_pulse 只作映射锚点，位置不会走到它。
    """
    if endpoint_a_us >= endpoint_b_us:
        raise ValueError("板载 sweep 要求端点 A < 端点 B；请先交换 A/B")
    anchor = 2 * endpoint_a_us - endpoint_b_us
    if anchor <= 0:
        raise ValueError("A/B 行程相对 A 太大，板载 sweep 无法从 A 起步")
    return {
        "min_angle": 0,
        "neutral": 0,
        "max_angle": 100,
        "min_pulse_us": anchor,
        "max_pulse_us": endpoint_b_us,
        "inversion": 0,
    }


def normalize_url(value: str) -> str:
    text = str(value or "").strip()
    if not text:
        raise ValueError("主板地址不能为空")
    if not re.match(r"^[a-zA-Z][a-zA-Z0-9+.-]*://", text):
        text = "http://" + text
    parsed = urlparse(text)
    if parsed.scheme != "http":
        raise ValueError("目前只支持 http:// 主板地址")
    if not parsed.hostname:
        raise ValueError("主板地址缺少主机名")
    host = parsed.hostname
    if ":" in host and not host.startswith("["):
        host = "[" + host + "]"
    port = f":{parsed.port}" if parsed.port else ""
    return f"http://{host}{port}"


class BoardLink:
    """到主板的短连接封装；同一连接内保持 keep-alive。"""

    def __init__(self, url: str, timeout: float = 4.0):
        parsed = urlparse(normalize_url(url))
        self.host = parsed.hostname or ""
        self.port = parsed.port or 80
        self.timeout = timeout
        self.connection: Optional[http.client.HTTPConnection] = None
        self._lock = threading.RLock()

    def _ensure(self) -> http.client.HTTPConnection:
        if self.connection is None:
            self.connection = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout)
        return self.connection

    def close(self) -> None:
        with self._lock:
            if self.connection is not None:
                try:
                    self.connection.close()
                finally:
                    self.connection = None

    def request(self, method: str, path: str, payload: Optional[dict] = None) -> dict:
        body = None
        headers = {"Accept": "application/json", "Connection": "keep-alive"}
        if payload is not None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json"
        with self._lock:
            connection = self._ensure()
            try:
                connection.request(method, path, body=body, headers=headers)
                response = connection.getresponse()
                raw = response.read()
                if response.will_close:
                    self.close()
            except Exception:
                self.close()
                raise
        text = raw.decode("utf-8", "replace")
        try:
            data = json.loads(text) if text.strip() else {}
        except json.JSONDecodeError:
            data = None
        if response.status not in (200, 202):
            if not isinstance(data, dict):
                data = {"detail": text[:500]}
            raise BoardError(response.status, text, data)
        if not isinstance(data, dict):
            raise RuntimeError("主板返回的不是 JSON 对象")
        return data

    def get_status(self) -> dict:
        return self.request("GET", "/api/status")

    def servo(self, payload: dict) -> dict:
        return self.request("POST", "/api/servo", payload)

    def servos(self, payload: dict) -> dict:
        return self.request("POST", "/api/servos", payload)

    def control_state(self) -> dict:
        return self.request("GET", "/api/control")

    def control(self, operation: str, arguments: dict, timeout: float = 4.0) -> dict:
        """新固件 dumbo_control_v1：提交异步指令并等待回执。

        链路丢包时用同一 command_id 重试；主板按 ID+摘要去重，不会重复执行。
        """
        command_id = uuid.uuid4().hex
        payload: Optional[dict] = None
        last_error: Optional[Exception] = None
        for attempt in range(2):
            try:
                if payload is None:
                    state = self.control_state()
                    payload = {
                        "operation": operation,
                        "arguments": arguments,
                        "control": {
                            "command_id": command_id,
                            "device_id": state.get("device_id"),
                            "boot_id": state.get("boot_id"),
                            "expected_revision": state.get("revision"),
                        },
                    }
                response = self.request("POST", "/api/control", payload)
                deadline = time.monotonic() + timeout
                while True:
                    receipt = response.get("receipt") or {}
                    if receipt.get("command_id") == command_id and receipt.get("phase") in (
                        "completed", "rejected", "cancelled"
                    ):
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"新板控制回执超时（{operation}）")
                    time.sleep(0.04)
                    response = self.request("GET", "/api/control?command_id=" + command_id)
                if receipt.get("phase") != "completed" or receipt.get("accepted") is not True:
                    raise RuntimeError(
                        f"新板拒绝 {operation}：{receipt.get('result') or receipt.get('error') or '未知'}"
                    )
                return response
            except (OSError, http.client.HTTPException) as exc:
                last_error = exc
                if attempt == 0:
                    time.sleep(0.3)
                    continue
                raise
        raise RuntimeError(f"新板控制失败（{operation}）：{last_error}")

    def servo_enable(self, servo: int, pulse: int, async_mode: bool = False) -> dict:
        if async_mode:
            return self.control(
                "servo.enable",
                {"servo": servo, "action": "enable", "pulse_us": pulse, "lease_ms": 1200},
            )
        return self.servo({"servo": servo, "action": "enable", "pulse_us": pulse})

    def servo_move(self, servo: int, pulse: int, async_mode: bool = False) -> dict:
        if async_mode:
            return self.control(
                "servo.move",
                {"servo": servo, "action": "move", "pulse_us": pulse, "lease_ms": 1200},
            )
        return self.servo({"servo": servo, "action": "move", "pulse_us": pulse})

    def servo_stop(self, servo: int, async_mode: bool = False) -> dict:
        if async_mode:
            return self.control("stop", {"servo": servo, "action": "stop"})
        return self.servo({"action": "stop", "servo": servo})


def _status_parts(status: Optional[dict]) -> Tuple[dict, dict, dict, dict]:
    if not isinstance(status, dict):
        return {}, {}, {}, {}
    return (
        status.get("servo_test") or {},
        status.get("servo_group") or {},
        (status.get("servo_group") or {}).get("protection") or {},
        status.get("navigation") or {},
    )


def check_board_ready(status: Optional[dict]) -> List[str]:
    """开始前的硬性检查；返回警告列表。"""
    if not isinstance(status, dict):
        raise RuntimeError("还没有读到主板状态")
    if status.get("servo_pwm_enabled") is True:
        raise RuntimeError("主板上已有 PWM 输出。请先在原界面停止，或点本页“立即停止”")
    servo_test, group, protection, navigation = _status_parts(status)
    if not servo_test:
        raise RuntimeError("该固件没有单路舵机调试接口（/api/servo）")
    if servo_test.get("ready") is False:
        raise RuntimeError("舵机输出未就绪：" + str(servo_test.get("reason") or "未知原因"))
    if servo_test.get("locked_out") is True or protection.get("latched") is True:
        reason = protection.get("reason") or servo_test.get("reason") or "保护锁定"
        raise RuntimeError(f"保护已锁定（{reason}）；请先排除故障并复位")
    if any(navigation.get(key) for key in ("recording", "calibrating", "accel_calibrating")):
        raise RuntimeError("主板正在记录或标定，不能同时做舵机拍动")

    warnings: List[str] = []
    if protection.get("enabled") is not True:
        warnings.append("软件电流保护当前关闭")
    limit = servo_test.get("current_limit_a")
    if isinstance(limit, (int, float)) and limit > 3.0 + 1e-6:
        warnings.append(f"当前软件电流门限为 {limit:.2f} A，高于 3 A")

    if group.get("power_mode") == "external_supply":
        if group.get("supply_valid") is True:
            pack = group.get("pack_v")
            if isinstance(pack, (int, float)):
                if not 4.8 <= pack <= 8.6:
                    raise RuntimeError(f"外接电源 {pack:.2f} V 超出 4.8～8.6 V 调试范围")
        else:
            warnings.append("外接电源采样无效")
    elif group.get("battery_valid") is True:
        cells = [group.get("cell1_v"), group.get("cell2_v")]
        good = [float(x) for x in cells if isinstance(x, (int, float))]
        if good:
            low = min(good)
            if low <= 3.6:
                raise RuntimeError(f"电芯最低 {low:.3f} V，已到 3.6 V 停机线，禁止开始")
            if low <= 3.8:
                warnings.append(f"电芯最低 {low:.3f} V，已进入低电量提醒区")
    else:
        warnings.append("供电采样无效，无法确认母线电压")
    return warnings


class RunStats:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.started = time.monotonic()
        self.finished: Optional[float] = None
        self.sent = 0
        self.errors = 0
        self.phase = 0.0
        self.pulse_us = 0
        self.stage = "idle"
        self.interval_max_ms = 0.0
        self.interval_total_ms = 0.0
        self.interval_count = 0
        self.current_a: Optional[float] = None
        self.bus_v: Optional[float] = None
        self.reason = ""
        self.warnings: List[str] = []

    def sent_tick(self, phase: float, pulse: int, stage: str, interval_s: float) -> None:
        with self.lock:
            self.sent += 1
            self.phase = phase
            self.pulse_us = pulse
            self.stage = stage
            if 0.0 < interval_s < 5.0:
                ms = interval_s * 1000.0
                self.interval_max_ms = max(self.interval_max_ms, ms)
                self.interval_total_ms += ms
                self.interval_count += 1

    def snapshot(self) -> dict:
        with self.lock:
            now = self.finished or time.monotonic()
            elapsed = max(0.0, now - self.started)
            rate = self.sent / elapsed if elapsed > 0.01 else 0.0
            mean_interval = (
                self.interval_total_ms / self.interval_count if self.interval_count else 0.0
            )
            return {
                "elapsed_s": elapsed,
                "sent": self.sent,
                "errors": self.errors,
                "rate_hz": rate,
                "interval_max_ms": self.interval_max_ms,
                "interval_mean_ms": mean_interval,
                "phase": self.phase,
                "pulse_us": self.pulse_us,
                "stage": self.stage,
                "current_a": self.current_a,
                "bus_v": self.bus_v,
                "reason": self.reason,
                "warnings": list(self.warnings),
            }


class RunLog:
    """把本次参数、状态采样和结果写到 outputs/，便于复盘。"""

    def __init__(self, root: Path, config: FlapConfig):
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.directory = root / f"腕部拍动调试_{stamp}"
        self.directory.mkdir(parents=True, exist_ok=False)
        self.path = self.directory / "run.jsonl"
        self.summary_path = self.directory / "summary.json"
        self._stream = self.path.open("a", encoding="utf-8")
        self._lock = threading.Lock()
        self.error = ""
        self.write("config", config.as_dict())

    def write(self, kind: str, data: dict) -> None:
        if self.error:
            return
        record = {
            "time": _dt.datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "type": kind,
        }
        record.update(data)
        try:
            with self._lock:
                self._stream.write(json.dumps(record, ensure_ascii=False) + "\n")
                self._stream.flush()
        except Exception as exc:  # 记录失败不能终止拍动
            self.error = str(exc)

    def finish(self, summary: dict) -> None:
        self.write("summary", summary)
        payload = dict(summary)
        payload["log_error"] = self.error
        try:
            self.summary_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
        except Exception as exc:
            self.error = str(exc)
        try:
            self._stream.close()
        except Exception:
            pass

    def close(self) -> None:
        try:
            self._stream.close()
        except Exception:
            pass


class FlapRunner(threading.Thread):
    def __init__(self, app: "App", config: FlapConfig, log: Optional[RunLog]):
        super().__init__(name="wrist-flap", daemon=True)
        self.app = app
        self.config = config
        self.log = log
        self.stop_event = threading.Event()
        self.stats = RunStats()
        self._config_lock = threading.Lock()
        self._prepared = False
        self._abort_reason = ""
        self.link: Optional[BoardLink] = None
        self._status_thread: Optional[threading.Thread] = None
        self._status_stop = threading.Event()
        self._last_log = 0.0
        self.tick_hz = app.tick_hz

    # ---- 生命周期 -----------------------------------------------------
    def prepare(self, status: dict, warnings: List[str]) -> None:
        _, _, protection, _ = _status_parts(status)
        if self.config.enable_protection and protection.get("enabled") is not True:
            self.link = BoardLink(self.app.url)
            try:
                self.link.servos({"action": "current_protection", "enabled": True})
                status = self.link.get_status()
                self.app.set_board(status, "")
                _, _, protection, _ = _status_parts(status)
                if protection.get("enabled") is not True:
                    warnings.append("主板未确认开启电流保护，本次继续但请人工关注电流")
                else:
                    warnings[:] = [w for w in warnings if "软件电流保护当前关闭" not in w]
                    warnings.append("已开启主板软件电流保护")
            except Exception as exc:
                warnings.append(f"开启电流保护失败：{exc}")
        self.stats.warnings = list(warnings)
        self.link = self.link or BoardLink(self.app.url)
        try:
            self.link.servo(
                {"servo": self.config.servo, "action": "enable",
                 "pulse_us": self.config.endpoint_a_us}
            )
            # 使能后立刻读回；有的固件要等一个控制 tick 才更新，读不到不阻断。
            check = self.link.get_status()
            self.app.set_board(check, "")
            enabled = (check.get("servo_test") or {}).get("enabled")
            if enabled is False:
                raise RuntimeError("主板未确认舵机使能")
        except Exception:
            self._safe_stop(self.link, self.config.servo)
            raise
        self._prepared = True
        if self.log:
            self.log.write("enable", {"servo": self.config.servo, "pulse_us": self.config.endpoint_a_us})
        # 先停在 A 端一小段时间，避免从任意当前位置直接进入波形。
        self.stop_event.wait(0.25)

    def request_stop(self, reason: str = "手动停止") -> None:
        if not self.stats.reason:
            self.stats.reason = reason
        self.stop_event.set()

    def update_config(self, config: FlapConfig) -> None:
        with self._config_lock:
            self.config = config
        if self.log:
            self.log.write("update", config.as_dict())

    def get_config(self) -> FlapConfig:
        with self._config_lock:
            return self.config

    # ---- 主循环 -------------------------------------------------------
    def run(self) -> None:
        if not self._prepared:
            self.stats.reason = "内部错误：未完成使能"
            return
        self.stats.started = time.monotonic()
        self._status_thread = threading.Thread(
            target=self._status_loop, name="wrist-flap-status", daemon=True
        )
        self._status_thread.start()
        try:
            self._loop()
        except Exception as exc:
            self._abort_reason = str(exc)
            self.stats.reason = str(exc)
        finally:
            self._status_stop.set()
            if self._status_thread:
                self._status_thread.join(1.0)
            self._shutdown()

    def _loop(self) -> None:
        config = self.get_config()
        phase = 0.0
        last = time.monotonic()
        next_tick = last
        interval = 1.0 / max(5.0, self.tick_hz)
        last_send = last - interval
        while not self.stop_event.is_set():
            now = time.monotonic()
            wait = next_tick - now
            if wait > 0.0005:
                if self.stop_event.wait(wait):
                    break
                now = time.monotonic()
            if now - next_tick > interval * 1.5:
                # 网络或调度落后时直接跳到当前时刻，避免补发一串命令。
                next_tick = now
            if self._abort_reason:
                self.stats.reason = self._abort_reason
                break
            config = self.get_config()
            period = 1.0 / config.frequency_hz
            dt = max(0.0, now - last)
            last = now
            phase = (phase + dt / period) % 1.0
            value, stage = waveform(
                phase, config.release_fraction, config.easing,
                config.hold_s * config.frequency_hz,
                config.hold_a_s * config.frequency_hz,
            )
            pulse = int(round(
                config.endpoint_a_us + (config.endpoint_b_us - config.endpoint_a_us) * value
            ))
            try:
                assert self.link is not None
                self.link.servo(
                    {"servo": config.servo, "action": "move", "pulse_us": pulse}
                )
            except Exception as exc:
                self._abort_reason = f"发送失败：{exc}"
                self.stats.reason = self._abort_reason
                self.stats.errors += 1
                break
            sent_at = time.monotonic()
            self.stats.sent_tick(phase, pulse, stage, sent_at - last_send)
            last_send = sent_at
            if self.log and sent_at - self._last_log >= 0.5:
                self._last_log = sent_at
                self.log.write(
                    "sample",
                    {
                        "elapsed_s": round(sent_at - self.stats.started, 4),
                        "phase": round(phase, 5),
                        "pulse_us": pulse,
                        "stage": stage,
                        "current_a": self.stats.current_a,
                        "bus_v": self.stats.bus_v,
                    },
                )
            if config.auto_stop_s > 0 and now - self.stats.started >= config.auto_stop_s:
                self.stats.reason = "到时自动停止"
                break
            next_tick += interval

    def _status_loop(self) -> None:
        link = BoardLink(self.app.url)
        failures = 0
        try:
            while not self._status_stop.wait(0.5):
                try:
                    status = link.get_status()
                    self.app.set_board(status, "")
                    failures = 0
                    self._check_status(status)
                    if self._abort_reason:
                        return
                except Exception as exc:
                    failures += 1
                    if failures >= 3:
                        self._abort_reason = f"连续读取主板状态失败：{exc}"
                        return
        finally:
            link.close()

    def _check_status(self, status: dict) -> None:
        config = self.get_config()
        servo_test, group, protection, _ = _status_parts(status)
        if servo_test:
            if servo_test.get("enabled") is not True:
                reason = servo_test.get("reason") or "未知原因"
                self._abort_reason = f"板上 PWM 已停止：{reason}"
                return
            index = servo_test.get("servo")
            if isinstance(index, int) and index != config.servo:
                self._abort_reason = f"板上活动通道变为 S{index}，与设置 S{config.servo} 不符"
                return
            if servo_test.get("locked_out") is True:
                self._abort_reason = "舵机保护锁定"
                return
        if protection.get("latched") is True:
            self._abort_reason = "电流保护已锁定"
            return
        channels = group.get("channels") or []
        if isinstance(channels, list):
            for row in channels:
                if isinstance(row, dict) and row.get("servo") == config.servo:
                    current = row.get("current_a")
                    bus = row.get("bus_v")
                    if isinstance(current, (int, float)):
                        with self.stats.lock:
                            self.stats.current_a = float(current)
                        if abs(current) > config.max_current_a + 0.05:
                            self._abort_reason = (
                                f"S{config.servo} 电流 {abs(current):.2f} A 超过 "
                                f"{config.max_current_a:.2f} A"
                            )
                            return
                    if isinstance(bus, (int, float)):
                        with self.stats.lock:
                            self.stats.bus_v = float(bus)
                    break
        if group.get("battery_valid") is True:
            cells = [group.get("cell1_v"), group.get("cell2_v")]
            good = [float(x) for x in cells if isinstance(x, (int, float))]
            if good and min(good) <= 3.6:
                self._abort_reason = f"电芯跌到 {min(good):.3f} V，停止"
                return
        if group.get("power_mode") == "external_supply" and group.get("supply_valid") is True:
            pack = group.get("pack_v")
            if isinstance(pack, (int, float)) and not 4.8 <= pack <= 8.6:
                self._abort_reason = f"外接电源 {pack:.2f} V 超出范围，停止"
                return

    def _shutdown(self) -> None:
        config = self.get_config()
        self.stats.finished = time.monotonic()
        if not self.stats.reason:
            self.stats.reason = "结束"
        self._safe_stop(self.link, config.servo)
        if self.link:
            self.link.close()
        if self.log:
            snapshot = self.stats.snapshot()
            summary = {
                "started": _dt.datetime.fromtimestamp(
                    time.time() - (self.stats.finished - self.stats.started)
                ).astimezone().isoformat(timespec="seconds"),
                "config": config.as_dict(),
                "result": snapshot,
                "log_error": self.log.error,
            }
            self.log.finish(summary)
        self.app.event("stop", f"停止：{self.stats.reason}；共发送 {self.stats.sent} 条")
        self.app.set_run_finished(self)

    @staticmethod
    def _safe_stop(link: Optional[BoardLink], servo: int) -> None:
        if link is None:
            return
        try:
            link.servo({"action": "stop", "servo": servo})
        except Exception:
            try:
                fresh = BoardLink(link.host and f"http://{link.host}:{link.port}" or DEFAULT_URL)
                fresh.servo({"action": "stop", "servo": servo})
                fresh.close()
            except Exception:
                pass


class BoardMonitor(threading.Thread):
    def __init__(self, app: "App"):
        super().__init__(name="wrist-board-monitor", daemon=True)
        self.app = app

    def run(self) -> None:
        link: Optional[BoardLink] = None
        link_url = ""
        while not self.app.monitor_stop.is_set():
            url = self.app.url
            if link is None or url != link_url:
                if link is not None:
                    link.close()
                link = BoardLink(url, timeout=4.0)
                link_url = url
            ok = False
            last_error: Optional[Exception] = None
            for attempt in range(2):
                try:
                    status = link.get_status()
                    if url == self.app.url:
                        self.app.set_board(status, "")
                    ok = True
                    break
                except Exception as exc:
                    last_error = exc
                    link.close()
                    if attempt == 0:
                        time.sleep(0.3)
                        link = BoardLink(url, timeout=4.0)
            if not ok:
                if url == self.app.url and last_error is not None:
                    self.app.set_board(None, str(last_error))
            self.app.monitor_stop.wait(2.0 if ok else 1.0)
        if link is not None:
            link.close()


class App:
    def __init__(self, url: str, tick_hz: float = DEFAULT_TICK_HZ,
                 pulse_min: int = DEFAULT_PULSE_MIN, pulse_max: int = DEFAULT_PULSE_MAX,
                 log_root: Optional[Path] = None, log_enabled: bool = True):
        self.url = normalize_url(url)
        self.tick_hz = max(5.0, float(tick_hz))
        self.pulse_min = int(pulse_min)
        self.pulse_max = int(pulse_max)
        self.log_root = Path(log_root) if log_root else PROJECT_ROOT / "outputs"
        self.log_enabled = bool(log_enabled)
        self.lock = threading.RLock()
        self.control_lock = threading.RLock()
        self.board: Optional[dict] = None
        self.board_error = ""
        self.board_warning = ""
        self.board_failures = 0
        self.board_received = 0.0
        self.runner: Optional[FlapRunner] = None
        self.last_config = FlapConfig()
        self.manual_link: Optional[BoardLink] = None
        self.manual_active = False
        self.manual_async = False
        self.async_control = False
        self.manual_servo = 0
        self.manual_pulse = 1500
        self.manual_error = ""
        self.manual_note = ""
        self.sweep_active = False
        self.sweep_started = 0.0
        self.sweep_session = 0
        self.sweep_revision = 0
        self.sweep_pulse = 0
        self.sweep_frequency = 0.0
        self.sweep_servo = 0
        self.sweep_timer: Optional[threading.Timer] = None
        self.sweep_note = ""
        self.events: collections.deque = collections.deque(maxlen=40)
        self.monitor_stop = threading.Event()
        self.monitor = BoardMonitor(self)
        self.monitor.start()
        self.event("ready", f"调试台已启动，目标 {self.url}")

    # ---- 状态 ---------------------------------------------------------
    def event(self, kind: str, message: str) -> None:
        with self.lock:
            self.events.appendleft(
                {
                    "time": _dt.datetime.now().strftime("%H:%M:%S"),
                    "kind": kind,
                    "message": message,
                }
            )

    def set_board(self, status: Optional[dict], error: str) -> None:
        received = time.monotonic()
        with self.lock:
            if status is not None:
                if received < self.board_received - 0.05:
                    return
                self.board = status
                self.board_received = received
                self.board_error = ""
                self.board_warning = ""
                self.board_failures = 0
                self.async_control = status.get("control_protocol") == "dumbo_control_v1"
            else:
                self.board_failures += 1
                self.board_warning = error or "主板无响应"
                # 单次丢包不直接把页面打成离线；连续失败或超过 8 s 才判定断线。
                age = received - self.board_received if self.board_received else 999.0
                if self.board_failures >= 10 or age > 20.0:
                    self.board_error = self.board_warning

    def set_sweep_progress(self, program: dict) -> None:
        with self.lock:
            if not self.sweep_active:
                return
            if isinstance(program.get("pulse_us"), (int, float)):
                self.sweep_pulse = int(program["pulse_us"])
            if isinstance(program.get("revision"), (int, float)):
                self.sweep_revision = int(program["revision"])
            if program.get("active") is False and self.sweep_active:
                self.sweep_active = False
                self.event("stop", "板载 sweep 已不在运行")

    def set_run_finished(self, runner: FlapRunner) -> None:
        # 保留 runner 对象供页面最后一次读取；下一次 start 会替换。
        self.event("finished", f"本次运行结束：{runner.stats.reason}")

    def is_running(self) -> bool:
        with self.lock:
            return bool((self.runner and self.runner.is_alive()) or self.sweep_active)

    def _board_summary(self) -> dict:
        status = self.board
        if not isinstance(status, dict):
            return {"connected": False, "error": self.board_error or "尚未连接"}
        servo_test, group, protection, navigation = _status_parts(status)
        channels = []
        for row in group.get("channels") or []:
            if isinstance(row, dict):
                channels.append(
                    {
                        "servo": row.get("servo"),
                        "pulse_us": row.get("pulse_us"),
                        "current_a": row.get("current_a"),
                        "bus_v": row.get("bus_v"),
                        "error": row.get("error"),
                    }
                )
        age = time.monotonic() - self.board_received if self.board_received else 999.0
        fresh = age < 20.0
        return {
            "connected": fresh and not self.board_error,
            "stale": age > 2.0,
            "warning": self.board_warning,
            "age_ms": age * 1000.0 if self.board_received else None,
            "error": self.board_error,
            "version": status.get("version"),
            "device_id": status.get("device_id"),
            "control_protocol": status.get("control_protocol"),
            "servo_pwm_enabled": status.get("servo_pwm_enabled"),
            "servo_test": {
                "ready": servo_test.get("ready"),
                "enabled": servo_test.get("enabled"),
                "locked_out": servo_test.get("locked_out"),
                "servo": servo_test.get("servo"),
                "pulse_us": servo_test.get("pulse_us"),
                "target_us": servo_test.get("target_us"),
                "reason": servo_test.get("reason"),
                "last_error": servo_test.get("last_error"),
                "current_limit_a": servo_test.get("current_limit_a"),
            },
            "power": {
                "mode": group.get("power_mode"),
                "pack_v": group.get("pack_v"),
                "cell1_v": group.get("cell1_v"),
                "cell2_v": group.get("cell2_v"),
                "battery_valid": group.get("battery_valid"),
                "supply_valid": group.get("supply_valid"),
            },
            "protection": {
                "enabled": protection.get("enabled"),
                "latched": protection.get("latched"),
                "reason": protection.get("reason"),
                "current_limit_a": protection.get("current_limit_a"),
            },
            "channels": channels,
            "navigation": {
                key: navigation.get(key)
                for key in ("recording", "calibrating", "accel_calibrating")
            },
        }

    def snapshot(self) -> dict:
        with self.lock:
            runner = self.runner
            config = runner.get_config() if runner else self.last_config
            run = runner.stats.snapshot() if runner else None
            sweep_active = self.sweep_active
            sweep = {
                "active": sweep_active,
                "elapsed_s": max(0.0, time.monotonic() - self.sweep_started) if sweep_active else 0.0,
                "session_id": self.sweep_session,
                "revision": self.sweep_revision,
                "pulse_us": self.sweep_pulse,
                "frequency_hz": self.sweep_frequency,
                "servo": self.sweep_servo,
                "mode": "onboard_sweep",
                "note": self.sweep_note,
            }
            if sweep_active and run is None:
                run = {
                    "elapsed_s": sweep["elapsed_s"],
                    "sent": 0,
                    "errors": 0,
                    "rate_hz": 0.0,
                    "interval_max_ms": 0.0,
                    "interval_mean_ms": 0.0,
                    "phase": 0.0,
                    "pulse_us": self.sweep_pulse,
                    "stage": "onboard_sweep",
                    "current_a": None,
                    "bus_v": None,
                    "reason": "运行中",
                    "warnings": [self.sweep_note] if self.sweep_note else [],
                }
            running = bool((runner and runner.is_alive()) or sweep_active)
            events = list(self.events)
            board = self._board_summary()
            url = self.url
            manual = {
                "active": self.manual_active,
                "servo": self.manual_servo,
                "pulse_us": self.manual_pulse,
                "error": self.manual_error,
                "note": self.manual_note,
            }
        if run is not None:
            run["running"] = running
            if config.auto_stop_s > 0:
                run["remaining_s"] = max(0.0, config.auto_stop_s - run["elapsed_s"])
            else:
                run["remaining_s"] = None
        return {
            "ok": True,
            "version": APP_VERSION,
            "url": url,
            "config": config.as_dict(),
            "running": running,
            "run": run,
            "manual": manual,
            "sweep": sweep,
            "board": board,
            "events": events,
            "limits": {
                "pulse_min": self.pulse_min,
                "pulse_max": self.pulse_max,
                "frequency_min": MIN_FREQUENCY_HZ,
                "frequency_max": MAX_FREQUENCY_HZ,
                "release_min": MIN_RELEASE_FRACTION,
                "release_max": MAX_RELEASE_FRACTION,
                "tick_hz": self.tick_hz,
            },
        }

    # ---- 控制 ---------------------------------------------------------
    def _fresh_status(self) -> dict:
        link = BoardLink(self.url, timeout=2.0)
        try:
            status = link.get_status()
        except (OSError, http.client.HTTPException) as exc:
            raise ConnectionError(f"连不上主板 {self.url}：{exc}") from exc
        finally:
            link.close()
        self.set_board(status, "")
        return status

    def start(self, payload: Any) -> dict:
        with self.control_lock:
            return self._start_locked(payload)

    def _start_locked(self, payload: Any) -> dict:
        with self.lock:
            if self.manual_active:
                raise RuntimeError("手动滑块正在输出，请先停止手动输出")
            if self.sweep_active or (self.runner and self.runner.is_alive()):
                raise RuntimeError("已经在运行，请先停止")
        config = validate_config(payload, self.pulse_min, self.pulse_max, self.last_config)
        status = self._fresh_status()
        if status.get("control_protocol") == "dumbo_control_v1":
            return self._start_sweep_locked(config, status)
        warnings = check_board_ready(status)
        log = None
        if self.log_enabled:
            try:
                log = RunLog(self.log_root, config)
            except Exception as exc:
                warnings.append(f"本次不写日志：{exc}")
        runner = FlapRunner(self, config, log)
        try:
            runner.prepare(status, warnings)
        except Exception:
            if runner.link:
                runner.link.close()
            if log:
                log.close()
                try:
                    shutil.rmtree(log.directory)
                except Exception:
                    pass
            raise
        with self.lock:
            self.runner = runner
            self.last_config = config
        self.event(
            "start",
            f"S{config.servo} 拍动 {config.frequency_hz:g} Hz，"
            f"{config.endpoint_a_us}↔{config.endpoint_b_us} μs，释放 {config.release_fraction*100:.0f}%",
        )
        runner.start()
        if log:
            self.event("log", f"记录：{log.directory}")
        return self.snapshot()

    def _start_sweep_locked(self, config: FlapConfig, status: dict) -> dict:
        warnings = check_board_ready(status)
        try:
            params = sweep_parameters(config.endpoint_a_us, config.endpoint_b_us)
        except ValueError as exc:
            raise RuntimeError(str(exc))
        period_s = 1.0 / config.frequency_hz
        hold_b = min(period_s * 0.8, max(0.0, config.hold_s))
        hold_a = min(max(0.0, config.hold_a_s), max(0.0, period_s * 0.8 - hold_b))
        active_s = period_s - hold_a - hold_b
        up_s = active_s * (1.0 - config.release_fraction)
        down_s = active_s * config.release_fraction
        lo, hi = sorted((config.endpoint_a_us, config.endpoint_b_us))
        link = BoardLink(self.url)
        try:
            program = link.request("GET", "/api/servo-program")
            args = {
                "action": "start",
                "expected_revision": program.get("revision"),
                "half_period_s": up_s,
                "half_period_down_s": down_s,
                "hold_a_s": hold_a,
                "hold_b_s": hold_b,
                "servo": config.servo,
                "parameters": params,
            }
            link.control("sweep.start", args)
            program = link.request("GET", "/api/servo-program")
        except Exception:
            try:
                link.control("stop", {"servo": config.servo, "action": "stop"})
            except Exception:
                pass
            link.close()
            raise
        link.close()
        with self.lock:
            self.sweep_active = True
            self.sweep_started = time.monotonic()
            self.sweep_session = int(program.get("session_id") or 0)
            self.sweep_revision = int(program.get("revision") or 0)
            self.sweep_pulse = int(program.get("pulse_us") or 0)
            self.sweep_frequency = config.frequency_hz
            self.sweep_servo = config.servo
            self.sweep_note = (
                f"板载 sweep：从 A={config.endpoint_a_us} 到 B={config.endpoint_b_us}，"
                f"上升 {up_s:.3f} s、B 停 {hold_b:.3f} s、下降 {down_s:.3f} s、A 停 {hold_a:.3f} s。"
            )
            self.last_config = config
            if config.auto_stop_s > 0:
                self.sweep_timer = threading.Timer(
                    config.auto_stop_s, lambda: self.stop("到时自动停止")
                )
                self.sweep_timer.daemon = True
                self.sweep_timer.start()
        self.event(
            "start",
            f"S{config.servo} 板载 sweep {config.frequency_hz:g} Hz，"
            f"{lo}↔{hi} μs，上升 {up_s:.3f} s / B 停 {hold_b:.3f} s / 下降 {down_s:.3f} s / A 停 {hold_a:.3f} s",
        )
        return self.snapshot()

    def _stop_sweep_locked(self) -> None:
        timer = self.sweep_timer
        self.sweep_timer = None
        if timer:
            timer.cancel()
        with self.lock:
            active = self.sweep_active
            servo = self.sweep_servo
            self.sweep_active = False
        if not active:
            return
        link = BoardLink(self.url, timeout=2.5)
        try:
            link.control("stop", {"servo": servo, "action": "stop"})
        except Exception:
            pass
        finally:
            link.close()
        self.event("stop", "板载 sweep 停止")

    def update(self, payload: Any) -> dict:
        with self.control_lock:
            with self.lock:
                runner = self.runner
                sweep = self.sweep_active
            if sweep:
                with self.lock:
                    previous = self.last_config
                    servo = self.sweep_servo
                config = validate_config(payload, self.pulse_min, self.pulse_max, previous)
                if config.servo != servo:
                    raise RuntimeError("板载 sweep 运行中不能切换通道；请先停止")
                if (config.endpoint_a_us, config.endpoint_b_us) != (
                    previous.endpoint_a_us, previous.endpoint_b_us
                ):
                    raise RuntimeError("板载 sweep 运行中不能改两个端点；请先停止")
                period_s = 1.0 / config.frequency_hz
                hold_b = min(period_s * 0.8, max(0.0, config.hold_s))
                hold_a = min(max(0.0, config.hold_a_s), max(0.0, period_s * 0.8 - hold_b))
                active_s = period_s - hold_a - hold_b
                up_s = active_s * (1.0 - config.release_fraction)
                down_s = active_s * config.release_fraction
                link = BoardLink(self.url, timeout=2.5)
                try:
                    program = link.request("GET", "/api/servo-program")
                    if program.get("active") is not True:
                        raise RuntimeError("板载 sweep 已不在运行；请重新开始")
                    link.control("sweep.speed", {
                        "expected_revision": program.get("revision"),
                        "session_id": program.get("session_id"),
                        "half_period_s": up_s,
                        "half_period_down_s": down_s,
                        "hold_a_s": hold_a,
                        "hold_b_s": hold_b,
                    })
                finally:
                    link.close()
                with self.lock:
                    self.last_config = config
                    self.sweep_frequency = config.frequency_hz
                    self.sweep_note = (
                        f"板载 sweep：上升 {up_s:.3f} s、B 停 {hold_b:.3f} s、下降 {down_s:.3f} s、A 停 {hold_a:.3f} s。"
                    )
                self.event(
                    "update",
                    f"板载 sweep 更新：上升 {up_s:.3f} s / B 停 {hold_b:.3f} s / 下降 {down_s:.3f} s / A 停 {hold_a:.3f} s",
                )
                return self.snapshot()
            if not runner or not runner.is_alive():
                raise RuntimeError("当前没有运行中的拍动")
            previous = runner.get_config()
            config = validate_config(payload, self.pulse_min, self.pulse_max, previous)
            if config.servo != previous.servo:
                raise RuntimeError("运行中不能切换舵机通道；请先停止，再改通道重新开始")
            if config.enable_protection != previous.enable_protection:
                raise RuntimeError("运行中不能改变电流保护开关；请先停止")
            runner.update_config(config)
            with self.lock:
                self.last_config = config
            self.event("update", f"已更新为 {config.frequency_hz:g} Hz，释放 {config.release_fraction*100:.0f}%")
            return self.snapshot()

    # ---- 手动滑块 -----------------------------------------------------
    def _clear_manual_locked(self) -> None:
        """发停止并清掉手动状态；不在这里做读回确认。"""
        with self.lock:
            link = self.manual_link
            self.manual_link = None
            self.manual_active = False
        if link is not None:
            try:
                link.servo_stop(self.manual_servo, self.manual_async)
            except Exception:
                pass
            finally:
                link.close()

    def manual_set(self, payload: Any) -> dict:
        """滑块直接输出：首次 enable，之后 move。"""
        if not isinstance(payload, dict):
            raise ValueError("配置必须是 JSON 对象")
        with self.control_lock:
            with self.lock:
                if self.sweep_active or (self.runner and self.runner.is_alive()):
                    raise RuntimeError("拍动正在运行，请先停止再用手动滑块")
                active = self.manual_active
                previous_servo = self.manual_servo
            servo = _integer(payload.get("servo", previous_servo), "舵机通道")
            if servo < 0 or servo > 4:
                raise ValueError("舵机通道只能是 S0～S4")
            pulse = _integer(payload.get("pulse_us", self.manual_pulse), "PWM 脉宽")
            if not self.pulse_min <= pulse <= self.pulse_max:
                raise ValueError(f"PWM 脉宽必须在 {self.pulse_min}～{self.pulse_max} μs")
            if active and servo != previous_servo:
                raise RuntimeError("手动输出中不能切换通道；请先停止手动输出")
            action = str(payload.get("action", "move")).strip().lower()
            if action not in ("enable", "move"):
                raise ValueError("手动滑块 action 只能是 enable 或 move")
            if action == "move" and not active:
                raise RuntimeError("手动输出未使能；请先点「使能并输出」")
            if not active:
                status = self._fresh_status()
                warnings = check_board_ready(status)
                enable_protection = _bool(
                    payload.get("enable_protection"), self.last_config.enable_protection
                )
                if enable_protection:
                    _, _, protection, _ = _status_parts(status)
                    if protection.get("enabled") is not True:
                        probe = BoardLink(self.url)
                        try:
                            probe.servos({"action": "current_protection", "enabled": True})
                            status = probe.get_status()
                            self.set_board(status, "")
                        except Exception as exc:
                            warnings.append(f"开启电流保护失败：{exc}")
                        finally:
                            probe.close()
                        _, _, protection, _ = _status_parts(status)
                        if protection.get("enabled") is not True:
                            warnings.append("主板未确认开启电流保护")
                        else:
                            warnings[:] = [w for w in warnings if "软件电流保护当前关闭" not in w]
                            warnings.append("已开启主板软件电流保护")
                async_mode = status.get("control_protocol") == "dumbo_control_v1"
                link = BoardLink(self.url)
                try:
                    link.servo_enable(servo, pulse, async_mode)
                    check = link.get_status()
                    self.set_board(check, "")
                    if (check.get("servo_test") or {}).get("enabled") is False:
                        raise RuntimeError("主板未确认舵机使能")
                except Exception:
                    try:
                        link.servo_stop(servo, async_mode)
                    except Exception:
                        pass
                    link.close()
                    raise
                with self.lock:
                    self.manual_link = link
                    self.manual_active = True
                    self.manual_async = async_mode
                    self.manual_servo = servo
                    self.manual_pulse = pulse
                    self.manual_error = ""
                    self.manual_note = "；".join(warnings)
                self.event("manual", f"滑块使能 S{servo}，{pulse} μs")
            else:
                link = self.manual_link
                if link is None:
                    with self.lock:
                        self.manual_active = False
                    raise RuntimeError("手动输出状态丢失，请重新使能")
                try:
                    link.servo_move(servo, pulse, self.manual_async)
                except Exception as exc:
                    self._clear_manual_locked()
                    with self.lock:
                        self.manual_error = str(exc)
                    raise
                with self.lock:
                    self.manual_pulse = pulse
                    self.manual_error = ""
            return self.snapshot()

    def manual_stop(self) -> dict:
        with self.control_lock:
            with self.lock:
                link = self.manual_link
                servo = self.manual_servo
            sent = False
            if link is not None:
                try:
                    link.servo_stop(servo, self.manual_async)
                    sent = True
                except Exception as exc:
                    with self.lock:
                        self.manual_error = str(exc)
                finally:
                    link.close()
                with self.lock:
                    self.manual_link = None
                    self.manual_active = False
            else:
                sent = self._force_board_stop(servo)
                with self.lock:
                    self.manual_active = False
            self.event("manual", "手动滑块停止")
            status = self._refresh_after_stop()
            try:
                self._require_stopped(status, sent)
            except Exception as exc:
                with self.lock:
                    self.manual_error = str(exc)
                raise
            with self.lock:
                self.manual_error = ""
            return self.snapshot()

    def stop(self, reason: str = "手动停止") -> dict:
        with self.control_lock:
            self._clear_manual_locked()
            self._stop_sweep_locked()
            with self.lock:
                runner = self.runner
            sent = False
            if runner:
                runner.request_stop(reason)
                runner.join(3.0)
                sent = True  # runner 的 _shutdown 已尝试发送 stop
                if runner.is_alive():
                    sent = self._force_board_stop(runner.get_config().servo)
                    self.event("error", "后台线程未及时退出，已直接发送停止")
                with self.lock:
                    if self.runner is runner:
                        self.runner = None
            else:
                sent = self._force_board_stop(self.last_config.servo)
            self.event("stop", "停止命令已发送")
            status = self._refresh_after_stop()
            self._require_stopped(status, sent)
            return self.snapshot()

    def force_stop(self) -> dict:
        with self.control_lock:
            self._clear_manual_locked()
            self._stop_sweep_locked()
            with self.lock:
                runner = self.runner
            if runner:
                runner.request_stop("立即停止")
            sent = self._force_board_stop(self.last_config.servo)
            if runner:
                runner.join(1.5)
            self.event("stop", "立即停止：已直接向主板发送停止")
            status = self._refresh_after_stop()
            self._require_stopped(status, sent)
            return self.snapshot()

    def _refresh_after_stop(self) -> Optional[dict]:
        """停止后立即读回一次；返回状态或 None（读不到）。"""
        last_error = None
        for attempt in range(2):
            try:
                status = self._fresh_status()
                self.set_board(status, "")
                return status
            except Exception as exc:
                last_error = exc
                if attempt == 0:
                    time.sleep(0.15)
        self.set_board(None, str(last_error))
        return None

    def _require_stopped(self, status: Optional[dict], sent: bool) -> None:
        if status is not None:
            if status.get("servo_pwm_enabled") is True:
                raise RuntimeError("主板仍报告 PWM 输出，停止未确认；请检查主板或手动断电")
            return
        if not sent:
            raise RuntimeError("停止命令未送达主板，也无法读回状态；请人工确认")
        raise RuntimeError("停止命令已发送，但读回状态失败；请人工确认 PWM 已停止")

    def _force_board_stop(self, servo: int) -> bool:
        link = BoardLink(self.url, timeout=2.5)
        sent = False
        try:
            if self.async_control:
                try:
                    link.control("stop", {"servo": servo, "action": "stop"})
                    sent = True
                except Exception:
                    pass
            else:
                try:
                    link.servo({"action": "stop", "servo": servo})
                    sent = True
                except Exception:
                    pass
                try:
                    link.servos({"action": "stop"})
                    sent = True
                except Exception:
                    pass
        finally:
            link.close()
        return sent

    def connect(self, url: Any) -> dict:
        with self.control_lock:
            with self.lock:
                if self.manual_active:
                    raise RuntimeError("手动滑块输出中，请先停止手动输出")
            if self.is_running():
                raise RuntimeError("运行中不能切换主板，请先停止")
            normalized = normalize_url(str(url))
            with self.lock:
                self.url = normalized
                self.board = None
                self.board_error = "正在连接…"
                self.board_received = 0.0
            self.event("connect", f"切换到 {normalized}")
            # 立即尝试一次，让页面马上得到结果。
            try:
                status = self._fresh_status()
                self.set_board(status, "")
            except Exception as exc:
                self.set_board(None, str(exc))
            return self.snapshot()

    def shutdown(self) -> None:
        with self.control_lock:
            self._clear_manual_locked()
            self._stop_sweep_locked()
            with self.lock:
                runner = self.runner
            if runner:
                runner.request_stop("调试台退出")
                runner.join(2.0)
            self.monitor_stop.set()
            self.monitor.join(1.0)


# ---------------------------------------------------------------------------
# 网页
# ---------------------------------------------------------------------------
PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>腕部拍动调试</title>
<style>
:root{
  --bg:#0f1720;--panel:#17222d;--panel2:#1d2b38;--line:#2c3d4d;--text:#e7eef5;
  --muted:#91a4b5;--accent:#47d6c8;--accent2:#f0b35a;--danger:#ff6b6b;--ok:#7bd88f;
  --shadow:0 8px 24px rgba(0,0,0,.22);
}
*{box-sizing:border-box}
body{margin:0;background:linear-gradient(180deg,#0d141b,#101b25 60%,#0d141b);color:var(--text);
  font:14px/1.55 -apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif}
a{color:var(--accent)}
.wrap{max-width:1180px;margin:0 auto;padding:22px 20px 40px}
header{display:flex;align-items:flex-end;justify-content:space-between;gap:16px;margin-bottom:18px}
h1{font-size:24px;margin:0;letter-spacing:.02em}
h1 small{font-size:12px;color:var(--muted);font-weight:400;margin-left:10px}
.badge{display:inline-flex;align-items:center;gap:7px;padding:5px 10px;border-radius:999px;
  border:1px solid var(--line);background:#121c25;color:var(--muted);font-size:12px;white-space:nowrap}
.badge i{width:8px;height:8px;border-radius:50%;background:var(--muted);display:block}
.badge.ok i{background:var(--ok);box-shadow:0 0 10px var(--ok)}
.badge.bad i{background:var(--danger);box-shadow:0 0 10px var(--danger)}
.badge.warn i{background:var(--accent2);box-shadow:0 0 10px var(--accent2)}
.grid{display:grid;grid-template-columns:minmax(360px,440px) 1fr;gap:18px;align-items:start}
.panel{background:linear-gradient(180deg,var(--panel),#131e27);border:1px solid var(--line);
  border-radius:14px;box-shadow:var(--shadow);overflow:hidden}
.panel .head{display:flex;align-items:center;justify-content:space-between;gap:12px;
  padding:12px 15px;border-bottom:1px solid var(--line);background:rgba(255,255,255,.018)}
.panel .head h2{font-size:14px;margin:0;font-weight:600;letter-spacing:.02em}
.panel .body{padding:15px}
.row{display:flex;gap:10px}.row>*{flex:1}
label{display:block;font-size:12px;color:var(--muted);margin:0 0 5px}
input,select,button{font:inherit}
input,select{width:100%;padding:8px 10px;border-radius:8px;border:1px solid var(--line);
  background:#0e1820;color:var(--text);outline:none}
input:focus,select:focus{border-color:var(--accent);box-shadow:0 0 0 2px rgba(71,214,200,.14)}
input[type=range]{padding:0;height:28px;accent-color:var(--accent)}
.field{margin-bottom:11px}
.hint{font-size:11px;color:var(--muted);margin-top:4px;line-height:1.4}
button{border:1px solid var(--line);background:#1b2a36;color:var(--text);border-radius:9px;
  padding:8px 12px;cursor:pointer;transition:.15s;white-space:nowrap}
button:hover:not(:disabled){border-color:#476178;background:#223543}
button:disabled{opacity:.4;cursor:not-allowed}
button.primary{background:linear-gradient(180deg,#36c9ba,#25a99d);border-color:#36c9ba;color:#062522;font-weight:700}
button.danger{background:#3a1d22;border-color:#71313b;color:#ffb3b3}
button.ghost{background:transparent}
button.tiny{padding:4px 8px;font-size:12px;border-radius:7px}
.actions{display:flex;gap:8px;flex-wrap:wrap;margin-top:6px}
.actions button{flex:1;min-width:96px}
.presets{display:flex;gap:6px;flex-wrap:wrap;margin:2px 0 12px}
.presets button{font-size:12px;padding:5px 9px;background:#14212b}
.swap{display:flex;justify-content:center;margin:-4px 0 8px}
.swap button{padding:3px 10px;font-size:12px}
.note{font-size:11px;color:var(--muted);line-height:1.55;margin:10px 0 0}
.status{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:9px}
.kv{background:#101a22;border:1px solid #22323f;border-radius:9px;padding:8px 10px;min-height:52px}
.kv span{display:block;font-size:11px;color:var(--muted);margin-bottom:2px}
.kv b{font-size:15px;font-weight:600;font-variant-numeric:tabular-nums}
.kv b.pulse{color:var(--accent)}
.kv b.bad{color:var(--danger)}
.kv b.warn{color:var(--accent2)}
canvas{display:block;width:100%;height:250px;background:#0c151c;border-radius:10px;border:1px solid #22323f}
.legend{display:flex;gap:14px;flex-wrap:wrap;font-size:11px;color:var(--muted);margin-top:8px}
.legend i{display:inline-block;width:10px;height:3px;border-radius:2px;margin-right:5px;vertical-align:middle}
.legend .drive{background:var(--accent)}.legend .hold{background:#8caabe}.legend .holdA{background:#a08cdc}.legend .release{background:var(--accent2)}
.log{max-height:150px;overflow:auto;font:11px/1.5 ui-monospace,SFMono-Regular,Menlo,monospace;
  color:#a9bccb;background:#0c151c;border:1px solid #22323f;border-radius:9px;padding:8px 10px}
.log div{white-space:pre-wrap;border-bottom:1px dashed #1c2a35;padding:2px 0}
.log div:last-child{border-bottom:0}
.err{display:none;margin:0 0 12px;padding:9px 11px;border-radius:9px;background:#3a1d22;
  border:1px solid #71313b;color:#ffc2c2;font-size:12px;white-space:pre-wrap}
.err.show{display:block}
.warn{display:none;margin:0 0 12px;padding:9px 11px;border-radius:9px;background:#322a17;
  border:1px solid #6d5827;color:#ffe0a8;font-size:12px;white-space:pre-wrap}
.warn.show{display:block}
.footer{margin-top:18px;color:var(--muted);font-size:11px;line-height:1.6}
.manual-block{border-top:1px solid var(--line);margin:16px -15px 0;padding:15px 15px 0}
.manual-head{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:4px}
.manual-head h3{font-size:13px;margin:0;font-weight:600}
.manual-presets{margin:8px 0 4px}
.runbar{display:flex;align-items:center;gap:10px;margin-bottom:10px;padding:9px 11px;border-radius:9px;
  background:#101a22;border:1px solid #22323f}
.runbar .dot{width:9px;height:9px;border-radius:50%;background:var(--muted)}
.runbar.live .dot{background:var(--accent);box-shadow:0 0 12px var(--accent);animation:p 1s infinite}
@keyframes p{50%{opacity:.35}}
.runbar strong{font-size:13px}.runbar span{font-size:12px;color:var(--muted)}
.right{display:flex;flex-direction:column;gap:18px}
@media (max-width:900px){.grid{grid-template-columns:1fr}}
</style>
</head>
<body>
<div class="wrap">
<header>
  <div>
    <h1>腕部拍动调试 <small>单舵机 · 双端点 · 释放变速</small></h1>
    <div style="font-size:12px;color:var(--muted);margin-top:4px">直接调用主板现有 /api/servo；不烧录固件。所有角度均为 PWM 指令，不是机械角度。</div>
  </div>
  <div class="badge" id="conn-badge"><i></i><span id="conn-text">正在连接…</span></div>
</header>
<div class="err" id="err"></div>
<div class="warn" id="warn"></div>
<div class="grid">
  <section class="panel">
    <div class="head"><h2>参数</h2><span class="badge" id="board-badge"><i></i><span id="board-text">—</span></span></div>
    <div class="body">
      <div class="field">
        <label>主板地址</label>
        <div class="row"><input id="url" spellcheck="false" value="http://172.20.10.2"><button class="tiny" id="connect" style="flex:0 0 auto">连接</button></div>
      </div>
      <div class="row">
        <div class="field"><label>舵机通道</label><select id="servo"><option value="0" selected>S0（当前测试）</option><option value="1">S1</option><option value="2">S2</option><option value="3">S3</option><option value="4">S4（V1 腕部）</option></select></div>
        <div class="field"><label>拍动频率 / Hz</label><input id="frequency" type="number" min="0.02" max="5" step="0.01" value="0.5"></div>
      </div>
      <div class="row">
        <div class="field"><label>端点 A（起始/释放端）/ μs</label><input id="endpoint_a" type="number" min="500" max="2500" step="1" value="1500"></div>
        <div class="field"><label>端点 B（拍动/收起端）/ μs</label><input id="endpoint_b" type="number" min="500" max="2500" step="1" value="2200"></div>
      </div>
      <div class="hint" style="margin:-4px 0 10px">本轮 S0：中间 1500 μs，收起 2200 μs。A→B 为收起，B→A 为释放回中间。</div>
      <div class="swap"><button class="ghost" id="swap" title="交换 A/B，改变拍动方向">⇄ 交换 A / B</button></div>
      <div class="row">
        <div class="field"><label>A 端停顿（周期间）/ ms</label><input id="hold_a" type="number" min="0" max="10000" step="1" value="200"><div class="hint">回到 A 后停住；0 表示不停。</div></div>
        <div class="field"><label>B 端保持（周期中）/ ms</label><input id="hold" type="number" min="0" max="10000" step="1" value="150"><div class="hint">到 B 后停住；0 表示不停。</div></div>
      </div>
      <div class="field">
        <label>释放阶段占有效时间 <b id="release-label" style="color:var(--accent2)">50%</b></label>
        <input id="release" type="range" min="5" max="95" step="1" value="67">
        <div class="hint" id="release-hint">去掉 B 端保持后，释放占剩余时间的比例。数值越大，释放越慢。</div>
        <div class="row" style="margin-top:8px">
          <div class="field"><label>下降/上升时间比</label><input id="slope_ratio" type="number" min="0.05" max="20" step="0.01" value="2.03"></div>
          <div class="field" style="display:flex;align-items:flex-end"><span class="hint" id="slope-note">1 = 上下等斜率</span></div>
        </div>
      </div>
      <div class="row">
        <div class="field"><label>速度曲线</label><select id="easing"><option value="linear">直线（恒速）</option><option value="sine">正弦（缓起缓停）</option><option value="smooth">平滑 S 曲线</option></select></div>
        <div class="field"><label>最长运行 / s</label><input id="auto_stop" type="number" min="0" max="600" step="0.5" value="30"><div class="hint">0 = 不限，仍可手动停止</div></div>
      </div>
      <div class="row">
        <div class="field"><label>停止电流 / A</label><input id="max_current" type="number" min="0.1" max="3.5" step="0.1" value="2.5"><div class="hint">主机侧监测，超过即停</div></div>
        <div class="field" style="display:flex;align-items:flex-end;padding-bottom:2px"><label style="display:flex;gap:7px;align-items:center;color:var(--text);margin:0"><input id="protection" type="checkbox" checked style="width:auto">开启主板软件电流保护</label></div>
      </div>
      <div class="presets">
        <button data-preset="sym">对称 1 Hz</button>
        <button data-preset="wrist">腕部快收慢展</button>
        <button data-preset="slow_release">快拍慢放</button>
        <button data-preset="fast_release">慢拍快放</button>
        <button data-preset="small">小行程</button>
      </div>
      <div class="actions">
        <button class="primary" id="start">开始拍动</button>
        <button class="danger" id="stop">停止</button>
      </div>
      <div class="actions" style="margin-top:8px">
        <button class="ghost" id="apply" disabled>应用当前参数</button>
        <button class="ghost" id="estop">立即停止（含板载组）</button>
      </div>
      <label style="display:flex;gap:7px;align-items:center;color:var(--muted);margin:10px 0 0;font-size:12px">
        <input id="follow" type="checkbox" checked style="width:auto"> 运行中修改参数时自动下发
      </label>
      <p class="note">开始前会检查主板上是否已有 PWM、保护锁定、记录/标定状态和供电。停止由本页或主板执行；页面关闭时只停止本页发起的拍动。</p>
      <div class="manual-block">
        <div class="manual-head">
          <h3>手动滑块 · 直接输出 PWM</h3>
          <span class="badge" id="manual-badge"><i></i><span id="manual-badge-text">未使能</span></span>
        </div>
        <p class="note">用上面的通道选择。首次点「使能并输出」会做和拍动相同的检查；之后拖动滑块直接发 move，不再重复检查。</p>
        <div class="row">
          <div class="field"><label>PWM / μs</label><input id="manual-pulse" type="number" min="500" max="2500" step="1" value="1500"></div>
          <div class="field" style="display:flex;align-items:flex-end"><button class="primary" id="manual-enable" style="width:100%">使能并输出</button></div>
        </div>
        <input id="manual-slider" type="range" min="500" max="2500" step="1" value="1500">
        <div class="presets manual-presets">
          <button data-manual-pulse="1500">中间 1500 μs</button>
          <button data-manual-pulse="2200">收起 2200 μs</button>
        </div>
        <div class="hint" id="manual-hint">S0 · 1500 μs；未使能。</div>
        <div class="actions"><button class="danger" id="manual-stop" disabled>停止手动输出</button></div>
      </div>
    </div>
  </section>

  <div class="right">
    <section class="panel">
      <div class="head"><h2>波形预览</h2><span class="badge" id="run-badge"><i></i><span id="run-text">待机</span></span></div>
      <div class="body">
        <div class="runbar" id="runbar"><span class="dot"></span><strong id="run-main">未运行</strong><span id="run-sub">—</span></div>
        <canvas id="canvas"></canvas>
        <div class="legend">
          <span><i class="drive"></i>拍动 A→B</span>
          <span><i class="holdA"></i>A 端停顿</span>
          <span><i class="hold"></i>B 端保持</span>
          <span><i class="release"></i>释放 B→A</span>
          <span id="timing-text">—</span>
        </div>
      </div>
    </section>

    <section class="panel">
      <div class="head"><h2>主板状态</h2><span class="badge" id="prot-badge"><i></i><span id="prot-text">—</span></span></div>
      <div class="body">
        <div class="status">
          <div class="kv"><span>固件 / 设备</span><b id="s-version">—</b></div>
          <div class="kv"><span>PWM 输出</span><b id="s-pwm">—</b></div>
          <div class="kv"><span>本路目标 / 回读</span><b id="s-pulse" class="pulse">—</b></div>
          <div class="kv"><span>本路电流</span><b id="s-current">—</b></div>
          <div class="kv"><span>母线电压</span><b id="s-voltage">—</b></div>
          <div class="kv"><span>指令发送速率</span><b id="s-rate">—</b></div>
          <div class="kv"><span>最大发送间隔</span><b id="s-interval">—</b></div>
          <div class="kv"><span>软件电流门限</span><b id="s-limit">—</b></div>
        </div>
        <p class="note" id="status-note">等待主板数据。</p>
      </div>
    </section>

    <section class="panel">
      <div class="head"><h2>事件</h2><span class="badge">本地</span></div>
      <div class="body"><div class="log" id="log"></div></div>
    </section>
  </div>
</div>
<div class="footer">
  <div>本工具只做单路 PWM 指令调试：没有角度反馈，不能把脉宽当作真实腕角；没有电流/温度标定，不替代堵转或水下验收。</div>
  <div>默认 50 Hz 发送；实际速率受 Wi-Fi 与主板 HTTP 影响。需要更平滑的高频波形时，应改用板载发生器。</div>
</div>
</div>
<script>
window.addEventListener('error',function(e){window.__wristError=(e.message||'error')+' @'+(e.filename||'')+':'+(e.lineno||'');var el=document.getElementById('err');if(el){el.textContent='页面脚本错误：'+window.__wristError;el.className='err show';}document.title='JSERR '+window.__wristError;});
window.addEventListener('unhandledrejection',function(e){window.__wristError='promise: '+(e.reason&&e.reason.message||e.reason);var el=document.getElementById('err');if(el){el.textContent='页面脚本错误：'+window.__wristError;el.className='err show';}document.title='JSERR '+window.__wristError;});
</script>
<script>
"use strict";
let state=null, dirty=false, applying=false, applyTimer=null, flash="";
let manualTouched=false, manualTimer=null, manualInFlight=false;
const $=id=>document.getElementById(id);
const cfgFields=["servo","frequency","endpoint_a","endpoint_b","hold","hold_a","release","slope_ratio","easing","auto_stop","max_current","protection"];
function num(id){return Number($(id).value)}
function readConfig(){
  return {
    servo:num("servo"), frequency_hz:num("frequency"),
    endpoint_a_us:num("endpoint_a"), endpoint_b_us:num("endpoint_b"),
    hold_ms:num("hold"), hold_a_ms:num("hold_a"), release_pct:num("release"), slope_ratio:num("slope_ratio"), easing:$("easing").value,
    auto_stop_s:num("auto_stop"), max_current_a:num("max_current"),
    enable_protection:$("protection").checked
  };
}
function writeConfig(c){
  if(!c)return;
  $("servo").value=String(c.servo);
  $("frequency").value=c.frequency_hz;
  $("endpoint_a").value=c.endpoint_a_us;
  $("endpoint_b").value=c.endpoint_b_us;
  $("hold").value=Math.round((c.hold_s||0)*1000);
  $("hold_a").value=Math.round((c.hold_a_s||0)*1000);
  $("release").value=Math.round(c.release_fraction*100);
  const ratio=Number.isFinite(c.slope_ratio)?c.slope_ratio:c.release_fraction/(1-c.release_fraction);
  $("slope_ratio").value=Number.isFinite(ratio)?ratio.toFixed(2):"1";
  $("easing").value=c.easing||"linear";
  $("auto_stop").value=c.auto_stop_s;
  $("max_current").value=c.max_current_a;
  $("protection").checked=c.enable_protection!==false;
  releaseLabel();
}
function releaseLabel(){
  const pct=num("release");
  $("release-label").textContent=pct+"%";
  const freq=num("frequency"), rel=pct/100, ratio=(1-rel)/rel;
  const speed=ratio>=1?`释放速度约为拍动的 ${(1/ratio).toFixed(2)} 倍`:`释放速度约为拍动的 ${ratio.toFixed(2)} 倍`;
  if(!Number.isFinite(freq)||freq<=0){$("release-hint").textContent=`拍动 ${100-pct}% / 释放 ${pct}%；${speed}。`;return}
  const period=1/freq;
  const holdB=Math.min(period*.8,Math.max(0,num("hold")/1000));
  const holdA=Math.min(Math.max(0,period*.8-holdB),Math.max(0,num("hold_a")/1000));
  const active=period-holdA-holdB;
  const slopeRatio=rel/(1-rel);
  $("slope_ratio").value=slopeRatio.toFixed(2);
  const upMs=active*(1-rel)*1000, downMs=active*rel*1000;
  const delta=Math.abs(num("endpoint_b")-num("endpoint_a"));
  $("slope-note").textContent=`1 = 等斜率；上升 ${fmt(delta/(upMs/1000),0)} μs/s / 下降 ${fmt(delta/(downMs/1000),0)} μs/s`;
  $("release-hint").textContent=`A 停 ${fmt(holdA*1000,0)} ms；上升 ${fmt(upMs,0)} ms；B 停 ${fmt(holdB*1000,0)} ms；下降 ${fmt(downMs,0)} ms；${speed}。`;
}
function slopeFromRatio(){
  let ratio=Number($("slope_ratio").value);
  if(!Number.isFinite(ratio)||ratio<0.05)ratio=0.05;
  ratio=Math.min(20,ratio);
  const pct=Math.round(ratio/(1+ratio)*100);
  $("release").value=Math.max(5,Math.min(95,pct));
  releaseLabel();dirty=true;draw();scheduleApply();
}
function fmt(v,n=1){return Number.isFinite(v)?v.toFixed(n):"—"}
function setText(id,text,cls){const e=$(id);if(!e)return;e.textContent=text;if(cls!==undefined)e.className=cls}
function showError(text){$("err").textContent=text||"";$("err").className="err"+(text?" show":"")}
function showWarn(text){$("warn").textContent=text||"";$("warn").className="warn"+(text?" show":"")}
async function api(path,body){
  const opt=body===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)};
  const r=await fetch(path,opt);
  let data=null;try{data=await r.json()}catch(e){}
  if(!r.ok||!data||data.ok===false)throw Error((data&&(data.error||data.message))||`HTTP ${r.status}`);
  return data;
}
async function refresh(){
  try{
    const next=await api("/api/state");
    const wasRunning=state&&state.running;
    state=next;
    if(document.activeElement!==$("url"))$("url").value=state.url;
    if(!dirty)writeConfig(state.config);
    if(!manualTouched&&state.manual&&Number.isFinite(state.manual.pulse_us))manualSetValue(state.manual.pulse_us,false);
    render();
    showError("");
    if(wasRunning&&!state.running&&state.run&&state.run.reason)flash=`已停止：${state.run.reason}`;
  }catch(e){showError("本地调试服务连接失败："+e.message)}
}
function render(){
  if(!state)return;
  const b=state.board||{}, live=b.connected===true, run=state.run, m=state.manual||{};
  const asyncBoard=b.control_protocol==="dumbo_control_v1";
  const linkWarn=b.warning||"";
  $("conn-badge").className="badge "+(live?(linkWarn?"warn":"ok"):"bad");
  $("conn-text").textContent=live?(linkWarn?`信号不稳 · ${b.device_id||""}`.trim():`已连接 ${b.device_id||""}`.trim()):(b.error||"未连接");
  $("board-badge").className="badge "+(live?"ok":"bad");
  $("board-text").textContent=live?(b.version||"主板在线"):"离线";
  $("start").disabled=!live||state.running||m.active;
  setText("start",m.active?"先停止手动输出":"开始拍动");
  $("start").title=m.active?"手动滑块正在输出；先点「停止手动输出」，再开始拍动": "";
  $("stop").disabled=!state.running&&!live&&!m.active;
  $("apply").disabled=!state.running;
  $("connect").disabled=state.running||m.active;
  $("servo").disabled=state.running||m.active;
  $("endpoint_a").disabled=state.running;
  $("endpoint_b").disabled=state.running;
  $("easing").disabled=asyncBoard;
  $("protection").disabled=state.running||m.active;
  $("manual-enable").disabled=!live||state.running||m.active;
  $("manual-stop").disabled=!m.active;
  $("manual-slider").disabled=state.running;
  $("manual-pulse").disabled=state.running;
  $("manual-badge").className="badge "+(m.active?"ok":m.error?"bad":"");
  $("manual-badge-text").textContent=m.active?"输出中":m.error?"错误":"未使能";
  if(m.active&&!manualTouched)manualSetValue(m.pulse_us,false);
  manualHint();
  $("run-badge").className="badge "+(state.running?"ok":"");
  $("run-text").textContent=state.running?"运行中":"待机";
  $("runbar").className="runbar"+(state.running?" live":"");
  if(state.running&&run){
    $("run-main").textContent=`S${state.config.servo} · ${fmt(run.elapsed_s,1)} s`;
    const rem=run.remaining_s;
    if(state.sweep&&state.sweep.active){
      $("run-sub").textContent=`板载 sweep · ${fmt(state.sweep.frequency_hz,2)} Hz · ${state.sweep.pulse_us} μs`+(rem==null?"":" · 剩余 "+fmt(rem,0)+" s");
    }else{
      $("run-sub").textContent=`${fmt(state.config.frequency_hz,2)} Hz · ${run.pulse_us} μs · ${run.sent} 条`+(rem==null?"":" · 剩余 "+fmt(rem,0)+" s");
    }
  }else{
    $("run-main").textContent="未运行";
    $("run-sub").textContent=flash||"参数修改后点“开始拍动”";
    flash="";
  }
  const st=b.servo_test||{}, prot=b.protection||{}, p=b.power||{};
  setText("s-version",live?`${b.version||"—"} / ${b.device_id||"—"}`:"—");
  setText("s-pwm",b.servo_pwm_enabled===true?"输出中":b.servo_pwm_enabled===false?"已停止":"—",b.servo_pwm_enabled===true?"pulse":"");
  const pulse=run&&state.running?run.pulse_us:(m.active?m.pulse_us:st.pulse_us);
  const readback=Number.isFinite(st.pulse_us)?st.pulse_us:null;
  setText("s-pulse",Number.isFinite(pulse)?`${pulse}${readback!=null?` / ${readback}`:""} μs`:"—","pulse");
  const row=(b.channels||[]).find(x=>x.servo===state.config.servo)||{};
  const current=row.current_a;
  setText("s-current",Number.isFinite(current)?`${current.toFixed(3)} A`:"—",Math.abs(current||0)>state.config.max_current_a?"bad":"");
  let volt="—";
  if(p.mode==="external_supply"&&p.supply_valid)volt=`${fmt(p.pack_v,2)} V（外接）`;
  else if(p.battery_valid)volt=`${fmt(p.cell1_v,3)} / ${fmt(p.cell2_v,3)} V`;
  else if(Number.isFinite(p.pack_v)&&p.pack_v>0)volt=`${fmt(p.pack_v,2)} V（未校验）`;
  setText("s-voltage",volt);
  setText("s-rate",state.sweep&&state.sweep.active?"板载":run?`${fmt(run.rate_hz,1)} Hz`:"—");
  setText("s-interval",state.sweep&&state.sweep.active?"—":run?`${fmt(run.interval_max_ms,1)} ms`:"—");
  setText("s-limit",Number.isFinite(st.current_limit_a)?`${fmt(st.current_limit_a,2)} A`:"—");
  const pEnabled=prot.enabled===true;
  $("prot-badge").className="badge "+(prot.latched?"bad":pEnabled?"ok":"");
  $("prot-text").textContent=prot.latched?"保护锁定":pEnabled?"电流保护开":"电流保护关";
  let note=linkWarn?`主板响应延迟：${linkWarn}。仍保留最近状态，命令可能变慢或失败。`:"";
  if(!live)note=b.error||"主板未连接。可以先调参数和看波形，但不能开始。";
  else if(prot.latched)note="保护已锁定："+(prot.reason||"未知")+"；需要先排除故障并复位。";
  else if(prot.enabled!==true)note="主板软件电流保护当前关闭；建议勾选后开始。";
  else if(st.locked_out)note="舵机接口处于锁定状态。";
  else note=`${linkWarn?`主板响应延迟：${linkWarn}。`:""}舵机接口 ${st.ready===false?"未就绪":"就绪"}，最近状态 ${st.reason||"—"}。`;
  const warnings=[];if(run&&run.warnings)warnings.push(...run.warnings);if(!pEnabled)warnings.push("电流保护关闭");
  if(m.active)warnings.push("手动滑块输出中；先停止手动输出，才开始拍动");
  if(asyncBoard)warnings.push("新板板载 sweep：释放占比控制上下斜率；B 端保持/速度曲线不生效");
  showWarn([...new Set(warnings)].join(" · "));
  $("status-note").textContent=note;
  $("log").innerHTML=(state.events||[]).map(e=>`<div>[${e.time}] ${esc(e.message)}</div>`).join("")||"<div>暂无事件</div>";
  draw();
}
function esc(s){return String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
function draw(){
  const canvas=$("canvas");if(!canvas)return;
  const dpr=window.devicePixelRatio||1, rect=canvas.getBoundingClientRect();
  const w=Math.max(320,rect.width), h=250;
  if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)){canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr)}
  const ctx=canvas.getContext("2d");ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  const asyncBoard=state?.board?.control_protocol==="dumbo_control_v1";
  const c={servo:num("servo"),frequency_hz:num("frequency"),endpoint_a_us:num("endpoint_a"),endpoint_b_us:num("endpoint_b"),release_fraction:num("release")/100,hold_a_s:num("hold_a")/1000,hold_b_s:num("hold")/1000,easing:asyncBoard?"linear":$("easing").value};
  if(!Number.isFinite(c.frequency_hz)||c.frequency_hz<=0||!Number.isFinite(c.endpoint_a_us)||!Number.isFinite(c.endpoint_b_us))return;
  const period=1/c.frequency_hz, pad={l:48,r:14,t:18,b:28};
  let holdBFrac=Math.min(.8,Math.max(0,c.hold_b_s*c.frequency_hz));
  let holdAFrac=Math.min(Math.max(0,.8-holdBFrac),Math.max(0,c.hold_a_s*c.frequency_hz));
  const activeFrac=1-holdAFrac-holdBFrac, driveFrac=activeFrac*(1-c.release_fraction), releaseFrac=activeFrac*c.release_fraction;
  const aEnd=holdAFrac, driveEnd=aEnd+driveFrac, bEnd=driveEnd+holdBFrac, releaseStart=bEnd;
  const driveMs=driveFrac*period*1000, holdAMs=holdAFrac*period*1000, holdBMs=holdBFrac*period*1000, releaseMs=releaseFrac*period*1000;
  const delta=Math.abs(c.endpoint_b_us-c.endpoint_a_us);
  const speedDrive=delta/(driveMs/1000), speedRelease=delta/(releaseMs/1000);
  $("timing-text").textContent=`周期 ${fmt(period*1000,0)} ms · A 停 ${fmt(holdAMs,0)} ms · 上升 ${fmt(driveMs,0)} ms（${fmt(speedDrive,0)} μs/s）· B 停 ${fmt(holdBMs,0)} ms · 下降 ${fmt(releaseMs,0)} ms（${fmt(speedRelease,0)} μs/s）`;
  const plotW=w-pad.l-pad.r, plotH=h-pad.t-pad.b;
  const lo=Math.min(c.endpoint_a_us,c.endpoint_b_us), hi=Math.max(c.endpoint_a_us,c.endpoint_b_us), span=Math.max(20,hi-lo);
  const y0=lo-span*.18, y1=hi+span*.18;
  const X=t=>pad.l+plotW*(t/(period*2.2));
  const Y=p=>pad.t+plotH*(1-(p-y0)/(y1-y0));
  ctx.strokeStyle="#1d2c38";ctx.lineWidth=1;ctx.font="11px ui-monospace,Menlo,monospace";ctx.fillStyle="#6f8597";
  for(let i=0;i<=4;i++){const y=pad.t+plotH*i/4;ctx.beginPath();ctx.moveTo(pad.l,y);ctx.lineTo(w-pad.r,y);ctx.stroke();ctx.fillText(Math.round(y1-(y1-y0)*i/4)+"",6,y+4)}
  for(let i=0;i<=4;i++){const t=period*2.2*i/4;const x=X(t);ctx.beginPath();ctx.moveTo(x,pad.t);ctx.lineTo(x,h-pad.b);ctx.stroke();ctx.fillText(t.toFixed(2)+"s",x-12,h-9)}
  // A 停 / B 停 / 释放阶段底色
  for(let k=0;k<3;k++){
    const a0=k*period, a1=k*period+holdAFrac*period;
    ctx.fillStyle="rgba(160,140,220,.10)";ctx.fillRect(X(a0),pad.t,X(a1)-X(a0),plotH);
    const b0=k*period+driveEnd*period, b1=k*period+bEnd*period;
    ctx.fillStyle="rgba(140,170,190,.10)";ctx.fillRect(X(b0),pad.t,X(b1)-X(b0),plotH);
    const r0=k*period+releaseStart*period, r1=k*period+period;
    ctx.fillStyle="rgba(240,179,90,.08)";ctx.fillRect(X(r0),pad.t,X(r1)-X(r0),plotH);
  }
  // A/B 虚线
  ctx.setLineDash([4,4]);ctx.strokeStyle="rgba(71,214,200,.4)";
  for(const p of [c.endpoint_a_us,c.endpoint_b_us]){ctx.beginPath();ctx.moveTo(pad.l,Y(p));ctx.lineTo(w-pad.r,Y(p));ctx.stroke()}
  ctx.setLineDash([]);
  // 波形
  ctx.beginPath();ctx.strokeStyle="#47d6c8";ctx.lineWidth=2.2;
  const total=period*2.2, steps=Math.max(300,Math.round(plotW));
  for(let i=0;i<=steps;i++){
    const t=total*i/steps, phase=(t/period)%1;
    let v;
    if(phase<holdAFrac){v=0}
    else if(phase<driveEnd){const p=(phase-holdAFrac)/Math.max(1e-9,driveFrac);v=easeJs(p,c.easing)}
    else if(phase<bEnd){v=1}
    else{const p=(phase-releaseStart)/Math.max(1e-9,releaseFrac);v=1-easeJs(p,c.easing)}
    const p=c.endpoint_a_us+(c.endpoint_b_us-c.endpoint_a_us)*v;
    i?ctx.lineTo(X(t),Y(p)):ctx.moveTo(X(t),Y(p));
  }
  ctx.stroke();
  // 运行点
  if(state&&state.running&&state.run&&!(state.sweep&&state.sweep.active)){
    const t=(Number.isFinite(state.run.phase)?state.run.phase:0)*period;
    const p=state.run.pulse_us;
    ctx.fillStyle="#fff";ctx.beginPath();ctx.arc(X(t),Y(p),4,0,Math.PI*2);ctx.fill();
    ctx.strokeStyle="rgba(255,255,255,.4)";ctx.beginPath();ctx.moveTo(X(t),pad.t);ctx.lineTo(X(t),h-pad.b);ctx.stroke();
  }
  ctx.fillStyle="#91a4b5";ctx.font="11px -apple-system,PingFang SC,sans-serif";
  ctx.fillText(`A ${c.endpoint_a_us} μs`,pad.l+3,Y(c.endpoint_a_us)-6);
  ctx.fillText(`B ${c.endpoint_b_us} μs`,pad.l+3,Y(c.endpoint_b_us)+14);
}
function easeJs(p,kind){p=Math.min(1,Math.max(0,p));if(kind==="sine")return .5-.5*Math.cos(Math.PI*p);if(kind==="smooth")return p*p*(3-2*p);return p}
async function start(){
  try{
    showError("");
    const s=await api("/api/start",readConfig());
    state=s;dirty=false;render();
  }catch(e){showError(e.message)}
}
async function stop(){try{const s=await api("/api/stop",{});state=s;render()}catch(e){showError(e.message)}}
async function estop(){try{const s=await api("/api/estop",{});state=s;render()}catch(e){showError(e.message)}}
async function apply(){
  if(!state||!state.running)return;
  try{applying=true;const s=await api("/api/update",readConfig());state=s;dirty=false;render()}
  catch(e){showError(e.message)}
  finally{applying=false}
}
function scheduleApply(){
  dirty=true;
  clearTimeout(applyTimer);
  applyTimer=setTimeout(()=>{if(state&&state.running&&$("follow").checked&&!applying)apply()},260);
}
function manualLimits(){return [state?.limits?.pulse_min??500, state?.limits?.pulse_max??2500]}
function manualPulse(){return num("manual-pulse")}
function manualSetValue(value, touched=true){
  const [lo,hi]=manualLimits(); let v=Number(value);
  if(!Number.isFinite(v))v=lo; v=Math.max(lo,Math.min(hi,Math.round(v)));
  $("manual-slider").value=v; $("manual-pulse").value=v;
  if(touched)manualTouched=true;
  manualHint();
}
function manualFromSlider(){
  const v=Number($("manual-slider").value);
  $("manual-pulse").value=v; manualTouched=true; manualHint(); manualSchedule();
}
function manualFromNumber(){
  const v=Number($("manual-pulse").value);
  if(Number.isFinite(v)){const [lo,hi]=manualLimits();if(v>=lo&&v<=hi)$("manual-slider").value=v;}
  manualTouched=true; manualHint(); manualSchedule();
}
function manualClampNumber(){
  const [lo,hi]=manualLimits(); let v=Number($("manual-pulse").value);
  if(!Number.isFinite(v))v=lo; manualSetValue(Math.max(lo,Math.min(hi,v)));
}
function manualHint(){
  const m=state?.manual||{}, [lo,hi]=manualLimits(), v=manualPulse();
  if(m.error){$("manual-hint").textContent=`错误：${m.error}`;return}
  if(state?.running){$("manual-hint").textContent="拍动运行中；先停止拍动，再用手动滑块。";return}
  if(m.active){$("manual-hint").textContent=`S${m.servo} · ${m.pulse_us} μs 输出中${state?.board?.control_protocol==="dumbo_control_v1"?"（新板异步控制，约 0.3 s/次）":""}；拖动滑块直接改。${m.note?" "+m.note:""}`;return}
  if(!Number.isFinite(v)||v<lo||v>hi){$("manual-hint").textContent=`请输入 ${lo}～${hi} μs。`;return}
  $("manual-hint").textContent=`S${num("servo")} · ${v} μs；未使能。`;
}
function manualPayload(action){return {action:action,servo:num("servo"),pulse_us:manualPulse(),enable_protection:$("protection").checked}}
async function manualEnable(){
  try{
    showError("");
    const [lo,hi]=manualLimits(), v=manualPulse();
    if(!Number.isFinite(v)||v<lo||v>hi)throw Error(`PWM 脉宽必须在 ${lo}～${hi} μs`);
    const s=await api("/api/manual",manualPayload("enable"));
    state=s;manualTouched=false;render();
  }catch(e){showError(e.message)}
}
function manualSchedule(){
  if(!(state?.manual?.active))return;
  clearTimeout(manualTimer);manualTimer=setTimeout(manualFlush,40);
}
async function manualFlush(){
  if(manualInFlight||!(state?.manual?.active))return;
  manualInFlight=true;
  try{const s=await api("/api/manual",manualPayload("move"));state=s;render();}
  catch(e){showError(e.message)}
  finally{manualInFlight=false;}
}
async function manualStop(){
  clearTimeout(manualTimer);manualTimer=null;
  try{const s=await api("/api/manual/stop",{});state=s;render();}
  catch(e){showError(e.message)}
}
function preset(name){
  const map={
    sym:{frequency:1,endpoint_a:1500,endpoint_b:2200,hold:0,release:50,easing:"sine"},
    wrist:{frequency:0.526,endpoint_a:1500,endpoint_b:2200,hold:150,release:80,easing:"linear"},
    slow_release:{frequency:0.5,endpoint_a:1500,endpoint_b:2200,hold:150,release:67,easing:"linear"},
    fast_release:{frequency:0.5,endpoint_a:1500,endpoint_b:2200,hold:0,release:33,easing:"linear"},
    small:{frequency:0.5,endpoint_a:1480,endpoint_b:1520,hold:0,release:50,easing:"sine"}
  }[name];if(!map)return;
  for(const [k,v] of Object.entries(map))$(k).value=v;
  releaseLabel();dirty=true;draw();scheduleApply();
}
for(const id of cfgFields){
  const e=$(id);
  e.addEventListener("input",()=>{if(id==="release")releaseLabel();dirty=true;draw();scheduleApply()});
  e.addEventListener("change",()=>{dirty=true;draw();scheduleApply()});
}
for(const b of document.querySelectorAll("[data-preset]"))b.onclick=()=>preset(b.dataset.preset);
$("swap").onclick=()=>{const a=$("endpoint_a").value;$("endpoint_a").value=$("endpoint_b").value;$("endpoint_b").value=a;dirty=true;draw();scheduleApply()};
$("connect").onclick=async()=>{try{showError("");const s=await api("/api/connect",{url:$("url").value});state=s;dirty=false;render()}catch(e){showError(e.message)}};
$("start").onclick=start;$("stop").onclick=stop;$("estop").onclick=estop;$("apply").onclick=apply;
$("manual-slider").oninput=manualFromSlider;$("manual-pulse").oninput=manualFromNumber;
$("slope_ratio").oninput=slopeFromRatio;
$("manual-pulse").onchange=manualClampNumber;
$("manual-enable").onclick=manualEnable;$("manual-stop").onclick=manualStop;
for(const b of document.querySelectorAll("[data-manual-pulse]"))b.onclick=()=>{manualSetValue(Number(b.dataset.manualPulse));manualSchedule();};
window.addEventListener("pagehide",()=>{
  if(state&&state.running)navigator.sendBeacon("/api/stop",new Blob([JSON.stringify({})],{type:"application/json"}));
  if(state&&state.manual&&state.manual.active)navigator.sendBeacon("/api/manual/stop",new Blob([JSON.stringify({})],{type:"application/json"}));
});
setInterval(refresh,250);refresh();
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    server_version = "WristFlapDebug/" + APP_VERSION

    def log_message(self, fmt: str, *args: Any) -> None:
        return

    @property
    def app(self) -> App:
        return self.server.app  # type: ignore[attr-defined]

    def _send_json(self, status: int, payload: dict) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except BrokenPipeError:
            pass

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0 or length > 65536:
            raise ValueError("请求体为空或过大")
        raw = self.rfile.read(length)
        try:
            payload = json.loads(raw.decode("utf-8"))
        except Exception:
            raise ValueError("请求体不是合法 JSON")
        if not isinstance(payload, dict):
            raise ValueError("请求体必须是 JSON 对象")
        return payload

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]
        if path == "/":
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except BrokenPipeError:
                pass
        elif path == "/api/state":
            self._send_json(200, self.app.snapshot())
        elif path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
        else:
            self._send_json(404, {"ok": False, "error": "未知路径"})

    def do_POST(self) -> None:
        path = self.path.split("?", 1)[0]
        try:
            # sendBeacon 可能没有正文；停止命令不依赖参数。
            length = int(self.headers.get("Content-Length") or 0)
            if path in ("/api/stop", "/api/manual/stop") and length <= 0:
                payload = {}
            else:
                payload = self._read_json()
            if path == "/api/start":
                self._send_json(200, self.app.start(payload))
            elif path == "/api/update":
                self._send_json(200, self.app.update(payload))
            elif path == "/api/manual":
                self._send_json(200, self.app.manual_set(payload))
            elif path == "/api/manual/stop":
                self._send_json(200, self.app.manual_stop())
            elif path == "/api/stop":
                self._send_json(200, self.app.stop(str(payload.get("reason") or "手动停止")))
            elif path == "/api/estop":
                self._send_json(200, self.app.force_stop())
            elif path == "/api/connect":
                self._send_json(200, self.app.connect(str(payload.get("url") or "")))
            else:
                self._send_json(404, {"ok": False, "error": "未知路径"})
        except BoardError as exc:
            self._send_json(502, {"ok": False, "error": str(exc)})
        except ConnectionError as exc:
            self._send_json(502, {"ok": False, "error": str(exc)})
        except (ValueError, RuntimeError) as exc:
            self._send_json(409 if isinstance(exc, RuntimeError) else 400, {"ok": False, "error": str(exc)})
        except Exception as exc:  # pragma: no cover - 仅作为最后兜底
            self._send_json(500, {"ok": False, "error": f"内部错误：{exc}"})


class AppServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address: Tuple[str, int], handler: Any, app: App):
        super().__init__(address, handler)
        self.app = app


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="腕部单舵机拍动调试台")
    parser.add_argument("--url", default=DEFAULT_URL, help="主板地址，默认 %(default)s")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="本机网页端口，默认 %(default)s")
    parser.add_argument("--host", default="127.0.0.1", help="本机监听地址，默认仅本机")
    parser.add_argument("--open", action="store_true", help="启动后打开浏览器")
    parser.add_argument("--no-log", action="store_true", help="不写 outputs 记录")
    parser.add_argument("--log-root", type=Path, help="记录根目录，默认工程 outputs/")
    parser.add_argument("--pulse-min", type=int, default=DEFAULT_PULSE_MIN, help="允许的最小脉宽 μs")
    parser.add_argument("--pulse-max", type=int, default=DEFAULT_PULSE_MAX, help="允许的最大脉宽 μs")
    parser.add_argument("--tick-hz", type=float, default=DEFAULT_TICK_HZ, help="主机发送频率，默认 50 Hz")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        url = normalize_url(args.url)
        if not 0 <= args.port <= 65535:
            raise ValueError("端口必须在 0～65535")
        if args.pulse_min >= args.pulse_max:
            raise ValueError("--pulse-min 必须小于 --pulse-max")
        app = App(
            url,
            tick_hz=args.tick_hz,
            pulse_min=args.pulse_min,
            pulse_max=args.pulse_max,
            log_root=args.log_root,
            log_enabled=not args.no_log,
        )
    except ValueError as exc:
        parser.error(str(exc))
        return 2
    try:
        server = AppServer((args.host, args.port), Handler, app)
    except OSError as exc:
        app.shutdown()
        print(f"无法监听 {args.host}:{args.port}：{exc}", file=sys.stderr)
        return 2
    host, port = server.server_address[:2]
    display_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    url_text = f"http://{display_host}:{port}/"
    print(f"{APP_TITLE} {APP_VERSION}")
    print(f"  主板: {url}")
    print(f"  网页: {url_text}")
    print("  停止: Ctrl+C；所有 PWM 会由本工具发送 stop。")
    if args.open:
        threading.Timer(0.4, lambda: webbrowser.open(url_text)).start()

    def _signal(_signum: int, _frame: Any) -> None:
        # serve_forever 必须在另一个线程调用 shutdown，否则信号处理会卡住。
        threading.Thread(target=server.shutdown, name="shutdown", daemon=True).start()

    try:
        signal.signal(signal.SIGINT, _signal)
        signal.signal(signal.SIGTERM, _signal)
    except ValueError:
        pass

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        app.shutdown()
        server.server_close()
        print("\n已停止。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
