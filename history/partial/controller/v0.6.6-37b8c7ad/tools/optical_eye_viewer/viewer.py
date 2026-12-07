"""Local live viewer and bounded LED test station for the optical eyes.

Routine optical acquisition uses the standard library; fusion uses NumPy.
Routine acquisition uses GET requests; all
display controls and CSV export stay on this computer. Only an explicit local
test start/stop requests the bounded LED bench routine; page loads are read-only.
"""
from __future__ import annotations

import argparse
import csv
import copy
import http.client
import io
import ipaddress
import json
import math
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import webbrowser
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from optical_codes import decode as decode_codes
from optical_codes import config_from_led
from optical_geometry import estimate_position
from trial_manager import TrialManager
from tracking_filter import TrackingFilter
from fusion_runtime import FusionRuntime

APP_ID = "dumbo-optical-eye-viewer-v1"
ROOT = Path(__file__).resolve().parent
SETTINGS = Path.home() / ".cache/dumbo-controller/eye-viewer.json"
CHANNELS_ABCD = (1, 0, 3, 2)
KEEP_US = 600_000_000
CODE_WINDOW_S = 4.0
CODE_STALE_S = 1.5


def board_url(value: str) -> str:
    value = value.strip()
    if "://" not in value:
        value = "http://" + value
    parsed = urllib.parse.urlsplit(value)
    if parsed.scheme != "http" or parsed.username or parsed.password:
        raise ValueError("请输入主板的局域网 HTTP 地址")
    if parsed.path not in ("", "/") or parsed.query or parsed.fragment:
        raise ValueError("地址只需填写 IP，例如 172.20.10.11")
    address = ipaddress.ip_address(parsed.hostname or "")
    if address.version != 4 or not address.is_private or address.is_unspecified or address.is_multicast:
        raise ValueError("请输入局域网 IPv4 地址")
    port = parsed.port
    return f"http://{address}" + (f":{port}" if port and port != 80 else "")


class Monitor:
    def __init__(self, url: str, device_id: str):
        self.lock = threading.Lock()
        self.url = board_url(url)
        self.device_id = device_id
        self.generation = 1
        self.frames = deque(maxlen=80000)
        self.eyes = None
        self.board = None
        self.navigation = {}
        self.boot_id = None
        self.last_ok = 0.0
        self.last_state = 0.0
        self.last_frame = 0.0
        self.last_frame_by_eye = [0.0, 0.0]
        self.codes = [{"valid": False, "reason": "waiting", "samples": 0} for _ in range(2)]
        self.codes_updated = [0.0, 0.0]
        self.codes_cursor = [None, None]
        self.led = {}
        self.code_config = config_from_led(None)
        self.station_decoder = None
        self.imu = {}
        self.imu_received = 0.0
        self.board_time_anchor = 0.0
        self.board_time_received = 0.0
        self.tracker = TrackingFilter()
        self.tracking = None
        self.position_geometry = json.loads((ROOT / "position_geometry.json").read_text(encoding="utf-8"))
        self.position = self.empty_position("waiting")
        self.tracking = None
        self.error = "正在连接主板"
        self.lost = 0
        self.restarts = 0
        self.received = 0
        self.cursor = 0
        self.transport_errors = 0
        self.consecutive_errors = 0
        self.last_request_ms = 0.0
        self.connection = None
        self.connection_url = None
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.reference = json.loads((ROOT / "bench_reference.json").read_text(encoding="utf-8"))
        self.fusion = FusionRuntime(self)

    def reset(self, url: str):
        url = board_url(url)
        with self.lock:
            self.url = url
            self.generation += 1
            self.frames.clear()
            self.eyes = self.board = self.boot_id = None
            self.navigation = {}
            self.last_ok = self.last_state = self.last_frame = 0
            self.board_time_anchor = self.board_time_received = 0
            self._clear_codes()
            self.cursor = self.lost = self.received = self.restarts = self.transport_errors = 0
            self.consecutive_errors = 0
            self.error = "正在连接主板"
        SETTINGS.parent.mkdir(parents=True, exist_ok=True)
        SETTINGS.write_text(json.dumps({"url": url}, indent=2), encoding="utf-8")
        self.wake.set()

    def get(self, url, endpoint):
        parsed = urllib.parse.urlsplit(url)
        started = time.monotonic()
        # Reuse one board socket. urllib's default close-after-request behavior
        # needlessly made a new TCP connection for every small frame batch.
        for attempt in range(2):
            if self.connection is None or self.connection_url != url:
                if self.connection is not None:
                    self.connection.close()
                self.connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80, timeout=3)
                self.connection_url = url
            try:
                self.connection.request("GET", endpoint, headers={"Accept": "application/json", "Connection": "keep-alive"})
                response = self.connection.getresponse()
                body = response.read()
                if response.status != 200:
                    raise ValueError(f"主板接口 HTTP {response.status}")
                data = json.loads(body)
                break
            except (http.client.RemoteDisconnected, http.client.CannotSendRequest, BrokenPipeError, ConnectionResetError):
                self.connection.close()
                self.connection = None
                if attempt:
                    raise
            except Exception:
                self.connection.close()
                self.connection = None
                raise
        self.last_request_ms = (time.monotonic() - started) * 1000
        if not isinstance(data, dict):
            raise ValueError("主板返回的数据格式不正确")
        return data

    def _restart(self, new_boot):
        self.frames.clear()
        self.boot_id = new_boot
        self.cursor = 0
        self.eyes = None
        self.navigation = {}
        self.last_state = self.last_frame = 0
        self.board_time_anchor = self.board_time_received = 0
        self._clear_codes()
        self.generation += 1
        self.restarts += 1

    def _clear_codes(self):
        # Caller owns self.lock during connection reset / board restart.
        self.last_frame_by_eye = [0.0, 0.0]
        self.codes = [{"valid": False, "reason": "waiting", "samples": 0} for _ in range(2)]
        self.codes_updated = [0.0, 0.0]
        self.codes_cursor = [None, None]
        self.position = self.empty_position("waiting")
        self.tracking = None
        self.imu = {}

    def empty_position(self, reason):
        return {"valid": False, "reason": reason, "eye": 0,
                "model": "nominal_air_equal_range", "xyz_mm": None,
                "baseline_mm": self.position_geometry.get("baseline_mm"),
                "directions": []}

    def update_codes(self):
        now = time.monotonic()
        with self.lock:
            generation = self.generation
            last_frames = self.last_frame_by_eye[:]
            previous_cursors = self.codes_cursor[:]
            nominal_avdd = float((self.eyes or {}).get("nominal_avdd_v", 2.8))
            config = self.fusion.decoder_config() or self.station_decoder or dict(self.code_config)
            imu = dict(self.imu)
            imu['age_s'] = imu.get('age_s', 0) + max(0, now-self.imu_received)
            session_key = (self.device_id, self.boot_id, generation, config.get('command_id'))
            board_now = self.board_time_anchor + max(0, now-self.board_time_received) if self.board_time_received else 0
            # Only a small immutable frame snapshot is copied while the collector
            # lock is held; least-squares fitting runs on this separate worker.
            cutoff = self.frames[-1]["t_us"] - config['window_s'] * 1e6 if self.frames else 0
            if config.get('active'):
                cutoff = max(cutoff, config.get('phase_start_us', 0) + 100_000)
            frames = []
            for frame in reversed(self.frames):
                if frame["t_us"] < cutoff:
                    break
                frames.append(frame)
            frames.reverse()
        results = []
        for eye in range(2):
            eye_frames = [frame for frame in frames if frame["eye"] == eye]
            cursor = eye_frames[-1]["seq"] if eye_frames else None
            if not config.get('valid'):
                result = {"valid": False, "reason": "unsupported_profile", "samples": 0}
            elif not last_frames[eye]:
                result = {"valid": False, "reason": "waiting", "samples": 0}
            elif now - last_frames[eye] > CODE_STALE_S:
                result = {"valid": False, "reason": "stale", "samples": 0}
            elif cursor == previous_cursors[eye]:
                continue
            else:
                try:
                    result = decode_codes(frames, eye=eye, window_s=config['window_s'], nominal_avdd=nominal_avdd,
                                          frequencies=config['frequencies_hz'])
                except (ValueError, TypeError, KeyError, IndexError, ArithmeticError):
                    result = {"valid": False, "reason": "decode_error", "samples": len(eye_frames)}
            position = None
            if eye == 0:
                try:
                    position = estimate_position(result,
                        baseline_mm=self.position_geometry.get("baseline_mm"),
                        aperture_mm=self.position_geometry["aperture_mm"],
                        gap_mm=self.position_geometry["gap_mm"],
                        max_angle_deg=self.position_geometry.get('max_angle_deg', 45))
                    position["eye"] = 0
                except (ValueError, TypeError, KeyError, IndexError, ArithmeticError):
                    position = self.empty_position("invalid_geometry")
            tracking = None
            if eye == 0:
                end_s = result.get('window_end_us', eye_frames[-1]['t_us'] if eye_frames else 0)/1e6
                center_s = result.get('measurement_time_us', end_s*1e6)/1e6
                tracking = self.tracker.update(result, position, sample_time_s=center_s,
                    window_end_s=end_s, now_s=max(end_s,board_now),
                    session_key=session_key, imu=imu)
            results.append((eye, cursor, result, position, tracking))
        with self.lock:
            if generation != self.generation:
                return
            if config != (self.fusion.decoder_config() or self.station_decoder or self.code_config):
                return
            for eye, cursor, result, position, tracking in results:
                self.codes[eye] = result
                self.codes_cursor[eye] = cursor
                self.codes_updated[eye] = time.monotonic()
                self.fusion.decoded(result, eye, (self.eyes or {}).get('board_boot_id'))
                if eye == 0:
                    self.position = position
                    self.tracking = tracking

    def run_codes(self):
        while not self.stop.is_set():
            started = time.monotonic()
            self.update_codes()
            config = self.fusion.decoder_config() or self.station_decoder or self.code_config
            self.stop.wait(max(0, config['update_interval_ms']/1000 - (time.monotonic() - started)))

    def run_aux(self):
        # Optional metadata/IMU has its own socket and worker. Its timeout must
        # never prevent optical frames from being collected.
        connection, connection_url = None, None
        next_led = next_imu = 0.0
        while not self.stop.is_set():
            with self.lock:
                url, generation = self.url, self.generation
            for endpoint, due in (('/api/led-test', next_led), ('/api/imu', next_imu)):
                if time.monotonic() < due:
                    continue
                failed = False
                try:
                    if connection is None or connection_url != url:
                        if connection is not None:
                            connection.close()
                        parsed = urllib.parse.urlsplit(url)
                        connection = http.client.HTTPConnection(parsed.hostname, parsed.port or 80, timeout=.6)
                        connection_url = url
                    connection.request('GET', endpoint, headers={'Connection':'keep-alive'})
                    response = connection.getresponse()
                    payload = response.read()
                    if response.status != 200:
                        raise ValueError('auxiliary interface unavailable')
                    data = json.loads(payload)
                    if not isinstance(data, dict):
                        raise ValueError('invalid auxiliary response')
                    received = time.monotonic()
                    with self.lock:
                        if generation != self.generation:
                            continue
                        if endpoint == '/api/led-test':
                            if self.device_id and data.get('device_id') != self.device_id:
                                raise ValueError('LED identity mismatch')
                            config = config_from_led(data)
                            if (config.get('command_id'),config.get('profile')) != (self.code_config.get('command_id'),self.code_config.get('profile')):
                                self._clear_codes()
                            self.led, self.code_config = data, config
                            self.fusion.metadata('led_metadata', data)
                            self.board_time_anchor = float(data.get('server_time_us',0))/1e6
                            self.board_time_received = received
                        else:
                            self.imu = {'fresh':data.get('fresh',False),'age_s':max(0,data.get('age_ms',0))/1000,
                                        'sample_time_s':data.get('updated_ms',0)/1000,
                                        'gyro_rps':data.get('gyro_rps'),'accel_mps2':data.get('accel_mps2'),
                                        'quaternion_wxyz':data.get('q'),'source':'moving_light_mainboard'}
                            self.imu_received = received
                            imu_now = (data.get('updated_ms',0)+max(0,data.get('age_ms',0)))/1000
                            previous = self.board_time_anchor+max(0,received-self.board_time_received) if self.board_time_received else 0
                            self.board_time_anchor, self.board_time_received = max(previous,imu_now), received
                except (OSError, ValueError, TypeError, KeyError, http.client.HTTPException):
                    failed = True
                    if connection is not None:
                        connection.close()
                        connection = None
                    with self.lock:
                        if generation == self.generation:
                            if endpoint == '/api/imu':
                                self.imu = {'fresh':False}
                            else:
                                self.code_config = {**self.code_config,'valid':False,'reason':'metadata_stale'}
                if endpoint == '/api/led-test':
                    next_led = time.monotonic()+(1.0 if failed else .4)
                else:
                    next_imu = time.monotonic()+(1.0 if failed else .15)
            self.stop.wait(.04)
        if connection is not None:
            connection.close()

    def run(self):
        session = -1
        next_status = next_eyes = 0.0
        initialized = False
        while not self.stop.is_set():
            started = time.monotonic()
            with self.lock:
                url, generation = self.url, self.generation
                if generation != session:
                    session = generation
                    initialized = False
                    next_status = next_eyes = 0
            try:
                if started >= next_status:
                    status = self.get(url, "/api/status")
                    if self.device_id and status.get("device_id") != self.device_id:
                        raise ValueError("设备身份不匹配，请检查主板 IP 地址")
                    with self.lock:
                        if session != self.generation:
                            continue
                        self.navigation = copy.deepcopy(status.get('navigation',{}))
                        self.board = {key: status.get(key) for key in
                                      ("device_id", "version", "board", "rssi_dbm", "uptime_ms", "servo_pwm_enabled",
                                       "reset_reason", "reset_reason_name", "wifi_disconnects", "last_wifi_disconnect_reason",
                                       "internal_heap_bytes", "internal_heap_min_bytes")}
                    next_status = time.monotonic() + 10

                if started >= next_eyes:
                    eyes = self.get(url, "/api/eyes")
                    if not eyes.get("started") or not isinstance(eyes.get("eyes"), list):
                        raise ValueError("光学眼采集尚未启动，请检查主板固件")
                    with self.lock:
                        if session != self.generation:
                            continue
                        if self.boot_id is not None and eyes["boot_id"] != self.boot_id:
                            self._restart(eyes["boot_id"])
                            continue
                        self.boot_id = eyes["boot_id"]
                        self.eyes = eyes
                        self.fusion.metadata('eye_metadata', eyes)
                        self.last_state = time.monotonic()
                    next_eyes = time.monotonic() + .7

                with self.lock:
                    cursor = self.cursor
                endpoint = f"/api/eyes/frames?after={cursor}&limit=64" if initialized else "/api/eyes/frames?limit=1"
                batch = self.get(url, endpoint)
                with self.lock:
                    if session != self.generation:
                        continue
                    if batch.get("boot_id") != self.boot_id or batch.get("cursor_ahead"):
                        self._restart(batch.get("boot_id"))
                        continue
                    if not initialized:
                        self.cursor = batch["latest_seq"]
                        initialized = True
                    else:
                        self.lost += int(batch.get("lost", 0))
                        for item in batch["frames"]:
                            raw, times, counters = item["raw_ch"], item["read_us_ch"], item["counter_ch"]
                            if (item["eye"] not in (0, 1) or len(raw) != 4 or len(times) != 4 or len(counters) != 4
                                    or item["seq"] <= self.cursor
                                    or any(not isinstance(x, int) or not -8388608 <= x <= 8388607 for x in raw)
                                    or any(a >= b for a, b in zip(times, times[1:]))
                                    or any((b-a) % 256 != 1 for a, b in zip(counters, counters[1:]))):
                                raise ValueError("原始帧校验失败，正在重新连接")
                            nominal_avdd = float(self.eyes.get("nominal_avdd_v", 2.8))
                            if not math.isfinite(nominal_avdd) or not 1 <= nominal_avdd <= 5.5:
                                raise ValueError("ADC 参考电压参数异常")
                            frame = {
                                "seq": item["seq"], "eye": item["eye"], "t_us": times[-1],
                                "volts": [raw[ch] * nominal_avdd / 8388608 for ch in CHANNELS_ABCD],
                                "raw": raw, "read_us_ch": times, "counter_ch": counters,
                                "boot_id": self.boot_id, "host_ms": int(time.time()*1000),
                                "board_boot_id": batch.get('board_boot_id'),
                            }
                            self.frames.append(frame)
                            self.fusion.eye_frame(frame)
                            self.cursor = item["seq"]
                            self.received += 1
                            self.last_frame = time.monotonic()
                            self.last_frame_by_eye[item["eye"]] = self.last_frame
                        if self.frames:
                            cutoff = self.frames[-1]["t_us"] - KEEP_US
                            while self.frames and self.frames[0]["t_us"] < cutoff:
                                self.frames.popleft()
                    self.last_ok = time.monotonic()
                    self.error = ""
                    self.consecutive_errors = 0
                    backlog = self.cursor < batch["latest_seq"]
                if backlog:
                    continue
            except (OSError, ValueError, KeyError, TypeError, IndexError, http.client.HTTPException) as error:
                with self.lock:
                    if session == self.generation:
                        self.error = str(error)
                        self.transport_errors += 1
                        self.consecutive_errors += 1
                self.wake.wait(.6)
                self.wake.clear()
            self.wake.wait(max(0, .1 - (time.monotonic() - started)))
            self.wake.clear()

    def snapshot(self, after: int, generation: int):
        now = time.monotonic()
        with self.lock:
            reset = generation != self.generation
            if reset:
                frames = list(self.frames)[-1800:]
            else:
                frames = [f for f in self.frames if f["seq"] > after][:2048]
            # Do not resend all four channel timestamps on every browser update.
            compact = [{k: f[k] for k in ("seq", "eye", "t_us", "volts", "raw")} for f in frames]
            age = (now - self.last_ok) * 1000 if self.last_ok else None
            state_age = (now - self.last_state) * 1000 if self.last_state else None
            frame_age = (now - self.last_frame) * 1000 if self.last_frame else None
            board_now = self.board_time_anchor + max(0,now-self.board_time_received) if self.board_time_received else 0
            codes = []
            effective_config = self.fusion.decoder_config() or self.station_decoder or self.code_config
            for eye in range(2):
                code = self.codes[eye]
                if not effective_config.get('valid'):
                    code = {'valid':False, 'reason':'metadata_stale', 'samples':0}
                eye_age = now - self.last_frame_by_eye[eye] if self.last_frame_by_eye[eye] else None
                if eye_age is not None and code.get('window_end_us'):
                    eye_age = max(eye_age, board_now-code['window_end_us']/1e6)
                # Gate cached results on every HTTP response, including while
                # the decoder worker is calculating or the board stops sending.
                decode_age = now-self.codes_updated[eye] if self.codes_updated[eye] else None
                if ((eye_age is not None and eye_age > CODE_STALE_S) or
                    (decode_age is not None and decode_age > CODE_STALE_S)):
                    code = {"valid": False, "reason": "stale", "samples": 0}
                codes.append({**code, "eye": eye, "frame_age_ms": eye_age * 1000 if eye_age is not None else None,
                              "updated_age_ms": (now - self.codes_updated[eye]) * 1000 if self.codes_updated[eye] else None})
            connected = bool(self.board and age is not None and age < 2500 and not self.error)
            position = self.position
            if not connected:
                position = self.empty_position("offline")
            elif (codes[0]["frame_age_ms"] is None or codes[0]["frame_age_ms"] > CODE_STALE_S * 1000
                  or codes[0]["updated_age_ms"] is None or codes[0]["updated_age_ms"] > CODE_STALE_S * 1000):
                position = self.empty_position("stale")
            elif not codes[0].get("valid"):
                position = self.empty_position(codes[0].get("reason", "code_invalid"))
            tracking = copy.deepcopy(self.tracking)
            if tracking:
                timing = tracking.get('timing',{})
                if timing.get('sample_time_s') is not None:
                    timing.update(now_s=board_now, measurement_age_s=max(0,board_now-timing['sample_time_s']),
                                  transport_age_s=max(0,board_now-timing.get('window_end_s',board_now)))
                tracking['codes'].update(frame_age_ms=codes[0]['frame_age_ms'], updated_age_ms=codes[0]['updated_age_ms'])
                if not connected or not codes[0].get('valid'):
                    reason = 'offline' if not connected else codes[0].get('reason', 'stale')
                    tracking['codes'] = {**tracking['codes'], 'valid':False, 'reason':reason, 'ids':[]}
                    tracking['position'] = self.empty_position(reason)
                if not position.get('valid'):
                    tracking['position'] = self.empty_position(position.get('reason','stale'))
            return {
                "app_id": APP_ID, "url": self.url, "generation": self.generation,
                "reset": reset, "connected": connected,
                "connection_state": "connected" if self.board and age is not None and age < 2500 and not self.error else
                                    "retrying" if self.board and age is not None and age < 6000 else "disconnected",
                "error": self.error, "age_ms": age, "state_age_ms": state_age, "frame_age_ms": frame_age,
                "board": self.board, "navigation": self.navigation, "eyes": self.eyes, "frames": compact,
                "codes": {**(self.fusion.decoder_config() or self.station_decoder or self.code_config), "eyes": codes},
                "tracking": tracking, "imu": self.imu, "led": self.led,
                "position_estimate": position, "position_geometry": self.position_geometry,
                "reference": self.reference if self.board and self.reference.get("device_id") == self.board.get("device_id") else None,
                "cursor": frames[-1]["seq"] if frames else (self.cursor if reset else after),
                "received": self.received, "cached": len(self.frames), "lost": self.lost,
                "restarts": self.restarts, "transport_errors": self.transport_errors,
                "consecutive_errors": self.consecutive_errors, "last_request_ms": self.last_request_ms,
                "cache_seconds": (self.frames[-1]["t_us"]-self.frames[0]["t_us"])/1e6 if len(self.frames) > 1 else 0,
            }

    def export_csv(self):
        with self.lock:
            frames = list(self.frames)
            device = (self.board or {}).get("device_id", "")
        output = io.StringIO(newline="")
        writer = csv.writer(output)
        writer.writerow(["device_id", "boot_id", "seq", "eye", "address", "host_received_ms"]
                        + [f"read_us_ch{i}" for i in range(4)] + [f"counter_ch{i}" for i in range(4)]
                        + [f"raw_ch{i}" for i in range(4)] + [f"voltage_{q}_V" for q in "ABCD"])
        for f in frames:
            writer.writerow([device, f["boot_id"], f["seq"], f["eye"], f"0x{0x44+f['eye']:02x}", f["host_ms"],
                             *f["read_us_ch"], *f["counter_ch"], *f["raw"], *f["volts"]])
        return output.getvalue().encode("utf-8-sig")


class ViewerServer(ThreadingHTTPServer):
    # Windows SO_REUSEADDR permits multiple listeners on the same port, which
    # can leave an older collector serving some clients after a second launch.
    allow_reuse_address = False

    def server_bind(self):
        if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    def log_message(self, *_):
        pass

    def respond(self, content, mime="application/json; charset=utf-8", status=200, headers=None):
        body = content if isinstance(content, bytes) else json.dumps(content, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for key, value in (headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def do_GET(self):
        parsed = urllib.parse.urlsplit(self.path)
        if parsed.path in ("/", "/test"):
            self.respond((ROOT / "test.html").read_bytes(), "text/html; charset=utf-8")
        elif parsed.path in ('/station', '/station.html'):
            self.respond((ROOT / 'station.html').read_bytes(), 'text/html; charset=utf-8')
        elif parsed.path in ('/station.js', '/station.css'):
            self.respond((ROOT / parsed.path[1:]).read_bytes(),
                ('application/javascript' if parsed.path.endswith('.js') else 'text/css')+'; charset=utf-8')
        elif parsed.path == '/api/station/status':
            self.respond(self.server.station.snapshot())
        elif parsed.path == '/api/station/export':
            try:
                kind = urllib.parse.parse_qs(parsed.query).get('kind',['workspace'])[0]
                self.respond(self.server.station.export(kind), headers={
                    'Content-Disposition': 'attachment; filename="optical_'+kind+'.json"'})
            except (RuntimeError, ValueError) as error:
                self.respond({'error':str(error)}, status=409)
        elif parsed.path == "/diagnostics":
            self.respond((ROOT / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif parsed.path in ('/fusion', '/fusion.html'):
            self.respond((ROOT / 'fusion.html').read_bytes(), 'text/html; charset=utf-8')
        elif parsed.path in ('/fusion.js', '/fusion.css'):
            mime = 'application/javascript' if parsed.path.endswith('.js') else 'text/css'
            self.respond((ROOT / parsed.path[1:]).read_bytes(), mime+'; charset=utf-8')
        elif parsed.path == '/api/fusion/status':
            self.respond(self.server.monitor.fusion.snapshot())
        elif parsed.path == '/api/fusion/example':
            self.respond((ROOT / 'fusion_config.example.json').read_bytes(), headers={
                'Content-Disposition': 'attachment; filename="fusion_config.example.json"'})
        elif parsed.path == '/api/fusion/export':
            try:
                self.respond(self.server.monitor.fusion.export(), 'application/x-ndjson; charset=utf-8',
                    headers={'Content-Disposition': 'attachment; filename="optical_imu_joint.jsonl"'})
            except RuntimeError as error:
                self.respond({'error': str(error)}, status=409)
        elif parsed.path == "/optical_test.js":
            self.respond((ROOT / "optical_test.js").read_bytes(), "application/javascript; charset=utf-8")
        elif parsed.path == "/optical_test.css":
            self.respond((ROOT / "optical_test.css").read_bytes(), "text/css; charset=utf-8")
        elif parsed.path == "/optical_math.js":
            self.respond((ROOT / "optical_math.js").read_bytes(), "application/javascript; charset=utf-8")
        elif parsed.path == "/optical_codes_panel.js":
            self.respond((ROOT / "optical_codes_panel.js").read_bytes(), "application/javascript; charset=utf-8")
        elif parsed.path == "/optical_position_panel.js":
            self.respond((ROOT / "optical_position_panel.js").read_bytes(), "application/javascript; charset=utf-8")
        elif parsed.path == "/api/health":
            self.respond({"app_id": APP_ID, "port": self.server.server_port})
        elif parsed.path == "/api/trial/status":
            self.respond(self.server.trial.snapshot())
        elif parsed.path == "/api/trial/summary":
            summary = self.server.trial.summary()
            self.respond(summary if summary is not None else {"error": "尚无测试记录"},
                         status=200 if summary is not None else 404)
        elif parsed.path == "/api/trial/export.csv":
            content = self.server.trial.export_csv()
            if content is None:
                self.respond({"error": "本轮结束后可下载原始记录"}, status=409)
            else:
                self.respond(content, "text/csv; charset=utf-8", headers={
                    "Content-Disposition": 'attachment; filename="optical_eye_trial.csv"'})
        elif parsed.path == "/api/live":
            try:
                query = urllib.parse.parse_qs(parsed.query)
                after = max(0, int(query.get("after", ["0"])[0]))
                generation = int(query.get("generation", ["0"])[0])
                self.respond(self.server.monitor.snapshot(after, generation))
            except ValueError:
                self.respond({"error": "参数无效"}, status=400)
        elif parsed.path == "/api/export.csv":
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.respond(self.server.monitor.export_csv(), "text/csv; charset=utf-8", headers={
                "Content-Disposition": f'attachment; filename="optical_eye_{stamp}.csv"'})
        elif parsed.path == "/favicon.ico":
            self.respond(b"", "image/x-icon", status=204)
        else:
            self.respond({"error": "未找到"}, status=404)

    def do_POST(self):
        allowed_hosts = {f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"}
        if self.headers.get("Host") not in allowed_hosts:
            self.respond({"error": "测试控制仅允许本机页面调用"}, status=403)
            return
        origin = self.headers.get("Origin")
        expected_origin = f"http://{self.headers.get('Host', '')}"
        if origin and origin != expected_origin:
            self.respond({"error": "请在本机监视器页面操作"}, status=403)
            return
        if self.path not in ("/api/connect", "/api/trial/start", "/api/trial/stop",
                            '/api/fusion/config', '/api/fusion/start', '/api/fusion/stop',
                            '/api/fusion/record/start', '/api/fusion/record/stop') and not self.path.startswith('/api/station/'):
            self.respond({"error": "未找到"}, status=404)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            maximum = 1048576 if self.path.startswith('/api/station/') else 262144 if self.path == '/api/fusion/config' else 1024
            if not 0 < length <= maximum or self.headers.get_content_type() != "application/json":
                raise ValueError("连接参数无效")
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise ValueError("参数必须是JSON对象")
            with self.server.control_lock:
                if self.path.startswith('/api/station/'):
                    response = self.server.station.handle(self.path.removeprefix('/api/station/'),payload)
                elif self.path == '/api/fusion/config':
                    response = self.server.monitor.fusion.configure(payload)
                elif self.path == '/api/fusion/start':
                    response = self.server.monitor.fusion.start(confirm_initial_pose=payload.get('confirm_initial_pose'))
                elif self.path == '/api/fusion/stop':
                    response = self.server.monitor.fusion.stop_filter()
                elif self.path == '/api/fusion/record/start':
                    response = self.server.monitor.fusion.start_recording(payload.get('duration_s', 30))
                elif self.path == '/api/fusion/record/stop':
                    response = self.server.monitor.fusion.stop_recording()
                elif self.path == "/api/trial/start":
                    response = self.server.trial.start()
                elif self.path == "/api/trial/stop":
                    response = self.server.trial.stop()
                else:
                    if self.server.trial.snapshot()["state"] in ("starting", "running", "stopping"):
                        raise RuntimeError("请先停止测试并等待灯光恢复，再切换主板连接")
                    self.server.monitor.reset(payload["url"])
                    response = {"ok": True}
            self.respond(response)
        except RuntimeError as error:
            self.respond({"error": str(error)}, status=409)
        except (ValueError, KeyError, TypeError, OSError, ImportError) as error:
            self.respond({"error": str(error)}, status=400)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url")
    parser.add_argument("--device-id", default="ac276ed30abc")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument('--fusion-config', type=Path, help='显式载入配置；仍须在融合页面确认初值并启动')
    parser.add_argument('--fusion-page', action='store_true', help='启动后打开完整光学—惯性融合页面')
    parser.add_argument('--station-page', action='store_true', help='打开双眼与信标校准地面站')
    args = parser.parse_args()
    saved = {}
    try:
        saved = json.loads(SETTINGS.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    monitor = Monitor(args.url or saved.get("url", "http://172.20.10.11"), args.device_id)
    if args.fusion_config:
        monitor.fusion.configure(json.loads(args.fusion_config.read_text(encoding='utf-8-sig')))
    server = None
    for port in range(args.port, args.port + 10):
        try:
            server = ViewerServer(("127.0.0.1", port), Handler)
            break
        except OSError:
            try:
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(f"http://127.0.0.1:{port}/api/health", timeout=.5) as response:
                    existing = json.load(response)
                if existing.get("app_id") == APP_ID:
                    if not args.no_browser:
                        webbrowser.open(f"http://127.0.0.1:{port}/" + ('station' if args.station_page else 'fusion' if args.fusion_page else ''))
                    return
            except (OSError, ValueError):
                pass
    if server is None:
        raise RuntimeError("无法启动本机监视器：8765 附近端口均被占用")
    server.monitor = monitor
    server.control_lock = threading.Lock()
    server.trial = TrialManager(monitor, viewer_url=f"http://127.0.0.1:{server.server_port}")
    from ground_station import GroundStation
    server.station = GroundStation(monitor,server.trial)
    thread = threading.Thread(target=monitor.run, name="eye-reader", daemon=True)
    thread.start()
    threading.Thread(target=monitor.run_aux, name="eye-aux-metadata", daemon=True).start()
    threading.Thread(target=monitor.run_codes, name="eye-code-decoder", daemon=True).start()
    threading.Thread(target=monitor.fusion.run, name='optical-imu-fusion', daemon=True).start()
    local_url = f"http://127.0.0.1:{server.server_port}/" + ('station' if args.station_page else 'fusion' if args.fusion_page else '')
    if not args.no_browser:
        threading.Timer(.4, lambda: webbrowser.open(local_url)).start()
    try:
        server.serve_forever(poll_interval=.3)
    except KeyboardInterrupt:
        pass
    finally:
        server.station.capture_cancel.set()
        server.trial.shutdown(timeout=8)
        monitor.stop.set()
        monitor.wake.set()
        server.server_close()


if __name__ == "__main__":
    main()
