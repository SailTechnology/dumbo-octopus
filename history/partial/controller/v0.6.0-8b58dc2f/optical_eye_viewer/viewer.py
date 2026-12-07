"""Local, read-only live viewer for the dumbo mainboard optical eyes.

Python standard library only. The board is accessed with GET requests; all
display controls and CSV export stay on this computer.
"""
from __future__ import annotations

import argparse
import csv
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

APP_ID = "dumbo-optical-eye-viewer-v1"
ROOT = Path(__file__).resolve().parent
SETTINGS = Path.home() / ".cache/dumbo-controller/eye-viewer.json"
CHANNELS_ABCD = (1, 0, 3, 2)
KEEP_US = 600_000_000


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
        self.boot_id = None
        self.last_ok = 0.0
        self.last_state = 0.0
        self.last_frame = 0.0
        self.error = "正在连接主板"
        self.lost = 0
        self.restarts = 0
        self.received = 0
        self.cursor = 0
        self.transport_errors = 0
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def reset(self, url: str):
        url = board_url(url)
        with self.lock:
            self.url = url
            self.generation += 1
            self.frames.clear()
            self.eyes = self.board = self.boot_id = None
            self.last_ok = self.last_state = self.last_frame = 0
            self.cursor = self.lost = self.received = self.restarts = self.transport_errors = 0
            self.error = "正在连接主板"
        SETTINGS.parent.mkdir(parents=True, exist_ok=True)
        SETTINGS.write_text(json.dumps({"url": url}, indent=2), encoding="utf-8")
        self.wake.set()

    def get(self, url, endpoint):
        request = urllib.request.Request(url + endpoint, method="GET")
        with self.opener.open(request, timeout=2.5) as response:
            data = json.load(response)
        if not isinstance(data, dict):
            raise ValueError("主板返回的数据格式不正确")
        return data

    def _restart(self, new_boot):
        self.frames.clear()
        self.boot_id = new_boot
        self.cursor = 0
        self.eyes = None
        self.last_state = self.last_frame = 0
        self.generation += 1
        self.restarts += 1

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
                        self.board = {key: status.get(key) for key in
                                      ("device_id", "version", "board", "rssi_dbm", "uptime_ms", "servo_pwm_enabled")}
                    next_status = time.monotonic() + 5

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
                            }
                            self.frames.append(frame)
                            self.cursor = item["seq"]
                            self.received += 1
                            self.last_frame = time.monotonic()
                        if self.frames:
                            cutoff = self.frames[-1]["t_us"] - KEEP_US
                            while self.frames and self.frames[0]["t_us"] < cutoff:
                                self.frames.popleft()
                    self.last_ok = time.monotonic()
                    self.error = ""
                    backlog = self.cursor < batch["latest_seq"]
                if backlog:
                    continue
            except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
                with self.lock:
                    if session == self.generation:
                        self.error = str(error)
                        self.transport_errors += 1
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
            return {
                "app_id": APP_ID, "url": self.url, "generation": self.generation,
                "reset": reset, "connected": bool(self.board and age is not None and age < 2500 and not self.error),
                "error": self.error, "age_ms": age, "state_age_ms": state_age, "frame_age_ms": frame_age,
                "board": self.board, "eyes": self.eyes, "frames": compact,
                "cursor": frames[-1]["seq"] if frames else (self.cursor if reset else after),
                "received": self.received, "cached": len(self.frames), "lost": self.lost,
                "restarts": self.restarts, "transport_errors": self.transport_errors,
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


class Handler(BaseHTTPRequestHandler):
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
        if parsed.path == "/":
            self.respond((ROOT / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif parsed.path == "/api/health":
            self.respond({"app_id": APP_ID, "port": self.server.server_port})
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
        origin = self.headers.get("Origin")
        expected_origin = f"http://{self.headers.get('Host', '')}"
        if origin and origin != expected_origin:
            self.respond({"error": "请在本机监视器页面操作"}, status=403)
            return
        if self.path != "/api/connect":
            self.respond({"error": "未找到"}, status=404)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 1024 or self.headers.get_content_type() != "application/json":
                raise ValueError("连接参数无效")
            payload = json.loads(self.rfile.read(length))
            self.server.monitor.reset(payload["url"])
            self.respond({"ok": True})
        except (ValueError, KeyError, TypeError, OSError) as error:
            self.respond({"error": str(error)}, status=400)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url")
    parser.add_argument("--device-id", default="ac276ed30abc")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    saved = {}
    try:
        saved = json.loads(SETTINGS.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    monitor = Monitor(args.url or saved.get("url", "http://172.20.10.11"), args.device_id)
    server = None
    for port in range(args.port, args.port + 10):
        try:
            server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
            break
        except OSError:
            try:
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(f"http://127.0.0.1:{port}/api/health", timeout=.5) as response:
                    existing = json.load(response)
                if existing.get("app_id") == APP_ID:
                    if not args.no_browser:
                        webbrowser.open(f"http://127.0.0.1:{port}/")
                    return
            except (OSError, ValueError):
                pass
    if server is None:
        raise RuntimeError("无法启动本机监视器：8765 附近端口均被占用")
    server.monitor = monitor
    thread = threading.Thread(target=monitor.run, name="eye-reader", daemon=True)
    thread.start()
    local_url = f"http://127.0.0.1:{server.server_port}/"
    if not args.no_browser:
        threading.Timer(.4, lambda: webbrowser.open(local_url)).start()
    try:
        server.serve_forever(poll_interval=.3)
    except KeyboardInterrupt:
        pass
    finally:
        monitor.stop.set()
        monitor.wake.set()
        server.server_close()


if __name__ == "__main__":
    main()
