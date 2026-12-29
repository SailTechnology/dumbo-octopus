"""wrist_flap_debug.py 的离线测试；全部使用本地假主板，不接触实机。"""

from __future__ import annotations

import json
import sys
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import wrist_flap_debug as wfd  # noqa: E402


class FakeBoard:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.commands = []
        self.state = {
            "version": "fake-1.0",
            "device_id": "fakeboard",
            "servo_pwm_enabled": False,
            "servo_test": {
                "ready": True,
                "enabled": False,
                "locked_out": False,
                "servo": 4,
                "pulse_us": 1500,
                "target_us": 1500,
                "reason": "idle",
                "last_error": "ESP_OK",
                "current_limit_a": 3.0,
            },
            "servo_group": {
                "ready": True,
                "enabled": False,
                "group_active": False,
                "power_mode": "external_supply",
                "supply_valid": True,
                "pack_v": 8.0,
                "battery_valid": False,
                "cell1_v": None,
                "cell2_v": None,
                "channels": [
                    {"servo": i, "pulse_us": 1500, "current_a": 0.1, "bus_v": 8.0, "error": "ESP_OK"}
                    for i in range(5)
                ],
                "protection": {
                    "enabled": True,
                    "latched": False,
                    "reason": "",
                    "current_limit_a": [3.0] * 5,
                },
            },
            "navigation": {"recording": False, "calibrating": False, "accel_calibrating": False},
        }
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(self))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()

    def handle(self, method: str, path: str, payload: dict) -> tuple:
        with self.lock:
            self.commands.append((method, path, payload))
            if path == "/api/status":
                return 200, json.loads(json.dumps(self.state))
            if path == "/api/servo":
                return self._servo(payload)
            if path == "/api/servos":
                return self._servos(payload)
            return 404, {"error": "not found"}

    def _servo(self, payload: dict) -> tuple:
        action = payload.get("action")
        if action == "stop":
            self.state["servo_pwm_enabled"] = False
            self.state["servo_test"]["enabled"] = False
            self.state["servo_test"]["reason"] = "manual"
            return 200, {"accepted": True}
        servo = payload.get("servo")
        pulse = payload.get("pulse_us")
        if not isinstance(servo, int) or not isinstance(pulse, int) or not 0 <= pulse <= 4096:
            return 400, {"accepted": False, "error": "bad command"}
        if action == "enable":
            if self.state["servo_test"]["enabled"]:
                return 409, {"accepted": False, "error": "already enabled"}
            self.state["servo_test"].update(enabled=True, servo=servo, pulse_us=pulse, target_us=pulse, reason="active")
            self.state["servo_pwm_enabled"] = True
            return 200, {"accepted": True}
        if action == "move":
            if not self.state["servo_test"]["enabled"] or self.state["servo_test"]["servo"] != servo:
                return 409, {"accepted": False, "error": "not enabled"}
            self.state["servo_test"].update(pulse_us=pulse, target_us=pulse)
            self.state["servo_group"]["channels"][servo]["pulse_us"] = pulse
            return 200, {"accepted": True}
        return 400, {"accepted": False, "error": "bad action"}

    def _servos(self, payload: dict) -> tuple:
        action = payload.get("action")
        if action == "current_protection":
            self.state["servo_group"]["protection"]["enabled"] = bool(payload.get("enabled"))
            return 200, {"accepted": True}
        if action == "stop":
            self.state["servo_pwm_enabled"] = False
            self.state["servo_test"]["enabled"] = False
            self.state["servo_group"]["group_active"] = False
            return 200, {"accepted": True}
        return 400, {"accepted": False, "error": "bad action"}


def make_handler(board: FakeBoard):
    class FakeHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            status, payload = board.handle("GET", self.path, {})
            self._reply(status, payload)

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length else b"{}"
            try:
                payload = json.loads(raw.decode("utf-8"))
            except Exception:
                payload = {}
            status, result = board.handle("POST", self.path, payload)
            self._reply(status, result)

        def _reply(self, status, payload):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return FakeHandler


def start_fake() -> FakeBoard:
    return FakeBoard()


class ValidationTests(unittest.TestCase):
    def test_default_is_valid(self):
        cfg = wfd.validate_config({})
        self.assertEqual(cfg.servo, 0)
        self.assertEqual((cfg.endpoint_a_us, cfg.endpoint_b_us), (1500, 2200))
        self.assertAlmostEqual(cfg.release_fraction, 0.67)
        self.assertEqual(wfd.pulse_at(0.0, cfg), cfg.endpoint_a_us)
        self.assertEqual(wfd.pulse_at(0.4, cfg), cfg.endpoint_b_us)

    def test_rejects_bad_values(self):
        bad = [
            {"servo": 5},
            {"frequency_hz": 0},
            {"frequency_hz": 6},
            {"endpoint_a_us": 400},
            {"endpoint_b_us": 2600},
            {"endpoint_a_us": 1500, "endpoint_b_us": 1510},
            {"release_fraction": 0.0},
            {"release_fraction": 1.0},
            {"easing": "cubic"},
            {"auto_stop_s": 0.2},
            {"max_current_a": 4},
        ]
        for payload in bad:
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    wfd.validate_config(payload)

    def test_percentage_and_aliases(self):
        cfg = wfd.validate_config({"release_pct": 75, "easing": "正弦"})
        self.assertAlmostEqual(cfg.release_fraction, 0.75)
        self.assertEqual(cfg.easing, "sine")
        cfg = wfd.validate_config({"release_fraction": 75})
        self.assertAlmostEqual(cfg.release_fraction, 0.75)

    def test_timing_and_speed_summary(self):
        data = wfd.validate_config({"frequency_hz": 1, "hold_ms": 0, "hold_a_ms": 0, "release_fraction": 0.75}).as_dict()
        self.assertAlmostEqual(data["period_ms"], 1000)
        self.assertAlmostEqual(data["drive_ms"], 250)
        self.assertAlmostEqual(data["release_ms"], 750)
        self.assertAlmostEqual(data["release_speed_ratio"], 1 / 3)

    def test_hold_validation_and_timing(self):
        cfg = wfd.validate_config({"frequency_hz": 1, "hold_ms": 200, "hold_a_ms": 0, "release_fraction": 0.5})
        self.assertAlmostEqual(cfg.hold_s, 0.2)
        data = cfg.as_dict()
        self.assertAlmostEqual(data["hold_ms"], 200)
        self.assertAlmostEqual(data["drive_ms"], 400)
        self.assertAlmostEqual(data["release_ms"], 400)
        with self.assertRaises(ValueError):
            wfd.validate_config({"frequency_hz": 1, "hold_ms": 900})

    def test_known_wrist_cycle_preset(self):
        cfg = wfd.validate_config({"frequency_hz": 0.526, "hold_ms": 150, "hold_a_ms": 0, "release_fraction": 0.8})
        data = cfg.as_dict()
        self.assertAlmostEqual(data["drive_ms"], 350, delta=2)
        self.assertAlmostEqual(data["hold_ms"], 150, delta=1)
        self.assertAlmostEqual(data["release_ms"], 1401, delta=3)


class WaveformTests(unittest.TestCase):
    def test_symmetric_triangle(self):
        values = [wfd.waveform(p, 0.5)[0] for p in (0.0, 0.25, 0.5, 0.75)]
        self.assertEqual(values, [0.0, 0.5, 1.0, 0.5])
        self.assertAlmostEqual(wfd.waveform(0.999, 0.5)[0], 0.002, places=2)

    def test_asymmetric_release(self):
        # 释放占 75%，拍动只占前 25%。
        self.assertEqual(wfd.waveform(0.0, 0.75)[1], "drive")
        self.assertEqual(wfd.waveform(0.125, 0.75)[0], 0.5)
        self.assertEqual(wfd.waveform(0.25, 0.75)[0], 1.0)
        self.assertEqual(wfd.waveform(0.625, 0.75)[0], 0.5)
        self.assertEqual(wfd.waveform(0.25, 0.75)[1], "release")

    def test_easing_endpoints_and_monotonic(self):
        for kind in ("linear", "sine", "smooth"):
            self.assertAlmostEqual(wfd.ease(0, kind), 0.0)
            self.assertAlmostEqual(wfd.ease(1, kind), 1.0)
            last = 0.0
            for i in range(101):
                value = wfd.ease(i / 100, kind)
                self.assertGreaterEqual(value + 1e-12, last)
                last = value

    def test_pulse_direction(self):
        cfg = wfd.FlapConfig(endpoint_a_us=1800, endpoint_b_us=1200, release_fraction=.5, hold_a_s=0, hold_s=0)
        self.assertEqual(wfd.pulse_at(0.0, cfg), 1800)
        self.assertEqual(wfd.pulse_at(0.5, cfg), 1200)

    def test_hold_phase(self):
        # 周期 1 s，保持 0.2 s，剩下 0.8 s 对半分：拍动 0.4 s、释放 0.4 s。
        self.assertEqual(wfd.waveform(0.4, 0.5, hold_fraction=0.2)[1], "hold_b")
        self.assertEqual(wfd.waveform(0.5, 0.5, hold_fraction=0.2)[0], 1.0)
        self.assertEqual(wfd.waveform(0.61, 0.5, hold_fraction=0.2)[1], "release")
        self.assertAlmostEqual(wfd.waveform(0.8, 0.5, hold_fraction=0.2)[0], 0.5)
        self.assertAlmostEqual(wfd.waveform(0.999, 0.5, hold_fraction=0.2)[0], 0.002, places=2)

    def test_a_end_hold(self):
        # A 停 0.2，之后 0.4 拍动、0.2 B 停、0.2 释放。
        self.assertEqual(wfd.waveform(0.0, 0.5, hold_a_fraction=0.2), (0.0, "hold_a"))
        self.assertEqual(wfd.waveform(0.19, 0.5, hold_a_fraction=0.2)[1], "hold_a")
        self.assertAlmostEqual(wfd.waveform(0.4, 0.5, hold_a_fraction=0.2)[0], 0.5)
        self.assertEqual(wfd.waveform(0.7, 0.5, hold_a_fraction=0.2)[1], "release")
        self.assertAlmostEqual(wfd.waveform(0.8, 0.5, hold_a_fraction=0.2)[0], 0.5)


class SweepParameterTests(unittest.TestCase):
    def test_1500_to_2200_maps_to_center_1500(self):
        params = wfd.sweep_parameters(1500, 2200)
        self.assertEqual(params["min_pulse_us"], 800)
        self.assertEqual(params["max_pulse_us"], 2200)
        self.assertEqual(params["neutral"], 0)
        center = (params["min_pulse_us"] + params["max_pulse_us"]) / 2
        self.assertEqual(center, 1500)
        high = center + (params["max_angle"] - params["neutral"]) * (
            params["max_pulse_us"] - center
        ) / (params["max_angle"] - params["neutral"])
        self.assertEqual(high, 2200)

    def test_requires_a_below_b(self):
        with self.assertRaises(ValueError):
            wfd.sweep_parameters(2200, 1500)
        with self.assertRaises(ValueError):
            wfd.sweep_parameters(1000, 2200)


class AppTests(unittest.TestCase):
    def setUp(self):
        self.board = start_fake()
        self.app = wfd.App(
            self.board.url,
            tick_hz=100,
            pulse_min=500,
            pulse_max=2500,
            log_enabled=False,
        )

    def tearDown(self):
        try:
            self.app.shutdown()
        finally:
            self.board.close()

    def wait_until_idle(self, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.app.is_running():
                return
            time.sleep(0.02)
        self.fail("runner did not stop")

    def test_start_stop_and_waveform(self):
        state = self.app.start({
            "servo": 4,
            "frequency_hz": 2,
            "endpoint_a_us": 1300,
            "endpoint_b_us": 1700,
            "release_fraction": 0.5,
            "auto_stop_s": 2,
        })
        self.assertTrue(state["running"])
        self.wait_until_idle(timeout=4.0)
        time.sleep(0.1)
        snap = self.app.snapshot()
        self.assertFalse(snap["running"])
        self.assertIn("到时自动停止", snap["run"]["reason"])
        commands = [c for c in self.board.commands if c[1] == "/api/servo"]
        self.assertTrue(any(c[2].get("action") == "enable" for c in commands))
        self.assertTrue(any(c[2].get("action") == "move" for c in commands))
        self.assertTrue(any(c[2].get("action") == "stop" for c in commands))
        moves = [c[2]["pulse_us"] for c in commands if c[2].get("action") == "move"]
        self.assertGreaterEqual(max(moves), 1690)
        self.assertLessEqual(min(moves), 1310)
        self.assertFalse(self.board.state["servo_pwm_enabled"])

    def test_refuses_existing_pwm(self):
        self.board.state["servo_pwm_enabled"] = True
        self.board.state["servo_test"]["enabled"] = True
        with self.assertRaises(RuntimeError):
            self.app.start({"auto_stop_s": 2})

    def test_monitor_only_never_reenables_or_stops(self):
        g = self.board.state["servo_group"]
        g["protection"].update(enabled=False, overcurrent_stop_supported=False)
        g.update(power_mode="battery", battery_valid=True, cell1_v=3.4, cell2_v=3.8)
        g["channels"][0]["current_a"] = 8
        self.app.manual_set({"action": "enable", "servo": 0, "pulse_us": 1500})
        self.app.manual_stop()
        self.app.start({"servo": 0, "auto_stop_s": 2})
        time.sleep(.75)
        self.assertTrue(self.app.is_running())
        self.assertFalse(g["protection"]["enabled"])
        self.assertFalse(any(c[2].get("action") == "current_protection" for c in self.board.commands if c[2]))

    def test_refuses_low_battery(self):
        self.board.state["servo_group"].update(
            power_mode="battery", battery_valid=True, cell1_v=3.5, cell2_v=3.7
        )
        with self.assertRaises(RuntimeError):
            self.app.start({"auto_stop_s": 2})

    def test_update_while_running(self):
        self.app.start({
            "frequency_hz": 0.5,
            "endpoint_a_us": 1300,
            "endpoint_b_us": 1700,
            "release_fraction": 0.5,
            "auto_stop_s": 2,
        })
        try:
            self.app.update({
                "frequency_hz": 1.5,
                "endpoint_a_us": 1200,
                "endpoint_b_us": 1800,
                "release_fraction": 0.7,
            })
            cfg = self.app.runner.get_config()
            self.assertAlmostEqual(cfg.frequency_hz, 1.5)
            self.assertAlmostEqual(cfg.release_fraction, 0.7)
            self.assertEqual((cfg.endpoint_a_us, cfg.endpoint_b_us), (1200, 1800))
            with self.assertRaises(RuntimeError):
                self.app.update({"servo": 1})
        finally:
            self.app.stop()
        self.assertFalse(self.board.state["servo_pwm_enabled"])

    def test_stop_is_idempotent(self):
        self.app.start({"auto_stop_s": 2})
        self.app.stop()
        self.assertFalse(self.board.state["servo_pwm_enabled"])
        self.app.stop()
        self.assertFalse(self.board.state["servo_pwm_enabled"])

    def test_emergency_stop_halts_runner(self):
        self.app.start({"auto_stop_s": 10})
        state = self.app.force_stop()
        self.assertFalse(state["running"])
        self.assertFalse(self.board.state["servo_pwm_enabled"])

    def test_manual_slider_direct_pwm(self):
        state = self.app.manual_set({"action": "enable", "servo": 0, "pulse_us": 1500})
        self.assertTrue(state["manual"]["active"])
        self.assertTrue(self.board.state["servo_pwm_enabled"])
        state = self.app.manual_set({"action": "move", "servo": 0, "pulse_us": 1660})
        self.assertEqual(state["manual"]["pulse_us"], 1660)
        self.assertEqual(self.board.state["servo_test"]["pulse_us"], 1660)
        state = self.app.manual_stop()
        self.assertFalse(state["manual"]["active"])
        self.assertFalse(self.board.state["servo_pwm_enabled"])
        with self.assertRaises(RuntimeError):
            self.app.manual_set({"action": "move", "servo": 0, "pulse_us": 1600})

    def test_manual_refused_while_flapping(self):
        self.app.start({"auto_stop_s": 2})
        try:
            with self.assertRaises(RuntimeError):
                self.app.manual_set({"action": "enable", "servo": 0, "pulse_us": 1500})
        finally:
            self.app.stop()

    def test_start_refused_while_manual_active(self):
        self.app.manual_set({"action": "enable", "servo": 0, "pulse_us": 1500})
        try:
            with self.assertRaises(RuntimeError):
                self.app.start({"auto_stop_s": 2})
        finally:
            self.app.manual_stop()

    def test_connection_error_is_clear(self):
        app = wfd.App("http://127.0.0.1:9", tick_hz=50, log_enabled=False)
        try:
            with self.assertRaises(ConnectionError):
                app.start({"auto_stop_s": 2})
        finally:
            app.shutdown()


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.board = start_fake()
        self.app = wfd.App(self.board.url, tick_hz=100, log_enabled=False)
        self.server = wfd.AppServer(("127.0.0.1", 0), wfd.Handler, self.app)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.app.shutdown()
        self.board.close()

    def request(self, method, path, payload=None):
        body = None
        headers = {}
        if payload is not None:
            body = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"
        import urllib.request

        req = urllib.request.Request(self.base + path, data=body, headers=headers, method=method)
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(req, timeout=3) as response:
            raw = response.read()
            return response.status, raw

    def test_page_and_state(self):
        status, raw = self.request("GET", "/")
        self.assertEqual(status, 200)
        self.assertIn("腕部拍动调试".encode("utf-8"), raw)
        status, raw = self.request("GET", "/api/state")
        self.assertEqual(status, 200)
        state = json.loads(raw)
        self.assertTrue(state["ok"])
        self.assertFalse(state["running"])
        self.assertEqual(state["config"]["servo"], 0)

    def test_start_stop_via_local_api(self):
        status, raw = self.request("POST", "/api/start", {
            "servo": 4,
            "frequency_hz": 1.0,
            "endpoint_a_us": 1300,
            "endpoint_b_us": 1700,
            "release_fraction": 0.6,
            "auto_stop_s": 2,
        })
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(raw)["running"])
        status, raw = self.request("POST", "/api/stop", {})
        self.assertEqual(status, 200)
        self.assertFalse(json.loads(raw)["running"])
        self.assertFalse(self.board.state["servo_pwm_enabled"])

    def test_manual_endpoint(self):
        status, raw = self.request("POST", "/api/manual", {
            "action": "enable", "servo": 0, "pulse_us": 1500,
        })
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(raw)["manual"]["active"])
        status, raw = self.request("POST", "/api/manual", {
            "action": "move", "servo": 0, "pulse_us": 1580,
        })
        self.assertEqual(json.loads(raw)["manual"]["pulse_us"], 1580)
        status, raw = self.request("POST", "/api/manual/stop", {})
        self.assertEqual(status, 200)
        self.assertFalse(json.loads(raw)["manual"]["active"])

    def test_bad_config_is_400(self):
        import urllib.error

        with self.assertRaises(urllib.error.HTTPError) as error:
            self.request("POST", "/api/start", {"frequency_hz": 0})
        self.assertEqual(error.exception.code, 400)


class LogTests(unittest.TestCase):
    def test_writes_run_and_summary(self):
        import tempfile

        board = start_fake()
        with tempfile.TemporaryDirectory() as directory:
            app = wfd.App(
                board.url,
                tick_hz=100,
                log_root=Path(directory),
                log_enabled=True,
            )
            try:
                app.start({"frequency_hz": 2, "auto_stop_s": 2})
                deadline = time.monotonic() + 4
                while app.is_running() and time.monotonic() < deadline:
                    time.sleep(0.02)
                self.assertFalse(app.is_running())
                app.shutdown()
            finally:
                board.close()
            runs = list(Path(directory).glob("腕部拍动调试_*"))
            self.assertEqual(len(runs), 1)
            lines = (runs[0] / "run.jsonl").read_text(encoding="utf-8").splitlines()
            self.assertGreaterEqual(len(lines), 3)
            summary = json.loads((runs[0] / "summary.json").read_text(encoding="utf-8"))
            self.assertIn("result", summary)
            self.assertGreater(summary["result"]["sent"], 0)
            self.assertEqual(summary["result"]["reason"], "到时自动停止")


if __name__ == "__main__":
    unittest.main()
