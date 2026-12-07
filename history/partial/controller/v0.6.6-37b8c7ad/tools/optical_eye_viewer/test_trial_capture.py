"""Offline cancellation/recovery checks; no board or network is contacted."""
import copy
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import bench_handheld_position as handheld
from bench_led_codes import ERROR_COUNTERS, await_output


DEVICE_ID = "ac276ed30abc"


class FakeBoard:
    """Model independently acknowledged LED commands and final readback failures."""

    def __init__(self, *, lose_start_reply=False, fail_restore=False, bad_readback=False,
                 version='0.6.3-n8r8', ota_version=None, acknowledge_profile=True):
        self.lose_start_reply = lose_start_reply
        self.fail_restore = fail_restore
        self.bad_readback = bad_readback
        self.version = version
        self.ota_version = ota_version or version
        self.acknowledge_profile = acknowledge_profile
        self.calls = []
        self.closed = False
        self.led = {
            "device_id": DEVICE_ID, "active": False, "mode": "restore",
            "command_id": 10, "output_command_id": 10, "phase_start_us": 0,
            "leds": [{"driver_ready": True}, {"driver_ready": True}],
        }

    def request(self, path, payload=None, text=False):
        self.calls.append((path, copy.deepcopy(payload)))
        if payload is not None:
            if path != "/api/led-test":
                raise AssertionError(f"Unexpected fake POST: {path}")
            if payload["mode"] == "restore" and self.fail_restore:
                raise OSError("simulated restore connection failure")
            identifier = self.led["command_id"] + 1
            self.led.update(
                mode=payload["mode"], active=payload["mode"] != "restore",
                command_id=identifier, output_command_id=identifier,
                phase_start_us=1_000_000,
            )
            if 'profile' in payload:
                self.led['profile'] = payload['profile'] if self.acknowledge_profile else 'slow'
            if payload["mode"] == "both" and self.lose_start_reply:
                raise OSError("start command applied but its reply was lost")
            return copy.deepcopy(self.led)
        if path == "/api/status":
            return {
                "device_id": DEVICE_ID, "version": self.version,
                "navigation": {"recording": False, "calibrating": False,
                               "accel_calibrating": False},
                "servo_pwm_enabled": False, "servo_test": {"enabled": False},
                "wifi_disconnects": 0, "uptime_ms": 10_000,
            }
        if path == "/api/ota":
            return {"device_id": DEVICE_ID, "version": self.ota_version,
                    "busy": False, "boot_confirmed": True}
        if path == "/api/eyes":
            return {
                "boot_id": 7, "started": True, "nominal_avdd_v": 2.8,
                "eyes": [{"address": 0x44, "online": True, "fresh": True,
                          **dict.fromkeys(ERROR_COUNTERS, 0)}, {"online": False}],
            }
        if path == "/api/eyes/frames?limit=1":
            return {"boot_id": 7, "latest_seq": 100}
        if path == "/api/led-test":
            value = copy.deepcopy(self.led)
            if self.bad_readback and value["mode"] == "restore" and value["command_id"] > 10:
                value["output_command_id"] -= 1
            return value
        if path == "/api/logs" and text:
            return "Fake board diagnostics only.\n"
        raise AssertionError(f"Unexpected fake GET: {path}")

    def close(self):
        self.closed = True

    def replace_with_another_test(self):
        self.led.update(active=True, mode="led1", command_id=200,
                        output_command_id=200, phase_start_us=2_000_000)

    @property
    def posted_modes(self):
        return [payload["mode"] for _, payload in self.calls if payload is not None]


class FakeViewerThread:
    """Keep logger lifecycle checks without starting another thread or HTTP client."""

    def __init__(self, target, args, **kwargs):
        self.stats = args[-1]
        self.stop = args[3]

    def start(self):
        self.stats["records"] = 1

    def join(self, timeout=None):
        if not self.stop.is_set():
            raise AssertionError("Logger must receive stop before join")

    def is_alive(self):
        return False


class TrialCaptureTests(unittest.TestCase):
    def run_fake(self, board, event, callback=None):
        with TemporaryDirectory(prefix="optical-trial-test-") as temporary:
            output = Path(temporary) / "capture"
            args = SimpleNamespace(
                output=output, url="http://192.0.2.1", viewer_url="http://127.0.0.1:1",
                device_id=DEVICE_ID, seconds=4.0, motion_plan="offline test only",
                cancel_event=event, progress_callback=callback,
            )
            with patch.object(handheld, "Client", return_value=board), \
                    patch.object(handheld.threading, "Thread", FakeViewerThread), \
                    patch("http.client.HTTPConnection", side_effect=AssertionError("Network forbidden in tests")), \
                    redirect_stdout(io.StringIO()):
                status = handheld.run(args)
            summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
            stage_path = output / "01_both_summary.json"
            stage = json.loads(stage_path.read_text(encoding="utf-8")) if stage_path.exists() else None
        self.assertTrue(board.closed)
        return status, summary, stage

    def test_cancel_before_preflight_never_posts_led_command(self):
        board, event = FakeBoard(), threading.Event()
        event.set()
        with patch.object(handheld, "preflight") as preflight:
            status, summary, stage = self.run_fake(board, event)
        preflight.assert_not_called()
        self.assertEqual(board.posted_modes, [])
        self.assertEqual(status, 0)
        self.assertTrue(summary["cancelled"])
        self.assertFalse(summary["led_touched"])
        self.assertFalse(summary["complete"])
        self.assertFalse(summary["restore_verified"])
        self.assertIsNone(stage)

    def test_cancel_after_applied_restores_and_checks_final_get(self):
        board, event, progress = FakeBoard(), threading.Event(), []

        def callback(stage, details):
            progress.append(stage)
            if stage == "applied":
                event.set()

        status, summary, stage = self.run_fake(board, event, callback)
        self.assertEqual(status, 0)
        self.assertEqual(board.posted_modes, ["both", "restore"])
        self.assertTrue(summary["cancelled"])
        self.assertTrue(summary["restore_verified"])
        self.assertFalse(summary["complete"])
        self.assertFalse(summary["capture_complete"])
        self.assertFalse(stage["complete"])
        self.assertEqual(progress, ["preflight", "applied", "restoring", "restored"])
        restore_index = next(i for i, (_, p) in enumerate(board.calls) if p and p["mode"] == "restore")
        self.assertEqual(board.calls[restore_index + 1], ("/api/led-test", None))
        self.assertEqual(summary["restore"]["command_id"], summary["restore"]["output_command_id"])
        self.assertFalse(any("after=" in path for path, _ in board.calls))

    def test_progress_callback_failure_cannot_skip_recovery(self):
        board, event, seen = FakeBoard(), threading.Event(), []

        def callback(stage, details):
            seen.append(stage)
            if stage == "applied":
                event.set()
            raise RuntimeError("simulated UI callback failure")

        status, summary, _ = self.run_fake(board, event, callback)
        self.assertEqual(status, 0)
        self.assertEqual(board.posted_modes, ["both", "restore"])
        self.assertTrue(summary["restore_verified"])
        self.assertIn("restoring", seen)
        self.assertIn("restored", seen)

    def test_failed_restore_is_not_reported_as_success(self):
        board, event = FakeBoard(fail_restore=True), threading.Event()
        status, summary, _ = self.run_fake(
            board, event, lambda stage, _: event.set() if stage == "applied" else None)
        self.assertEqual(status, 1)
        self.assertTrue(summary["cancelled"])
        self.assertTrue(summary["led_touched"])
        self.assertFalse(summary["restore_verified"])
        self.assertFalse(summary["complete"])
        self.assertIn("restore connection failure", summary["restore_error"])

    def test_acknowledged_restore_requires_matching_final_readback(self):
        board, event = FakeBoard(bad_readback=True), threading.Event()
        status, summary, _ = self.run_fake(
            board, event, lambda stage, _: event.set() if stage == "applied" else None)
        self.assertEqual(board.posted_modes, ["both", "restore"])
        self.assertEqual(status, 1)
        self.assertFalse(summary["restore_verified"])
        self.assertFalse(summary["complete"])
        self.assertIn("GET", summary["restore_error"])

    def test_replaced_active_command_is_not_overwritten(self):
        board, event = FakeBoard(), threading.Event()

        def callback(stage, details):
            if stage == "applied":
                board.replace_with_another_test()
                event.set()

        status, summary, _ = self.run_fake(board, event, callback)
        self.assertEqual(status, 1)
        self.assertEqual(board.posted_modes, ["both"])
        self.assertTrue(board.led["active"])
        self.assertEqual(board.led["command_id"], 200)
        self.assertFalse(summary["restore_verified"])
        self.assertIn("其他测试", summary["restore_error"])

    def test_lost_start_reply_still_attempts_restore(self):
        board, event = FakeBoard(lose_start_reply=True), threading.Event()
        status, summary, _ = self.run_fake(board, event)
        self.assertEqual(status, 1)
        self.assertEqual(board.posted_modes, ["both", "restore"])
        self.assertTrue(summary["led_touched"])
        self.assertTrue(summary["restore_verified"])
        self.assertFalse(summary["complete"])
        self.assertIn("reply was lost", summary["error"])

    def test_restore_acknowledgement_ignores_set_cancel_event(self):
        board, event = FakeBoard(), threading.Event()
        event.set()
        value = await_output(board, copy.deepcopy(board.led), DEVICE_ID,
                             restore=True, cancel_event=event)
        self.assertFalse(value["active"])
        self.assertEqual(board.calls, [])

    def test_supported_firmware_preflight_and_requested_profile(self):
        for version in ('0.6.3-n8r8','0.6.4-n8r8','0.6.5-n8r8','0.6.6-n8r8'):
            with self.subTest(version=version):
                board,event=FakeBoard(version=version),threading.Event()
                status,summary,_=self.run_fake(board,event,
                    lambda stage,_:event.set() if stage=='applied' else None)
                self.assertEqual(status,0)
                self.assertTrue(summary['restore_verified'])
                payload=next(payload for _,payload in board.calls if payload and payload['mode']=='both')
                if version=='0.6.3-n8r8':
                    self.assertNotIn('profile',payload)
                    self.assertEqual(summary['profile'],'slow')
                else:
                    self.assertEqual(payload['profile'],'fast')
                    self.assertEqual(summary['profile'],'fast')

    def test_preflight_still_rejects_mismatched_or_unsupported_firmware(self):
        for board in (FakeBoard(version='0.6.6-n8r8',ota_version='0.6.5-n8r8'),
                      FakeBoard(version='0.6.7-n8r8')):
            with self.subTest(version=board.version,ota=board.ota_version):
                status,summary,_=self.run_fake(board,threading.Event())
                self.assertEqual(status,1)
                self.assertEqual(board.posted_modes,[])
                self.assertIn('matching firmware',summary['error'])

    def test_led_diagnostic_timeout_is_not_reported_as_wrong_identity(self):
        board = FakeBoard(version='0.6.6-n8r8')
        original_request = board.request

        def request(path, payload=None, text=False):
            if path == '/api/led-test' and payload is None:
                raise TimeoutError('simulated lamp status timeout')
            return original_request(path, payload, text)

        with patch.object(board, 'request', side_effect=request):
            status, summary, _ = self.run_fake(board, threading.Event())
        self.assertEqual(status, 1)
        self.assertEqual(board.posted_modes, [])
        self.assertIn('led diagnostic unavailable', summary['error'])
        self.assertIn('simulated lamp status timeout', summary['error'])
        self.assertNotIn('identity', summary['error'].lower())

    def test_fast_profile_requires_acknowledgement_and_restores_after_mismatch(self):
        board=FakeBoard(version='0.6.6-n8r8',acknowledge_profile=False)
        status,summary,_=self.run_fake(board,threading.Event())
        self.assertEqual(status,1)
        self.assertEqual(board.posted_modes,['both','restore'])
        self.assertTrue(summary['restore_verified'])
        self.assertIn('快速编码档位',summary['error'])


if __name__ == "__main__":
    unittest.main()
