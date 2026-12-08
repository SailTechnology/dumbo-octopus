"""Online observation and archive identity guards; no network or device control."""
import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import urllib.error

spec = importlib.util.spec_from_file_location("optical_link", Path(__file__).resolve().parents[1] / "optical_link.py")
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def state(phase="recording", **changes):
    return {"protocol": "optical_link_v1", "device_id": "001122334455", "boot_id": 17, "session_id": 5,
            "state": phase, "eye": 1, "channel": 2, "packets_count": 3, "decoder_inflight": False,
            "last_packet": {"x_cm": 123.4, "y_cm": 567.8, "sequence": 8, "test": True}, **changes}


class Clock:
    def __init__(self): self.now = 0
    def read(self): return self.now
    def sleep(self, seconds): self.now += seconds


class OnlineTest(unittest.TestCase):
    def setUp(self):
        output = Path(os.environ.get("OPTICAL_LINK_TEST_OUTPUT", "H:/Temp/Codex/octopus-optlink-online/tests"))
        output.mkdir(parents=True, exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(dir=output)
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.clock = Clock()
        self.stdout = io.StringIO()
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(self.stdout))
        self.stack.enter_context(patch.object(mod.time, "monotonic", self.clock.read))
        self.stack.enter_context(patch.object(mod.time, "sleep", self.clock.sleep))
        self.control = self.stack.enter_context(patch.object(mod, "control"))

    def saved(self, run):
        return ([json.loads(line) for line in (run / "status.jsonl").read_text(encoding="utf-8").splitlines()],
                json.loads((run / "summary.json").read_text(encoding="utf-8")))

    def test_scan_record_freeze_downloads_same_session_and_logs_cm(self):
        scan = state("scanning", packets_count=0, last_packet=None, scan_channel_index=2,
                     scan_channels_completed=2, scan_results=[{}, {}, {"packets": 1, "amplitude_counts": 1234}])
        with patch.object(mod, "status", side_effect=[scan, state(), state("frozen", reason="completed")]), \
                patch.object(mod, "download", return_value=self.root / "complete") as download:
            run = mod.watch("http://fake", self.root, download_on_finish=True, expected=scan)
        events, summary = self.saved(run)
        self.assertEqual([e["kind"] for e in events], ["status", "status", "status", "download_verified"])
        self.assertEqual(summary["result"], "frozen")
        self.assertEqual(summary["polls"], 3)
        self.assertEqual(summary["board_reason"], "completed")
        download.assert_called_once_with("http://fake", run, expected=mod.identity(scan))
        self.assertIn("X=123.4 cm Y=567.8 cm", self.stdout.getvalue())
        self.assertIn("测试坐标", self.stdout.getvalue())
        self.control.assert_not_called()

    def test_network_gap_marks_missing_status_and_then_resumes_same_session(self):
        with patch.object(mod, "status", side_effect=[state(), urllib.error.URLError("disconnected"), state(), state("frozen")]):
            run = mod.watch("http://fake", self.root)
        events, summary = self.saved(run)
        self.assertEqual([e["kind"] for e in events], ["status", "connection_error", "status", "status"])
        self.assertNotIn("status", events[1])
        self.assertEqual(summary["connection_errors"], 1)
        self.assertIn("当前坐标未更新", self.stdout.getvalue())
        self.control.assert_not_called()

    def test_identity_change_never_rebinds_or_downloads_other_session(self):
        for key, value in [("device_id", "112233445566"), ("boot_id", 18), ("session_id", 6)]:
            with self.subTest(key=key), patch.object(mod, "status", side_effect=[state(), state("frozen", **{key: value})]), \
                    patch.object(mod, "download") as download, self.assertRaisesRegex(ValueError, "会话已改变"):
                mod.watch("http://fake", self.root, download_on_finish=True)
            download.assert_not_called()
        for run in self.root.iterdir():
            events, summary = self.saved(run)
            self.assertEqual(summary["result"], "error")
            self.assertEqual(events[-2]["kind"], "session_changed")

    def test_start_watch_passes_accepted_identity(self):
        self.control.return_value = state("scanning")
        with patch.object(mod, "watch", return_value=self.root) as watch, \
                patch("sys.argv", ["optical_link.py", "--url", "http://fake", "start", "--watch", "--download", "--output", str(self.root)]):
            mod.main()
        self.assertEqual(self.control.call_args.args, ("http://fake", "start"))
        self.assertTrue(self.control.call_args.kwargs["auto_select"])
        watch.assert_called_once_with("http://fake", self.root, download_on_finish=True, expected=self.control.return_value)

    def test_interruption_only_stops_observer(self):
        with patch.object(mod, "status", return_value=state()), patch.object(mod.time, "sleep", side_effect=KeyboardInterrupt), \
                patch.object(mod, "download") as download:
            run = mod.watch("http://fake", self.root, download_on_finish=True)
        events, summary = self.saved(run)
        self.assertEqual(summary["result"], "observer_stopped")
        self.assertEqual(events[-1]["kind"], "observer_stopped")
        self.control.assert_not_called(); download.assert_not_called()

    def test_timeout_preserves_log_without_claiming_completion(self):
        with patch.object(mod, "status", side_effect=[state(), urllib.error.URLError("down")]), \
                patch.object(mod, "download") as download, self.assertRaises(TimeoutError):
            mod.watch("http://fake", self.root, interval=.5, timeout_s=1, download_on_finish=True)
        events, summary = self.saved(next(self.root.iterdir()))
        self.assertEqual(summary["result"], "error")
        self.assertEqual(events[-1]["kind"], "error")
        download.assert_not_called(); self.control.assert_not_called()

    def test_frozen_decoder_inflight_is_waited_before_download(self):
        with patch.object(mod, "status", side_effect=[state("frozen", decoder_inflight=True), state("frozen")]), \
                patch.object(mod, "download", return_value=self.root / "data") as download:
            run = mod.watch("http://fake", self.root, download_on_finish=True)
        self.assertEqual(self.saved(run)[1]["polls"], 2)
        download.assert_called_once()

    def test_download_identity_change_between_watch_and_download_is_rejected(self):
        with patch.object(mod, "status", return_value=state("frozen", session_id=6)), \
                self.assertRaisesRegex(ValueError, "session changed before download"):
            mod.download("http://fake", self.root, expected=state("frozen"))
        self.assertFalse(list(self.root.iterdir()))

    def test_lost_signal_does_not_present_old_coordinates_as_current(self):
        line = mod.online_line(state(signal_lost=True))
        self.assertIn("光信号丢失", line)
        self.assertNotIn("123.4", line)

    def test_rescan_and_relock_hide_previous_route_coordinates(self):
        for changes in ({"state":"scanning","rescan_active":True},
                        {"state":"locking","rescan_active":True},
                        {"state":"recording","current_packet_available":False}):
            with self.subTest(changes=changes):
                self.assertNotIn("123.4",mod.online_line(state(**changes)))

    def test_400_start_requests_periodic_rescan_and_margin(self):
        self.control.return_value=state("scanning")
        with patch("sys.argv",["optical_link.py","--url","http://fake","start","--bitrate","400","--switch-margin-pct","25"]):
            mod.main()
        self.assertEqual(self.control.call_args.kwargs['rescan_interval_s'],2)
        self.assertEqual(self.control.call_args.kwargs['scan_mode'],'interleaved')
        self.assertEqual(self.control.call_args.kwargs['crc_bits'],8)
        self.assertEqual(self.control.call_args.kwargs['switch_margin_pct'],25)

    def test_manual_route_cannot_silently_enable_rescanning(self):
        with patch("sys.argv",["optical_link.py","--url","http://fake","start","--eye","0","--channel","1","--rescan-interval-s","2"]), \
                contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            mod.main()
        self.control.assert_not_called()

    def test_invalid_polling_parameters_do_not_contact_device(self):
        with patch.object(mod, "status") as status:
            for options in ({"interval": 0}, {"interval": float("nan")}, {"timeout_s": 0}):
                with self.assertRaises(ValueError): mod.watch("http://fake", self.root, **options)
            status.assert_not_called()


if __name__ == "__main__": unittest.main()
