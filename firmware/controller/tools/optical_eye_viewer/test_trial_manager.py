"""Offline lifecycle checks; injected runners never connect to a real board."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

from trial_manager import TrialManager


class Clock:
    def __init__(self):
        self.value = 1000.0

    def __call__(self):
        return self.value


class FakeMonitor:
    def __init__(self, clock):
        self.lock = threading.Lock()
        self.url = "http://192.168.50.123"
        self.device_id = "ac276ed30abc"
        self.generation = 3
        self.board = {"device_id": self.device_id}
        self.eyes = {"eyes": [{"online": True, "fresh": True}]}
        self.error = ""
        self.last_ok = self.last_state = clock()
        self.last_frame_by_eye = [clock(), 0]
        self.fusion = FakeFusion()


class FakeFusion:
    def __init__(self):
        self.lock = threading.RLock()
        self.record_file = self.record_path = self.last_record = None
        self.active = False
        self.starts = self.stops = 0

    def start_recording(self, duration_s):
        with self.lock:
            if self.record_file:
                raise RuntimeError('联合记录已经开始')
            if self.active:
                raise RuntimeError('请先停止融合')
            self.starts += 1
            self.record_file = object()
            self.record_path = Path(f'fixture-joint-{self.starts}.jsonl')
            return self.snapshot()

    def stop_recording(self):
        with self.lock:
            if self.record_file:
                self.record_file = None
                self.stops += 1
                self.last_record = {'path': str(self.record_path), 'sha256': '0'*64,
                                    'counts': {'imu_samples': 1, 'optical_frame': 1}}
            return self.snapshot()

    def snapshot(self):
        with self.lock:
            return {'recording': self.record_file is not None,
                    'record_path': str(self.record_path) if self.record_file else None,
                    'last_record': self.last_record}


class ControlledBench:
    def __init__(self, clock, monitor, *, restore_ok=True, complete=True):
        self.clock, self.monitor = clock, monitor
        self.restore_ok, self.complete = restore_ok, complete
        self.entered = threading.Event()
        self.apply = threading.Event()
        self.applied = threading.Event()
        self.finish = threading.Event()
        self.restoring = threading.Event()
        self.allow_restore = threading.Event()
        self.args = None
        self.calls = 0

    def __call__(self, args):
        self.args = args
        self.calls += 1
        # A runner must be able to take the monitor lock itself. Acquisition
        # and final restoration can make blocking requests in the real bench.
        if not self.monitor.lock.acquire(blocking=False):
            raise RuntimeError("manager held monitor lock while invoking bench")
        self.monitor.lock.release()
        args.output.mkdir(parents=True, exist_ok=False)
        args.progress_callback("preflight", {})
        self.entered.set()
        touched = False
        while not self.apply.wait(.005):
            if args.cancel_event.is_set():
                break
        if not args.cancel_event.is_set():
            touched = True
            args.progress_callback("applied", {"applied_monotonic": self.clock()})
            self.applied.set()
            while not self.finish.wait(.005):
                if args.cancel_event.is_set():
                    break
            args.progress_callback("restoring", {})
            self.restoring.set()
            if not self.allow_restore.wait(3):
                raise RuntimeError("test did not release restoration")
            if self.restore_ok:
                args.progress_callback("restored", {"restore_verified": True})
        cancelled = args.cancel_event.is_set()
        summary = {"complete": self.complete and not cancelled and self.restore_ok,
                   "cancelled": cancelled, "led_touched": touched,
                   "restore_verified": touched and self.restore_ok}
        if touched and not self.restore_ok:
            summary["restore_error"] = "fake restore GET failed"
        (args.output / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
        (args.output / "01_both.csv").write_bytes(b"seq,voltage_A_V\n1,0.6\n")
        return 0 if self.restore_ok else 1


class TrialManagerTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.clock = Clock()
        self.monitor = FakeMonitor(self.clock)
        self.jobs = []

    def tearDown(self):
        for manager, bench in self.jobs:
            bench.allow_restore.set()
            manager.shutdown(2)
        self.temporary.cleanup()

    def create(self, **kwargs):
        bench = ControlledBench(self.clock, self.monitor, **kwargs)
        manager = TrialManager(self.monitor, runner=bench, clock=self.clock,
                               output_root=Path(self.temporary.name))
        self.jobs.append((manager, bench))
        return manager, bench

    def wait_terminal(self, manager):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            state = manager.snapshot()
            if not state["recording"]:
                return state
            time.sleep(.005)
        self.fail("background trial did not finish")

    def test_mutual_exclusion_timer_and_cancel_wait_for_restore(self):
        manager, bench = self.create()
        manager.start()
        self.assertTrue(bench.entered.wait(1))
        self.clock.value += 8
        self.assertEqual(manager.snapshot()["state"], "starting")
        self.assertEqual(manager.snapshot()["elapsed_s"], 0)
        self.assertIsNone(manager.export_csv())
        with self.assertRaises(RuntimeError):
            manager.start()
        bench.apply.set()
        self.assertTrue(bench.applied.wait(1))
        self.clock.value += 4.25
        running = manager.snapshot()
        self.assertEqual(running["state"], "running")
        self.assertEqual(running["elapsed_s"], 4.25)
        self.assertIsNone(running["remaining_s"])
        self.assertIsNone(running["duration_s"])
        stopped = manager.stop()
        self.assertTrue(bench.args.cancel_event.is_set())
        self.assertEqual(stopped["state"], "stopping")
        self.assertFalse(stopped["restore_verified"])
        self.assertTrue(bench.restoring.wait(1))
        with self.assertRaises(RuntimeError):
            manager.start()
        self.assertEqual(manager.shutdown(.001)["state"], "stopping")
        bench.allow_restore.set()
        final = self.wait_terminal(manager)
        self.assertEqual(final["state"], "stopped")
        self.assertTrue(final["restore_verified"])
        self.assertEqual(final["elapsed_s"], 4.25)
        self.assertIn(b"voltage_A_V", manager.export_csv())
        self.assertEqual(bench.calls, 1)
        self.assertIsNone(bench.args.seconds)
        self.assertTrue((bench.args.output / "manager_status.json").is_file())
        self.assertEqual(self.monitor.fusion.stops, 1)
        self.assertEqual(manager.summary()['joint_record']['path'], 'fixture-joint-1.jsonl')
        persisted = json.loads((bench.args.output / 'summary.json').read_text(encoding='utf-8'))
        self.assertEqual(persisted['joint_record']['sha256'], '0'*64)

    def test_manual_recording_runs_past_old_limit_and_accepts_full_brightness(self):
        manager, bench = self.create()
        bench.apply.set()
        manager.start(peak=255)
        self.assertTrue(bench.applied.wait(1))
        self.clock.value += 3600
        state = manager.snapshot()
        self.assertEqual(state['state'], 'running')
        self.assertEqual(state['elapsed_s'], 3600)
        self.assertIsNone(state['duration_s'])
        self.assertEqual(bench.args.get_peak(), 255)
        manager.set_peak(0)
        self.assertEqual(bench.args.get_peak(), 0)
        for invalid in (-1, 256, True, 2.5):
            with self.assertRaises(ValueError):
                manager.set_peak(invalid)
        manager.stop()
        bench.allow_restore.set()
        self.assertEqual(self.wait_terminal(manager)['state'], 'stopped')

    def test_cancel_before_applied_does_not_claim_restore(self):
        manager, bench = self.create()
        manager.start()
        self.assertTrue(bench.entered.wait(1))
        manager.stop()
        state = self.wait_terminal(manager)
        self.assertEqual(state["state"], "stopped")
        self.assertFalse(state["restore_verified"])
        self.assertEqual(state["elapsed_s"], 0)
        self.assertIn("尚未启动", state["message"])
        self.assertFalse(manager.summary()["led_touched"])

    def test_failed_restore_is_error_even_after_cancel(self):
        manager, bench = self.create(restore_ok=False)
        bench.apply.set()
        manager.start()
        self.assertTrue(bench.applied.wait(1))
        manager.stop()
        self.assertTrue(bench.restoring.wait(1))
        bench.allow_restore.set()
        state = self.wait_terminal(manager)
        self.assertEqual(state["state"], "error")
        self.assertFalse(state["restore_verified"])
        self.assertIn("fake restore GET failed", state["message"])
        stored = json.loads((bench.args.output / "manager_status.json").read_text(encoding="utf-8"))
        self.assertEqual(stored["trial_manager"]["state"], "error")
        manager.stop()
        self.assertEqual(manager.snapshot()["state"], "error")

    def test_completed_trial_exports_and_next_run_uses_new_directory(self):
        manager, bench = self.create()
        bench.apply.set()
        bench.finish.set()
        bench.allow_restore.set()
        manager.start()
        first = self.wait_terminal(manager)
        self.assertEqual(first["state"], "completed")
        self.assertIsNone(first["remaining_s"])
        self.assertTrue(first["restore_verified"])
        worker = manager._thread
        worker.join(1)
        manager.start()
        second = self.wait_terminal(manager)
        self.assertEqual(second["state"], "completed")
        self.assertNotEqual(first["output_name"], second["output_name"])
        self.assertEqual(len(list(Path(self.temporary.name).glob("*/summary.json"))), 2)

    def test_stale_or_wrong_identity_never_invokes_bench(self):
        manager, bench = self.create()
        self.monitor.last_frame_by_eye[0] -= 2
        with self.assertRaises(ValueError):
            manager.start()
        self.assertEqual(manager.snapshot()["state"], "error")
        self.assertEqual(bench.calls, 0)
        self.assertFalse(manager.summary()["led_touched"])
        self.monitor.last_frame_by_eye[0] = self.clock()
        self.monitor.board["device_id"] = "001122334455"
        with self.assertRaises(ValueError):
            manager.start()
        self.assertEqual(bench.calls, 0)
        self.assertEqual(len(list(Path(self.temporary.name).glob("*/summary.json"))), 2)

    def test_unhandled_runner_failure_is_persisted(self):
        def broken_runner(args):
            raise RuntimeError("fake capture process exception")
        manager = TrialManager(self.monitor, runner=broken_runner, clock=self.clock,
                               output_root=Path(self.temporary.name))
        manager.start()
        state = self.wait_terminal(manager)
        manager.shutdown(1)
        self.assertEqual(state["state"], "error")
        self.assertFalse(state["restore_verified"])
        self.assertIn("fake capture process exception", state["message"])
        self.assertTrue(list(Path(self.temporary.name).glob("*/summary.json")))

    def test_identity_is_normalized_for_bench_contract(self):
        manager, bench = self.create()
        self.monitor.device_id = self.monitor.device_id.upper()
        self.monitor.board["device_id"] = self.monitor.device_id
        bench.apply.set()
        bench.finish.set()
        bench.allow_restore.set()
        manager.start()
        self.assertEqual(self.wait_terminal(manager)["state"], "completed")
        self.assertEqual(bench.args.device_id, "ac276ed30abc")

    def test_existing_recording_is_never_taken_over_or_stopped(self):
        manager, bench = self.create()
        self.monitor.fusion.start_recording(30)
        with self.assertRaisesRegex(RuntimeError, '联合记录已经开始'):
            manager.start()
        self.assertEqual(bench.calls, 0)
        self.assertEqual(self.monitor.fusion.stops, 0)
        self.assertTrue(self.monitor.fusion.record_file)

    def test_active_fusion_requires_explicit_stop_before_trial(self):
        manager, bench = self.create()
        self.monitor.fusion.active = True
        with self.assertRaisesRegex(RuntimeError, '停止融合'):
            manager.start()
        self.assertEqual(bench.calls, 0)
        self.assertTrue(self.monitor.fusion.active)

    def test_replaced_joint_recording_is_not_closed_by_trial(self):
        manager, bench = self.create()
        manager.start()
        self.assertTrue(bench.entered.wait(1))
        self.monitor.fusion.stop_recording()
        self.monitor.fusion.start_recording(30)
        # The older record remains identifiable even while another recording
        # is open. Finishing this trial must leave that other stream untouched.
        manager.stop()
        final = self.wait_terminal(manager)
        self.assertEqual(final['state'], 'stopped')
        self.assertEqual(self.monitor.fusion.stops, 1)
        self.assertTrue(self.monitor.fusion.record_file)
        self.assertEqual(str(self.monitor.fusion.record_path), 'fixture-joint-2.jsonl')
        self.assertEqual(manager.summary()['joint_record']['path'], 'fixture-joint-1.jsonl')


if __name__ == "__main__":
    unittest.main()
