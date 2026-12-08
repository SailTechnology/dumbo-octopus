"""Replay pages emitted by production C HTTP handlers through the real CLI."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import contextlib
import io

root = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("optical_link", root / "地面站" / "optical_link.py")
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
fixture = Path(os.environ["OPTICAL_LINK_FIXTURE"])


class ArchiveTest(unittest.TestCase):
    def setUp(self):
        self.original = mod.request
        self.meta = json.loads((fixture / "status.json").read_text())
        self.corrupt = False
        def request(base, query=None, body=None):
            self.assertIsNone(body)
            if query is None: return json.dumps(self.meta).encode(), {}
            self.assertEqual(query["device_id"], self.meta["device_id"])
            part = query["part"]
            data = (fixture / (part + ".bin")).read_bytes()
            head = (fixture / (part + ".header")).read_text()
            return data[:-1] if self.corrupt else data, {"X-Optical-Link-Page": head}
        mod.request = request

    def tearDown(self): mod.request = self.original

    def test_production_pages_round_trip_and_archive_guard(self):
        with tempfile.TemporaryDirectory(dir=fixture) as tmp:
            run = mod.download("http://fake", Path(tmp))
            self.assertEqual((run / "raw.bin").read_bytes(), (fixture / "raw.bin").read_bytes())
            self.assertIn("1000000,123,1,2,1,7", (run / "raw.csv").read_text())
            self.assertEqual((run / "packets.bin").stat().st_size, 0)
            mod.verify_archive(run, self.meta)
            (run / "raw.bin").write_bytes(b"tampered")
            with self.assertRaises(ValueError): mod.verify_archive(run, self.meta)
            altered = dict(self.meta, boot_id=18)
            with self.assertRaises(ValueError): mod.verify_archive(run, altered)

    def test_bad_page_length_rejected(self):
        self.corrupt = True
        with tempfile.TemporaryDirectory(dir=fixture) as tmp, self.assertRaises(ValueError):
            mod.download("http://fake", Path(tmp))

    def test_full_60_second_production_pages_and_decoded_packet(self):
        meta = json.loads((fixture / "full-status.json").read_text())
        def from_c(base, query=None, body=None):
            self.assertIsNone(body)
            if query is None: return json.dumps(meta).encode(), {}
            stem = f"full-{query['part']}-{query['offset']}"
            return (fixture / (stem + ".bin")).read_bytes(), {"X-Optical-Link-Page": (fixture / (stem + ".header")).read_text()}
        mod.request = from_c
        with tempfile.TemporaryDirectory(dir=fixture) as tmp:
            run = mod.download("http://fake", Path(tmp))
            mod.verify_archive(run, meta)
            self.assertEqual((run / "raw.bin").stat().st_size, 126000 * 16)
            self.assertEqual((run / "imu.bin").stat().st_size, 50880 * 96)
            self.assertEqual((run / "depth.bin").stat().st_size, 3000 * 32)
            self.assertEqual(meta["packets_count"], 1)
            self.assertIn("65000,123.4,543.2,13,1,", (run / "packets.csv").read_text())

    def test_autolock_selection_and_quality_saved_with_recording(self):
        meta = json.loads((fixture / "autolock-status.json").read_text())
        def from_c(base, query=None, body=None):
            self.assertIsNone(body)
            if query is None: return json.dumps(meta).encode(), {}
            stem = f"autolock-{query['part']}-{query['offset']}"
            return (fixture / (stem + ".bin")).read_bytes(), {"X-Optical-Link-Page": (fixture / (stem + ".header")).read_text()}
        mod.request = from_c
        with tempfile.TemporaryDirectory(dir=fixture) as tmp:
            run = mod.download("http://fake", Path(tmp)); mod.verify_archive(run, meta)
            saved = json.loads((run / "metadata.json").read_text())
            self.assertEqual(saved["scan_channels_completed"], 8)
            self.assertTrue(saved["channel_locked"])
            self.assertTrue(saved["signal_lost"])
            self.assertEqual(saved["scan_results"], meta["scan_results"])
            selected = [r for r in saved["scan_results"] if r["selected"]]
            self.assertEqual([(r["eye"], r["channel"]) for r in selected], [(1, 0)])
            self.assertGreaterEqual(selected[0]["packets"], 2)
            self.assertEqual(saved["scan_results"][1]["result"], "saturated")
            self.assertEqual(saved["raw_count"], 20000)
            self.assertEqual(saved["begin_us"] - saved["locked_us"], 1000000)

    def test_online_monitor_downloads_production_frozen_session(self):
        meta = json.loads((fixture / "autolock-status.json").read_text())
        def from_c(base, query=None, body=None, timeout=30):
            self.assertIsNone(body)
            if query is None: return json.dumps(meta).encode(), {}
            stem = f"autolock-{query['part']}-{query['offset']}"
            return (fixture / (stem + ".bin")).read_bytes(), {"X-Optical-Link-Page": (fixture / (stem + ".header")).read_text()}
        mod.request = from_c
        with tempfile.TemporaryDirectory(dir=fixture) as tmp, contextlib.redirect_stdout(io.StringIO()):
            run = mod.watch("http://fake", Path(tmp), download_on_finish=True)
            summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["result"], "frozen")
            self.assertEqual(summary["session_id"], meta["session_id"])
            archive = Path(summary["download"])
            self.assertEqual(archive.parent, run)
            mod.verify_archive(archive, meta)
            self.assertEqual((archive / "raw.bin").stat().st_size, 20000 * 16)

    def test_periodic_rescan_history_survives_verified_download(self):
        meta=json.loads((fixture/'moving-status.json').read_text())
        def from_c(base,query=None,body=None):
            self.assertIsNone(body)
            if query is None:return json.dumps(meta).encode(),{}
            stem=f"moving-{query['part']}-{query['offset']}"
            return (fixture/(stem+'.bin')).read_bytes(),{'X-Optical-Link-Page':(fixture/(stem+'.header')).read_text()}
        mod.request=from_c
        with tempfile.TemporaryDirectory(dir=fixture) as tmp:
            run=mod.download('http://fake',Path(tmp));mod.verify_archive(run,meta)
            saved=json.loads((run/'metadata.json').read_text())
            self.assertEqual(saved['rescan_history'],meta['rescan_history'])
            self.assertEqual([x['result'] for x in saved['rescan_history']],
                             ['held_by_margin','switched','no_qualified_signal','interrupted'])
            self.assertEqual(saved['end_us']-saved['begin_us'],60000000)
            self.assertIn('ready_us',(run/'packets.csv').read_text().splitlines()[0])
            records=mod.FORMATS['raw'].iter_unpack((run/'raw.bin').read_bytes())
            self.assertTrue(any(row[-1]&8 for row in records))

    def test_fast_crc8_record_survives_verified_download(self):
        meta=json.loads((fixture/'fast-status.json').read_text())
        def from_c(base,query=None,body=None):
            self.assertIsNone(body)
            if query is None:return json.dumps(meta).encode(),{}
            stem=f"fast-{query['part']}-{query['offset']}"
            return (fixture/(stem+'.bin')).read_bytes(),{'X-Optical-Link-Page':(fixture/(stem+'.header')).read_text()}
        mod.request=from_c
        with tempfile.TemporaryDirectory(dir=fixture) as tmp:
            run=mod.download('http://fake',Path(tmp));mod.verify_archive(run,meta)
            saved=json.loads((run/'metadata.json').read_text())
            self.assertEqual(saved['crc_bits'],8);self.assertEqual(saved['frame_bytes'],7)
            self.assertEqual(saved['packet_period_ms'],164);self.assertEqual(saved['scan_mode'],'interleaved')
            self.assertEqual(saved['rescan_history'],meta['rescan_history'])
            self.assertEqual([x['result'] for x in saved['rescan_history']],
                             ['probe_kept_route','switched','candidate_rejected','switched','interrupted'])
            import csv
            with (run/'packets.csv').open() as f: rows=list(csv.DictReader(f))
            self.assertTrue(rows)
            self.assertTrue(all(len(r['wire_hex'])==14 and int(r['end_us'])-int(r['start_us'])==140000 for r in rows))
            self.assertTrue(all(r['source_ms16_unsynced']=='' for r in rows))

    def test_cli_defaults_to_auto_and_requires_both_manual_arguments(self):
        with patch.object(mod, "control", return_value={}) as control, contextlib.redirect_stdout(io.StringIO()):
            with patch("sys.argv", ["optical_link.py", "--url", "http://fake", "start"]): mod.main()
            self.assertTrue(control.call_args.kwargs["auto_select"])
            self.assertNotIn("eye", control.call_args.kwargs)
            with patch("sys.argv", ["optical_link.py", "--url", "http://fake", "start", "--eye", "1", "--channel", "3"]): mod.main()
            self.assertNotIn("auto_select", control.call_args.kwargs)  # Compatible with the earlier manual firmware.
            self.assertEqual(control.call_args.kwargs["channel"], 3)
            control.reset_mock()
            with contextlib.redirect_stderr(io.StringIO()), patch("sys.argv", ["optical_link.py", "--url", "http://fake", "start", "--eye", "1"]), self.assertRaises(SystemExit): mod.main()
            control.assert_not_called()

    def test_auto_rejects_old_firmware_before_post(self):
        with patch.object(mod, "status", return_value={"protocol": "optical_link_v1"}), patch.object(mod, "request") as request:
            with self.assertRaisesRegex(ValueError, "1.1.4-optlock"):
                mod.control("http://fake", "start", auto_select=True)
            request.assert_not_called()


if __name__ == "__main__": unittest.main()
