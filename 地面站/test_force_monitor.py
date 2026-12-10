import csv
import hashlib
import json
import struct
import tempfile
import time
import unittest
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
from urllib.parse import parse_qs, urlsplit
from force_monitor import ForceMonitor, ForceTail, Watch, envelope, schedule
from force_archive import LOGS, LOG_PAGE_ROWS, export_session, recover_board, sha


FMT=dict(axes=["A","B","C"],time="T",encoding="utf-8-sig",delimiter=",",time_unit="ms",unit="N",
         body_from_sensor=[[0,0,1],[1,0,0],[0,1,0]],reaction_sign=-1,clip_abs_native=[2,2,2],
         verified=True,sync={"mode":"markers"},marker="M",threshold=.5)
G=dict(condition_id="C001",label="基准",index=0,count=401,timing=dict(effective_start_s=1,
       effective_end_s=6,cycles=5,superperiod_s=1,stop_ack_earliest_s=8))


class TestForceMonitor(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)
        self.file=self.root/"厂商.csv"

    def test_partial_row_stale_and_history(self):
        self.file.write_bytes(b"T,A,B,C,M\r\n0,.1,.2,.3,0\n2,.4")
        w=Watch(self.root,ForceTail(self.file,FMT),False,[])
        self.assertEqual(w.snapshot(30)["signal"],"waiting")
        with self.file.open("ab") as f:f.write(b",.2,.3,1\n10,.1,.2,.3,0\r\n20,.2")
        r=w.snapshot(30)
        self.assertEqual(r["count"],1)
        self.assertEqual(r["latest"][:4],[.01,-300.,-100.,-200.])
        with self.file.open("ab") as f:f.write(b",.2,.3,1\n")
        self.assertEqual(w.snapshot(30)["count"],2)
        self.assertEqual(len(w.tail.edges),1)
        w.tail.last_new-=3
        self.assertEqual(w.snapshot(30)["signal"],"stale")
        self.file.write_text("T,A,B,C,M\n")
        self.assertEqual(w.snapshot(30)["signal"],"error")

    def test_new_utf16_and_invalid_data(self):
        tail=ForceTail(self.file,{**FMT,"encoding":"utf-16"})
        tail.tick()
        self.file.write_bytes("T,A,B,C,M\r\n1,.1,.2,.3,0\r\n".encode("utf-16"))
        tail.tick()
        self.assertEqual(tail.count,1)
        with self.file.open("ab") as f:f.write("10,2,.1,.1,0\r\n".encode("utf-16-le"))
        tail.tick()
        self.assertIn("量程",tail.error)
        with self.assertRaises(ValueError):ForceTail(self.file,{**FMT,"verified":False})

    def test_envelope_keeps_peak_and_gap(self):
        points=[[n*.01,1000. if n==522 else 0.,0.,0.,n==801] for n in range(2000)]
        out=envelope(points,30)
        self.assertTrue(any(r[1]==1000 for r in out))
        self.assertTrue(any(r[4] for r in out))
        self.assertLessEqual(len(out),640)

    def test_source_precedence_and_identity(self):
        root=self.root/"批次"
        root.mkdir()
        m=dict(mode="real",groups=[G]*4,dt_ms=20,run_id="bc"*16,device_id="test",wave_sha256="w")
        mf=root/"manifest.json";mf.write_text(json.dumps(m))
        stamp=datetime.now(timezone.utc).isoformat()
        ack=dict(protocol="fin_batch_v1",run_id=m["run_id"],device_id="test",boot_id=12,
                 manifest_sha256=hashlib.sha256(mf.read_bytes()).hexdigest(),wave_sha256="w",
                 state="delay",durable=True,delay_s=30,completed_groups=0)
        w=Watch(self.root,None,False,[])
        self.assertEqual(w.snapshot(30)["progress"]["source"],"none")
        (root/"arm_intent.json").write_text(json.dumps(dict(run_id=m["run_id"],boot_id=12,at=stamp)))
        (root/"arm_ack.json").write_text(json.dumps(ack))
        self.assertEqual(w.snapshot(30)["progress"]["source"],"estimated")
        self.assertEqual(w.snapshot(30)["progress"]["total"],4)
        w.board_update(dict(ack,state="gap",completed_groups=2))
        self.assertEqual(w.snapshot(30)["progress"]["group"],2)
        w.live_at-=5
        self.assertEqual(w.snapshot(30)["progress"]["source"],"estimated")
        w.board_update(dict(ack,boot_id=13))
        self.assertEqual(w.snapshot(30)["progress"]["source"],"unknown")
        (root/"collected").mkdir()
        (root/"collected/board.json").write_text(json.dumps(dict(ack,state="failed",reason="stopped")))
        self.assertEqual(w.snapshot(30)["progress"]["state"],"failed")

    def test_estimate_never_claims_complete(self):
        self.assertEqual(schedule([G],30,29)["phase"],"岸上倒计时")
        self.assertEqual(schedule([G],30,32)["phase"],"有效窗 2/5")
        self.assertIn("等待板端确认",schedule([G],30,50)["phase"])

    def test_marker_edges_do_not_slide_after_missing_one(self):
        tail=ForceTail(self.file,FMT)
        w=Watch(self.root,tail,False,[])
        w.man=dict(run_id="00"*16,device_id="x",wave_sha256="w")
        w.man_hash="m";w.groups=[dict(G,duration=8)]*4
        stamp=time.time();tail.attached=stamp-2
        intent=dict(boot_id=3,run_id="00"*16,at=datetime.fromtimestamp(stamp,timezone.utc).isoformat())
        ack=dict(intent,protocol="fin_batch_v1",device_id="x",wave_sha256="w",manifest_sha256="m",
                 delay_s=10,durable=True,state="delay")
        rec={"arm_intent.json":intent,"arm_ack.json":ack,"预检通过.json":{"evidence_sha256":{"common_clock_file":"hash"}}}
        with patch.object(w,"receipt",side_effect=lambda p:rec[p.name]):
            tail.edges.extend([(102.,stamp+2),(106.,stamp+6),(125.4,stamp+25.4)])
            self.assertEqual(w.optical_progress()["done"],1)
            self.assertEqual(w.optical_progress()["total"],4)
            tail.edges.append((161.2,stamp+61.2))
            self.assertNotIn("done",w.optical_progress())

    def test_usb_missing_driver_fails_before_starting(self):
        session=self.root/"runs"/"R01"
        session.mkdir(parents=True)
        (session/"测力配置.json").write_text("{}")
        monitor=ForceMonitor(self.root)
        missing={name:None for name in ("usb","usb.core","usb.util","libusb_package")}
        with patch.dict("sys.modules",missing):
            with self.assertRaisesRegex(ValueError,"缺少 USB 采集依赖"):
                monitor.open({"mode":"usb","session":"R01"})
        self.assertFalse((session/"USB采集").exists())

    def test_wave_identity_and_archive_retry(self):
        session=self.root
        batch=session/"批次"
        batch.mkdir()
        wave=batch/"wave.u16le"
        wave.write_bytes(struct.pack("<5H",1500,1510,1520,1530,1540)*401)
        m=dict(mode="real",run_id="a"*32,device_id="test",dt_ms=20,count=401,wave_sha256=sha(wave),
               config={"channel":[2,1,3,0]},groups=[dict(G,offset=0)])
        manifest=batch/"manifest.json"
        manifest.write_text(json.dumps(m))
        w=Watch(session,None,False,[])
        w.batch_info()
        self.assertEqual(w.trajectory({"group":1})["points"][0],[0,1520,1510,1530,1500])
        bad_wave=batch/"bad.u16le"
        bad_wave.write_bytes(b"\x00"*wave.stat().st_size)
        bad_wave.replace(wave)
        with self.assertRaisesRegex(ValueError,"SHA-256"):
            w.trajectory({"group":1})
        wave.write_bytes(struct.pack("<5H",1500,1510,1520,1530,1540)*401)
        s=dict(protocol="fin_batch_v1",state="failed",device_id="test",run_id=m["run_id"],
               wave_sha256=m["wave_sha256"],manifest_sha256=sha(manifest),boot_id=7,trial_boot=7,
               trace_available=True,completed_groups=0,armed_us=1000000,
               group_records=[[1,1,0,401,12000000,0,1,0,0,0,0]])
        for _,key,_,_ in LOGS:
            s[key]=1
        s["imu_rows"] = LOG_PAGE_ROWS + 1
        def request(path):
            if path=="/api/fin-batch":
                return s
            query = parse_qs(urlsplit(path).query)
            kind = query["kind"][0]
            offset = int(query["offset"][0])
            key, cols = next((key, cols) for name, key, _, cols in LOGS if name == kind)
            rows = [[i] + [0] * (len(cols) - 1) for i in range(offset, min(offset + LOG_PAGE_ROWS, s[key]))]
            return dict(run_id=s["run_id"], boot_id=7, wave_sha256=s["wave_sha256"],
                        offset=offset, total=s[key], rows=rows)
        def bad_request(path):
            response=request(path)
            return dict(response,boot_id=8) if path.startswith("/api/fin-batch-log") else response
        with self.assertRaisesRegex(ValueError,"身份"):
            recover_board(batch,bad_request)
        self.assertFalse((batch/"collected").exists())
        def interrupted_request(path):
            response = request(path)
            if response.get("offset") == LOG_PAGE_ROWS:
                raise TimeoutError("Wi-Fi interrupted")
            return response
        with self.assertRaises(TimeoutError):
            recover_board(batch, interrupted_request)
        self.assertFalse((batch / "collected").exists())
        def changed_board(path):
            return dict(request(path), boot_id=8, trial_boot=8)
        with self.assertRaisesRegex(ValueError, "身份"):
            recover_board(batch, changed_board)
        def resume_request(path):
            self.assertNotIn("kind=imu&offset=0", path)
            return request(path)
        self.assertEqual(recover_board(batch, resume_request), s)
        with (batch / "collected" / "imu.csv").open(encoding="utf-8-sig", newline="") as file:
            rows = list(csv.DictReader(file))
        self.assertEqual([int(row["time_us"]) for row in rows], list(range(s["imu_rows"])))
        self.assertEqual(recover_board(batch,None),s)
        (session/"测力配置.json").write_text("{}")
        self.file.write_text("T,Fx,Fy,Fz\n0,1,2,3\n")
        receipt=export_session(session,s,vendor_file=self.file)
        self.assertEqual(receipt["state"],"failed")
        self.assertEqual(receipt["imu_rows"],s["imu_rows"])
        self.assertEqual(receipt["alignment"]["method"],"unavailable")
        self.assertEqual(export_session(session,s),receipt)
