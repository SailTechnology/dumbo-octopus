import json
from pathlib import Path
import tempfile
import unittest

from joint_capture import (JointCaptureClient, StreamUnsupported, WIRE_HEADER, WIRE_FRAME,
                           EYE_WIRE_HEADER, EYE_WIRE_TIMES, decode_binary_batch,
                           decode_optical_binary_batch)


COLUMNS = ["seq", "clock_epoch", "sensor_time_us", "board_time_us", "fifo_read_us",
           "dt_us", "timebase_scale", "timebase_rms_us", "flags", "calibration_revision",
           "accel_mps2", "gyro_rps", "raw_accel_mps2", "raw_gyro_rps", "attitude_quaternion"]


def batch(first=1, count=3, boot=123, epoch=1, flags=5, latest=None, lost=0, revision=0):
    return {"schema": 1, "device_id": "test-board", "board_boot_id": boot,
            "clock_epoch": epoch, "timebase": "esp_timer_us", "available": True,
            "sensor_ready": True, "board_now_us": 2_000_000 + (first+count)*1250,
            "latest_seq": first+count-1 if latest is None else latest,
            "oldest_seq": first, "lost": lost, "cursor_ahead": False, "columns": COLUMNS,
            "frames": [[i, epoch, i*1250, 2_000_000+i*1250 if flags & 1 else 0,
                        2_001_000+i*1250, 1250, 1.0, 80, flags, revision,
                        [0, 0, 9.8], [0, .1, 0], [0, 0, 9.8], [0, .1, 0], [1, 0, 0, 0]]
                       for i in range(first, first+count)]}


class FakeClient(JointCaptureClient):
    def __init__(self, batches, **kwargs):
        super().__init__("http://test-board", "test-board", **kwargs)
        self.responses = list(batches)
        self.paths = []

    def _get(self, path):
        self.paths.append(path)
        response = self.responses.pop(0)
        if isinstance(response, Exception):
            raise response
        return response


class BinaryTransportTests(unittest.TestCase):
    def test_optical_payload_keeps_four_timestamps_and_signed_counts(self):
        header = EYE_WIRE_HEADER.pack(b"EYE1", 40, 37, 1, 0, 17, 123, 8, 4, 9, 3)
        counts = [-8388608, -1, 0, 8388607]
        row = (EYE_WIRE_TIMES.pack(3_100_004, 997, 1994, 2968) +
               b"".join(n.to_bytes(3, "little", signed=True) for n in counts) + bytes([254, 255, 0, 1, 1]))
        result = decode_optical_binary_batch(header + row)
        self.assertEqual((result["boot_id"],result["board_boot_id"],result["lost"]), (17,123,3))
        self.assertEqual(result["frames"], [{"seq": 8, "eye": 1, "raw_ch": counts,
                                            "read_us_ch": [3100004,3101001,3101998,3102972],
                                            "counter_ch": [254,255,0,1]}])
        with self.assertRaises(ValueError):
            decode_optical_binary_batch(header + row[:-1])

    def payload(self):
        header = WIRE_HEADER.pack(b"IMU1", 1, 80, 128, 1, 3, 123, 2, 9000, 1, 1, 0, 4096, b"abcd12345678")
        row = WIRE_FRAME.pack(1, 1250, 8000, 8100, 2, 4, 1250, 5, 1.008,
                             80., *[.1*i for i in range(12)], 1., 0., 0., 0.)
        return header+row

    def test_exact_wire_layout_all_channels_and_time(self):
        result = decode_binary_batch(self.payload())
        self.assertEqual(result["device_id"], "abcd12345678")
        self.assertEqual(result["board_boot_id"], 123)
        self.assertEqual(result["clock_epoch"], 2)
        row = JointCaptureClient._rows(result)[0]
        self.assertEqual(row["sensor_time_us"], 1250)
        self.assertEqual(row["board_time_us"], 8000)
        self.assertEqual(row["dt_us"], 1250)
        self.assertEqual(row["calibration_revision"], 4)
        self.assertAlmostEqual(row["gyro_rps"][0], .3, places=6)
        self.assertAlmostEqual(row["raw_gyro_rps"][2], 1.1, places=6)
        self.assertEqual(row["attitude_quaternion"], [1.,0.,0.,0.])

    def test_512_frame_page_and_client_negotiation(self):
        small = self.payload()
        fields = list(WIRE_HEADER.unpack_from(small))
        fields[4] = 512
        data = WIRE_HEADER.pack(*fields) + small[80:]*512
        self.assertEqual(len(decode_binary_batch(data)["frames"]),512)
        one,two = batch(),batch(4)
        one["transport"] = two["transport"] = "delta_v1"
        client = FakeClient([one,two])
        client.poll();client.poll()
        self.assertIn("limit=512",client.paths[-1])

    def test_packed_imu_matches_full_wire_and_rejects_truncation(self):
        raw=self.payload()
        header=list(WIRE_HEADER.unpack_from(raw));header[0]=b"IMD1";header[4]=2
        # All groups selected explicitly, then an identical row with no changes.
        body=WIRE_HEADER.pack(*header)+b"\xff\xff"+b"".join(
            b"\xff"+raw[80+i:88+i] for i in range(0,128,8))+b"\0\0"
        frames=decode_binary_batch(body)["frames"]
        self.assertEqual(frames,decode_binary_batch(raw)["frames"]*2)
        for invalid in (body[:-1],body+b"x",body[:82],body[:82]+b"\0"):
            with self.assertRaises(ValueError):decode_binary_batch(invalid)

    def test_rejects_partial_or_wrong_version_payload(self):
        for data in [b"", self.payload()[:-1], self.payload()+b"x", b"bad!"+self.payload()[4:]]:
            with self.assertRaises(ValueError):
                decode_binary_batch(data)


class JointCaptureTests(unittest.TestCase):
    def test_tail_start_and_complete_pagination(self):
        client = FakeClient([batch(100, 3, latest=107), batch(103, 5)])
        out = client.poll()
        self.assertEqual(len(out["samples"]), 8)
        self.assertTrue(out["reset"])
        self.assertEqual(out["reset_reason"], "initial_segment")
        self.assertTrue(out["diagnostics"]["fusion_ready"])
        self.assertIn("tail=1", client.paths[0])
        self.assertIn("after=102", client.paths[1])
        self.assertEqual(out["samples"][0]["time_s"], 2.125)
        self.assertFalse(out["samples"][0]["gyro_bias_subtracted"])

    def test_overflow_never_bridges(self):
        client = FakeClient([batch(), batch(20, 3, lost=16), batch(23)])
        client.poll()
        out = client.poll()
        self.assertEqual(out["samples"], [])
        self.assertEqual(out["reset_reason"], "ring_overflow")
        self.assertFalse(out["diagnostics"]["fusion_ready"])
        recovered = client.poll()
        self.assertEqual(recovered["samples"][0]["sequence"], 23)

    def test_reboot_fetches_tail_and_changes_epoch(self):
        client = FakeClient([batch(500), batch(1, boot=456), batch(100, boot=456)])
        client.poll()
        out = client.poll()
        self.assertIn("board_reboot", out["reset_reason"])
        self.assertEqual(out["boot_id"], 456)
        self.assertIn("tail=1", client.paths[-1])
        self.assertEqual(out["samples"][0]["epoch"], "456:1:0")

    def test_sensor_fault_epoch_and_calibration_reset(self):
        client = FakeClient([batch(), batch(4, epoch=2), batch(7, epoch=2, revision=1)])
        client.poll()
        self.assertEqual(client.poll()["reset_reason"], "clock_or_calibration_epoch")
        self.assertEqual(client.poll()["reset_reason"], "clock_or_calibration_epoch")

    def test_unmapped_and_saturated_not_fusion_ready(self):
        client = FakeClient([batch(flags=0), batch(4, flags=3)])
        out = client.poll()
        self.assertFalse(out["diagnostics"]["fusion_ready"])
        self.assertIsNone(out["samples"][0]["time_s"])
        out = client.poll()
        self.assertFalse(out["diagnostics"]["fusion_ready"])
        self.assertTrue(out["samples"][0]["saturated"])

    def test_healthy_empty_poll_preserves_timebase_until_stale(self):
        empty = batch(4, 0)
        old = batch(4, 0)
        old["board_now_us"] += 300_000
        client = FakeClient([batch(), empty, old])
        client.poll()
        out = client.poll()
        self.assertTrue(out["diagnostics"]["empty"])
        self.assertTrue(out["diagnostics"]["timebase_ready"])
        self.assertTrue(out["diagnostics"]["fusion_ready"])
        self.assertFalse(client.poll()["diagnostics"]["fusion_ready"])

    def test_unsupported_no_snapshot_fallback(self):
        client = FakeClient([StreamUnsupported("old firmware")])
        out = client.poll()
        self.assertFalse(out["supported"])
        self.assertEqual(len(client.paths), 1)
        self.assertNotIn("/api/imu", client.paths[0])

    def test_device_mismatch_rejected(self):
        source = batch()
        source["device_id"] = "other-board"
        out = FakeClient([source]).poll()
        self.assertEqual(out["status"], "error")
        self.assertEqual(out["samples"], [])

    def test_sequence_gap_drops_prior_partial_segment(self):
        source = batch(count=4)
        del source["frames"][2]
        out = FakeClient([source]).poll()
        self.assertIn("sequence_gap", out["reset_reason"])
        self.assertEqual([x["sequence"] for x in out["samples"]], [4])

    def test_protocol_and_transport_errors_stop_fusion(self):
        source = batch(4)
        source["frames"][0][10] = [0, float("nan"), 1]
        client = FakeClient([batch(), source, TimeoutError("timeout")])
        client.poll()
        for _ in range(2):
            out = client.poll()
            self.assertFalse(out["diagnostics"]["fusion_ready"])
            self.assertEqual(out["samples"], [])
            self.assertTrue(out["reset"])

    def test_optical_shared_epoch_and_save(self):
        eyes = {"board_boot_id": 123, "timebase": "esp_timer_us", "latest_seq": 2,
                "frames": [{"seq": 1, "read_us_ch": [1, 2, 3, 4]},
                           {"seq": 2, "read_us_ch": [5, 6, 7, 8]}]}
        with tempfile.TemporaryDirectory() as directory:
            with FakeClient([batch(), eyes, eyes], output_dir=directory) as client:
                out = client.poll(include_eyes=True)
                self.assertEqual(len(out["optical_frames"]), 2)
            rows = [json.loads(x) for x in (Path(directory)/"imu.jsonl").read_text().splitlines()]
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[0]["board_time_us"], 2_001_250)


if __name__ == "__main__":
    unittest.main()
