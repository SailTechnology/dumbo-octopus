"""Read-only optical/800 Hz IMU acquisition on the ESP32 monotonic clock.

No POST, calibration, LEDs, servo, recording button or firmware changes. A host
HTTP timestamp is saved for diagnostics only and NEVER used for propagation.
The mapped IMU timestamp follows FIFO-read timing; sensor group delay has not
been calibrated. Optical timestamps likewise describe ADC read completions.
"""
from __future__ import annotations

import argparse
import http.client
import json
import math
import struct
from pathlib import Path
import time
from urllib.parse import urlsplit


WIRE_HEADER = struct.Struct("<4sHHHHIIIQQQQI12s8x")
WIRE_FRAME = struct.Struct("<QQQQIIIId17f4x")
EYE_WIRE_HEADER = struct.Struct("<4sHHHHIIIIII4x")
EYE_WIRE_TIMES = struct.Struct("<qIII")
EYE_WIRE_ROW_BYTES = 37
WIRE_COLUMNS = ["seq", "clock_epoch", "sensor_time_us", "board_time_us", "fifo_read_us",
                "dt_us", "timebase_scale", "timebase_rms_us", "flags", "calibration_revision",
                "accel_mps2", "gyro_rps", "raw_accel_mps2", "raw_gyro_rps", "attitude_quaternion"]


def decode_binary_batch(body):
    if len(body) < WIRE_HEADER.size:
        raise ValueError("Truncated IMU binary header")
    (magic, version, header_size, frame_size, count, flags, boot, epoch,
     now, oldest, latest, lost, capacity, device) = WIRE_HEADER.unpack_from(body)
    packed = magic == b"IMD1"
    if magic not in (b"IMU1", b"IMD1") or version != 1 or header_size != 80 or frame_size != 128:
        raise ValueError("Unsupported IMU binary layout")
    if packed:
        if count > 512:
            raise ValueError("Oversized packed IMU page")
        offset = header_size
        unpacked = bytearray(body[:header_size])
        previous = bytearray(frame_size)
        for _ in range(count):
            if offset + 2 > len(body):
                raise ValueError("Truncated IMU group mask")
            groups = body[offset] | (body[offset+1] << 8)
            offset += 2
            while groups:
                bit = groups & -groups
                base = (bit.bit_length()-1)*8
                groups ^= bit
                if offset >= len(body) or not body[offset]:
                    raise ValueError("Invalid IMU byte mask")
                mask = body[offset]
                offset += 1
                while mask:
                    bit = mask & -mask
                    if offset >= len(body):
                        raise ValueError("Truncated IMU delta")
                    previous[base+bit.bit_length()-1] = body[offset]
                    offset += 1
                    mask ^= bit
            unpacked.extend(previous)
        if offset != len(body):
            raise ValueError("Trailing IMU delta")
        body = unpacked
    if count > 512 or len(body) != header_size + count*frame_size:
        raise ValueError("Truncated or oversized IMU binary payload")
    rows = []
    for i in range(count):
        v = WIRE_FRAME.unpack_from(body, header_size+i*frame_size)
        rows.append([v[0], v[4], v[1], v[2], v[3], v[6], v[8], v[9], v[7], v[5],
                     list(v[10:13]), list(v[13:16]), list(v[16:19]), list(v[19:22]), list(v[22:26])])
    return {"schema": 1, "device_id": device.decode("ascii"), "board_boot_id": boot,
            "clock_epoch": epoch, "board_now_us": now, "available": bool(flags & 1),
            "sensor_ready": bool(flags & 2), "cursor_ahead": bool(flags & 4),
            "oldest_seq": oldest, "latest_seq": latest, "lost": lost, "capacity": capacity,
            "timebase": "esp_timer_us", "timestamp_kind": "sensor_affine_to_fifo_read_completion",
            "fixed_latency_calibrated": False, "gyro_bias_subtracted": False,
            "columns": WIRE_COLUMNS, "frames": rows, "transport": "delta_v1" if packed else "binary_v1"}


def decode_optical_binary_batch(body):
    if len(body) < EYE_WIRE_HEADER.size:
        raise ValueError("Truncated optical binary header")
    (magic, header_bytes, row_bytes, count, flags, boot, board_boot, first, oldest,
     latest, lost) = EYE_WIRE_HEADER.unpack_from(body)
    if (magic != b"EYE1" or header_bytes != EYE_WIRE_HEADER.size or row_bytes != EYE_WIRE_ROW_BYTES
            or count > 512 or len(body) != header_bytes + count * row_bytes
            or (count and (first < oldest or not first or first + count - 1 > latest))):
        raise ValueError("Invalid optical binary batch")
    rows = []
    for seq in range(first, first + count):
        offset = header_bytes + (seq - first) * row_bytes
        first_us, dt1, dt2, dt3 = EYE_WIRE_TIMES.unpack_from(body, offset)
        raw = [int.from_bytes(body[offset + i:offset + i + 3], "little", signed=True)
               for i in (20, 23, 26, 29)]
        rows.append({"seq": seq, "eye": body[offset + 36], "raw_ch": raw,
                     "read_us_ch": [first_us, first_us + dt1, first_us + dt2, first_us + dt3],
                     "counter_ch": list(body[offset + 32:offset + 36])})
    return {"schema": 1, "boot_id": boot, "board_boot_id": board_boot, "timebase": "esp_timer_us",
            "timestamp_kind": "adc_channel_read_completion", "fixed_latency_calibrated": False,
            "oldest_seq": oldest, "latest_seq": latest, "lost": lost,
            "cursor_ahead": bool(flags & 1), "frames": rows}


class StreamUnsupported(RuntimeError):
    pass


class JointCaptureClient:
    def __init__(self, url, device_id=None, timeout=2.0, output_dir=None):
        parsed = urlsplit(url)
        if parsed.scheme not in ("http", "https") or not parsed.hostname or parsed.username:
            raise ValueError("Use a plain HTTP(S) board URL without credentials")
        self.url = url.rstrip("/")
        self.device_id = device_id
        self.timeout = timeout
        self._parsed = parsed
        self._connection = None
        self._transport = None
        self._cursor = None
        self._eye_cursor = None
        self._boot = None
        self._epoch = None
        self._last_time_us = None
        self._last_sensor_us = None
        self._last_calibration = None
        self._last_sequence = None
        self._last_sample = None
        self._stats = {"polls": 0, "samples": 0, "lost": 0, "gaps": 0,
                       "resets": 0, "http_errors": 0, "optical_lost": 0}
        self._output = Path(output_dir) if output_dir else None
        self._files = {}
        if self._output:
            self._output.mkdir(parents=True, exist_ok=True)
            for name in ("batches", "imu", "optical", "events"):
                # Exclusive creation prevents accidental overwriting of a trial.
                self._files[name] = (self._output / (name + ".jsonl")).open("x", encoding="utf-8")

    def _get(self, path):
        if self._connection is None:
            cls = http.client.HTTPSConnection if self._parsed.scheme == "https" else http.client.HTTPConnection
            self._connection = cls(self._parsed.hostname, self._parsed.port, timeout=self.timeout)
        try:
            self._connection.request("GET", self._parsed.path.rstrip("/") + path,
                                     headers={"Accept": "application/json", "Cache-Control": "no-cache"})
            response = self._connection.getresponse()
            body = response.read()
            if response.status == 404:
                raise StreamUnsupported("Firmware does not expose /api/nav/frames; snapshot fallback is disabled")
            if response.status != 200:
                raise RuntimeError("HTTP %s for %s" % (response.status, path.split("?")[0]))
            return decode_binary_batch(body) if response.getheader("Content-Type", "").startswith("application/octet-stream") else json.loads(body)
        except Exception:
            self._connection.close()
            self._connection = None
            raise

    def _save(self, name, row):
        if name in self._files:
            self._files[name].write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")

    @staticmethod
    def _rows(batch):
        columns = batch.get("columns")
        if batch.get("schema") != 1 or not columns or "sensor_time_us" not in columns:
            raise StreamUnsupported("Unsupported IMU stream schema")
        result = []
        for values in batch.get("frames", []):
            if not isinstance(values, list) or len(values) != len(columns):
                raise ValueError("Malformed IMU stream row")
            result.append(dict(zip(columns, values)))
        return result

    def _clear_segment(self):
        self._last_sequence = self._last_time_us = self._last_sensor_us = None
        self._last_sample = None

    def poll(self, *, include_eyes=False, max_pages=4):
        if not 1 <= max_pages <= 32:
            raise ValueError("max_pages must be 1..32")
        self._stats["polls"] += 1
        result = {"supported": True, "status": "waiting", "boot_id": self._boot,
                  "epoch": self._epoch, "reset": False, "reset_reason": None,
                  "samples": [], "optical_frames": [], "diagnostics": {}}
        reasons = []
        metadata = {}
        try:
            for _ in range(max_pages):
                page_limit = {"delta_v1": 512, "binary_v1": 384}.get(self._transport, 128)
                query = "tail=1&limit=128" if self._cursor is None else "after=%d&limit=%d" % (self._cursor,page_limit)
                requested = time.monotonic()
                batch = self._get("/api/nav/frames?" + query + "&format=binary&codec=delta")
                received = time.monotonic()
                self._save("batches", {"kind": "imu", "request_monotonic_s": requested,
                                      "response_monotonic_s": received, "body": batch})
                metadata = batch
                self._transport = batch.get("transport", "json")
                metadata["http_roundtrip_s"] = received-requested
                rows = self._rows(batch)
                if self.device_id and batch.get("device_id") != self.device_id:
                    raise ValueError("device_id mismatch; refusing cross-device integration")
                if not self.device_id:
                    self.device_id = batch.get("device_id")
                boot = batch.get("board_boot_id")
                if not isinstance(boot, int) or boot <= 0 or batch.get("timebase") != "esp_timer_us":
                    raise StreamUnsupported("Missing shared board clock/boot identity")
                if not batch.get("available"):
                    result["status"] = "unavailable"
                    reasons.append("stream_unavailable")
                    break
                if self._boot is not None and boot != self._boot:
                    reasons.append("board_reboot")
                    self._boot, self._cursor, self._eye_cursor = boot, None, None
                    self._epoch = None
                    self._clear_segment()
                    result["samples"].clear()
                    continue
                initial = self._cursor is None
                self._boot = boot
                if initial:
                    reasons.append("initial_segment")
                lost = int(batch.get("lost", 0))
                if (lost and not initial) or batch.get("cursor_ahead"):
                    self._stats["lost"] += lost
                    reasons.append("ring_overflow" if lost else "cursor_reset")
                    # Never bridge absent samples. Drop this uncertain interval
                    # and restart with the next newly produced samples.
                    self._cursor = int(batch["latest_seq"])
                    self._clear_segment()
                    result["samples"].clear()
                    break
                for row in rows:
                    seq = int(row["seq"])
                    if self._cursor is not None and seq <= self._cursor:
                        raise ValueError("Non-increasing stream sequence")
                    epoch = "%d:%d:%d" % (boot, row["clock_epoch"], row["calibration_revision"])
                    if self._epoch is not None and epoch != self._epoch:
                        reasons.append("clock_or_calibration_epoch")
                        self._clear_segment()
                        result["samples"].clear()
                    self._epoch = epoch
                    if self._last_sequence is not None and seq != self._last_sequence + 1:
                        self._stats["gaps"] += 1
                        reasons.append("sequence_gap")
                        self._clear_segment()
                        result["samples"].clear()
                    flags = int(row["flags"])
                    board_us, sensor_us = int(row["board_time_us"]), int(row["sensor_time_us"])
                    scale = float(row["timebase_scale"])
                    rms = float(row["timebase_rms_us"])
                    ready = bool(flags & 1) and board_us > 0
                    vectors = [row[k] for k in ("accel_mps2", "gyro_rps", "raw_accel_mps2", "raw_gyro_rps")]
                    if any(len(v) != 3 or not all(math.isfinite(float(x)) for x in v) for v in vectors):
                        raise ValueError("Invalid six-axis measurement")
                    if not (.95 <= scale <= 1.05 and math.isfinite(rms) and rms >= 0):
                        ready = False
                    if self._last_sensor_us is not None and sensor_us-self._last_sensor_us != int(row["dt_us"]):
                        reasons.append("sensor_time_gap")
                        self._clear_segment()
                        result["samples"].clear()
                    if ready and self._last_time_us is not None and board_us <= self._last_time_us:
                        reasons.append("board_time_reversal")
                        self._clear_segment()
                        result["samples"].clear()
                        ready = False
                    sample = {**row, "sequence": seq, "epoch": epoch,
                              "time_s": board_us * 1e-6 if ready else None,
                              "valid": ready and not bool(flags & 2),
                              "timebase_ready": ready, "saturated": bool(flags & 2),
                              "imu_quiet": bool(flags & 16),
                              "accel_calibrated": bool(flags & 4),
                              "intrinsics_active": bool(flags & 8),
                              # Diagnostic estimate, NOT a calibrated bound on
                              # unknown sensor filter/group delay.
                              "timing_uncertainty_s": max(.0025, rms*3e-6),
                              "gyro_bias_subtracted": False}
                    self._save("imu", sample)
                    result["samples"].append(sample)
                    self._stats["samples"] += 1
                    self._cursor = self._last_sequence = seq
                    self._last_sensor_us = sensor_us
                    self._last_time_us = board_us if ready else None
                    self._last_sample = sample
                if not rows or self._cursor >= int(batch["latest_seq"]):
                    break
            if include_eyes and self._boot is not None:
                self._poll_eyes(result, reasons)
            if result["status"] == "waiting":
                result["status"] = "ok" if metadata.get("sensor_ready") else "sensor_stale"
        except StreamUnsupported as error:
            result.update(supported=False, status="unsupported", error=str(error))
            reasons.append("unsupported")
            result["samples"].clear()
        except Exception as error:
            self._stats["http_errors"] += 1
            result.update(status="error", error=str(error))
            reasons.append("transport_or_protocol_error")
            result["samples"].clear()
            self._clear_segment()
        last_sample = result["samples"][-1] if result["samples"] else self._last_sample
        ready_samples = (all(s["valid"] for s in result["samples"]) if result["samples"]
                         else bool(last_sample and last_sample["valid"]))
        age_s = ((metadata.get("board_now_us", 0) - last_sample["board_time_us"]) * 1e-6
                 if last_sample and last_sample["timebase_ready"] else None)
        current_epoch = not last_sample or last_sample["clock_epoch"] == metadata.get("clock_epoch")
        stream_fresh = age_s is not None and -.01 <= age_s <= .25 and current_epoch
        if reasons:
            self._stats["resets"] += 1
            result["reset"] = True
            result["reset_reason"] = ",".join(dict.fromkeys(reasons))
            self._save("events", {"kind": "reset", "reason": result["reset_reason"],
                                  "boot_id": self._boot, "epoch": self._epoch})
        result.update(boot_id=self._boot, epoch=self._epoch)
        result["diagnostics"] = {
            **self._stats, "device_id": self.device_id,
            "fusion_ready": ready_samples and result["status"] == "ok" and stream_fresh,
            "timebase_ready": (all(s["timebase_ready"] for s in result["samples"]) if result["samples"]
                               else bool(last_sample and last_sample["timebase_ready"])),
            "fixed_latency_calibrated": False,
            "timing_uncertainty_s": max((s["timing_uncertainty_s"] for s in result["samples"]), default=None),
            "timestamp_kind": "sensor_affine_to_fifo_read_completion",
            "transport": metadata.get("transport", "json"),
            "http_roundtrip_s": metadata.get("http_roundtrip_s"),
            "board_now_us": metadata.get("board_now_us"),
            "sample_age_s": age_s, "stream_fresh": stream_fresh, "empty": not bool(result["samples"]),
            "latest_seq": metadata.get("latest_seq"), "after": self._cursor,
            "backlog": max(0, int(metadata.get("latest_seq", 0)) - (self._cursor or 0)),
            "timebase": "esp_timer_us", "http_timestamp_used_for_integration": False,
            "calibration": "accel: full matrix or saved six-face; gyro: full matrix or raw; gyro bias not subtracted",
        }
        for file in self._files.values():
            file.flush()
        return result

    def _poll_eyes(self, result, reasons):
        # A first GET locates the live head without inventing optical samples.
        if self._eye_cursor is None:
            batch = self._get("/api/eyes/frames?after=0&limit=1")
            self._eye_cursor = max(0, int(batch.get("latest_seq", 0)) - 64)
        for _ in range(4):
            batch = self._get("/api/eyes/frames?after=%d&limit=64" % self._eye_cursor)
            self._save("batches", {"kind": "optical", "response_monotonic_s": time.monotonic(), "body": batch})
            if batch.get("board_boot_id") != self._boot or batch.get("timebase") != "esp_timer_us":
                reasons.append("optical_board_epoch_mismatch")
                result["optical_frames"].clear()
                self._eye_cursor = None
                return
            lost = int(batch.get("lost", 0))
            if lost:
                self._stats["optical_lost"] += lost
                reasons.append("optical_ring_overflow")
            if batch.get("cursor_ahead"):
                self._eye_cursor = None
                reasons.append("optical_cursor_reset")
                return
            rows = batch.get("frames", [])
            for frame in rows:
                row = {**frame, "board_boot_id": self._boot, "timebase": "esp_timer_us"}
                self._save("optical", row)
                result["optical_frames"].append(row)
                self._eye_cursor = int(frame["seq"])
            if not rows or self._eye_cursor >= batch["latest_seq"]:
                return

    def close(self):
        if self._connection:
            self._connection.close()
            self._connection = None
        for file in self._files.values():
            file.close()
        self._files.clear()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://172.20.10.11")
    parser.add_argument("--device-id")
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.seconds <= 3600:
        parser.error("seconds must be in (0, 3600]")
    report = {"http_methods": ["GET"], "device_configuration_changed": False,
              "physical_accuracy_validated": False, "duration_s": args.seconds,
              "imu_samples": 0, "optical_frames": 0, "errors": [], "reset_events": []}
    start = time.monotonic()
    with JointCaptureClient(args.url, args.device_id, output_dir=args.output) as client:
        while time.monotonic() - start < args.seconds:
            batch = client.poll(include_eyes=True)
            report["imu_samples"] += len(batch["samples"])
            report["optical_frames"] += len(batch["optical_frames"])
            report["diagnostics"] = batch["diagnostics"]
            if batch.get("error"):
                report["errors"].append(batch["error"])
            if batch["reset"]:
                report["reset_events"].append({"at_s": time.monotonic()-start,"reason": batch["reset_reason"]})
            if not batch["supported"]:
                break
            time.sleep(.025)
    report["elapsed_s"] = time.monotonic() - start
    (args.output / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
