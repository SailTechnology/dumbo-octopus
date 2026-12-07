"""Read-only optical 250 Hz acceptance with an optional simultaneous depth check."""
import argparse
import http.client
import json
import math
import re
import time
from pathlib import Path
from urllib.parse import urlsplit


EYE_FAULTS = (
    "dropped_sweeps", "missed_channel_slots", "crc_errors", "sequence_errors",
    "io_errors", "i2c_timeouts", "conversion_timeouts", "bus_wait_timeouts",
    "i2c_fallbacks", "reconnects",
)


def evaluate(frames, seconds):
    """Score complete, non-interpolated raw rows on the controller timebase."""
    previous_seq = None
    by_eye = [[], []]
    bad_rows = missing_seq = 0
    for row in frames:
        try:
            eye, seq = row["eye"], row["seq"]
            ts, raw, ct = row["read_us_ch"], row["raw_ch"], row["counter_ch"]
            if (type(eye) is not int or eye not in (0, 1) or type(seq) is not int or seq <= 0
                or len(ts) != 4 or len(raw) != 4 or len(ct) != 4
                or any(type(x) is not int or x <= 0 for x in ts)
                or any(a >= b for a, b in zip(ts, ts[1:]))
                or any(type(x) is not int or not -8388608 <= x <= 8388607 for x in raw)
                or any(type(x) is not int or not 0 <= x <= 255 for x in ct)
                or any((b-a) % 256 != 1 for a, b in zip(ct, ct[1:]))):
                raise ValueError("bad row")
            if previous_seq is not None:
                missing_seq += abs(seq - previous_seq - 1)
            previous_seq = seq
            by_eye[eye].append((ts, ct))
        except (KeyError, TypeError, ValueError):
            bad_rows += 1
    eyes = []
    for i, rows in enumerate(by_eye):
        breaks = sum((after[1][0]-before[1][-1]) % 256 != 1
                     for before, after in zip(rows, rows[1:]))
        channels = []
        for ch in range(4):
            dt = sorted(b[0][ch]-a[0][ch] for a, b in zip(rows, rows[1:]))
            span_s = sum(dt)/1e6
            valid = bool(dt and dt[0] > 0)
            channels.append({
                "channel": ch, "span_s": span_s, "samples": len(rows),
                "hz": len(dt)/span_s if valid else 0.0,
                "p99_ms": dt[math.ceil(.99*len(dt))-1]/1000 if valid else None,
                "max_ms": dt[-1]/1000 if valid else None,
            })
        passed = breaks == 0 and all(
            c["span_s"] >= seconds and 249.5 <= c["hz"] <= 250.5
            and c["p99_ms"] <= 4.5 for c in channels)
        eyes.append({"eye": i, "counter_breaks": breaks, "channels": channels, "pass": passed})
    return {"bad_rows": bad_rows, "seq_discontinuity_count": missing_seq, "eyes": eyes,
            "pass": not bad_rows and not missing_seq and all(e["pass"] for e in eyes)}


def evaluate_board_window(before, after, seconds):
    """Check every physical sample interval using counters on the sampler."""
    eyes = []
    for i, (a, b) in enumerate(zip(before["eyes"], after["eyes"])):
        intervals = b["frames"] - a["frames"]
        channels = []
        for ch in range(4):
            span = (b["frame"]["read_us_ch"][ch] - a["frame"]["read_us_ch"][ch]) / 1e6
            above_p99 = b["interval_gt_4500_us"][ch] - a["interval_gt_4500_us"][ch]
            above_max = b["interval_gt_8000_us"][ch] - a["interval_gt_8000_us"][ch]
            hz = intervals / span if span > 0 and intervals > 0 else 0
            adc_delta = (b["frame"]["counter_ch"][ch] - a["frame"]["counter_ch"][ch]) % 256
            counter_matches = adc_delta == (4 * intervals) % 256
            channels.append({"channel": ch, "span_s": span, "intervals": intervals, "hz": hz,
                             "above_4_5ms": above_p99, "above_8ms": above_max,
                             "counter_matches": counter_matches,
                             "pass": (span >= seconds and 249.5 <= hz <= 250.5 and
                                      0 <= above_p99 <= intervals // 100 and counter_matches)})
        eyes.append({"eye": i, "channels": channels, "pass": all(c["pass"] for c in channels)})
    return {"eyes": eyes, "pass": len(eyes) == 2 and all(e["pass"] for e in eyes)}


def depth_sample(reader, device_id, boot_id, rate=50):
    state = reader.get("/api/depth")
    if (state.get("device_id"), state.get("boot_id")) != (device_id, boot_id):
        raise RuntimeError("depth device or boot session differs from optical capture")
    if (state.get("rate_hz") != rate or state.get("transport") != "i2c"
            or not all(state.get(k) is True for k in ("valid", "device_ack", "prom_valid"))
            or not 0 <= state["age_ms"] <= 100):
        raise RuntimeError(f"depth requires a fresh I2C sample and {rate} Hz selected on the board")
    return state


def depth_result(before, after, seconds, rate=50):
    def timestamp_us(state):
        if state.get("sample_time_us") is not None:
            return state["sample_time_us"]
        return state["sample_time_ms"] * 1000  # Firmware 1.0.4 reports only ms.

    span_s = (timestamp_us(after) - timestamp_us(before)) / 1e6
    samples = after["sample_count"] - before["sample_count"]
    faults = {key: after[key] - before[key] for key in ("i2c_errors", "bus_resets")}
    if "missed_sample_slots" in before:
        faults["missed_sample_slots"] = after["missed_sample_slots"] - before["missed_sample_slots"]
    hz = samples / span_s if span_s > 0 else 0
    return {"span_s": span_s, "samples": samples, "hz": hz, "fault_deltas": faults,
            "pass": span_s >= seconds - 0.1 and abs(hz - rate) <= 0.5 and not any(faults.values())}


def eye_io_window(before, after):
    timings = {}
    for key in ("read_timing", "mux_start_timing"):
        if key not in before or key not in after:
            continue
        count = after[key]["count"] - before[key]["count"]
        elapsed = after[key]["total_us"] - before[key]["total_us"]
        timings[key] = {"count": count, "mean_us": elapsed / count if count > 0 else None,
                        "boot_max_us": after[key]["max_us"]}
    return timings


class Reader:
    def __init__(self, url):
        parsed = urlsplit(url)
        if (parsed.scheme != "http" or not parsed.hostname or parsed.path not in ("", "/")
                or parsed.username or parsed.password or parsed.query or parsed.fragment):
            raise ValueError("--url must be the controller's HTTP origin")
        self.conn = http.client.HTTPConnection(parsed.hostname, parsed.port, timeout=4)

    def get(self, path):
        self.conn.request("GET", path)
        response = self.conn.getresponse()
        payload = response.read()
        if response.status != 200:
            raise RuntimeError(f"{path}: HTTP {response.status}")
        if path.startswith("/api/eyes/frames?") and response.getheader("Content-Type", "").startswith("application/octet-stream"):
            from optical_eye_viewer.joint_capture import decode_optical_binary_batch
            return decode_optical_binary_batch(payload)
        return json.loads(payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--device-id", required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--elf-sha256", required=True)
    parser.add_argument("--seconds", type=float, default=120)
    parser.add_argument("--board-window", action="store_true",
                        help="measure the board sampler while sending no raw optical frame requests")
    depth_options = parser.add_mutually_exclusive_group()
    for rate in (20, 50):
        depth_options.add_argument(f"--depth{rate}", dest="depth_rate", action="store_const", const=rate,
                                   help=f"also verify depth while the board is already set to {rate} Hz")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if (not re.fullmatch(r"[0-9a-fA-F]{64}", args.elf_sha256) or not math.isfinite(args.seconds)
            or args.seconds < 120):
        parser.error("provide a complete ELF SHA256 and at least 120 seconds")
    reader = Reader(args.url)
    args.output.mkdir(parents=True, exist_ok=False)
    summary = {"pass": False}
    frames = []
    errors = []
    try:
        ota = reader.get("/api/ota")
        summary["identity"] = {k: ota.get(k) for k in
                               ("device_id", "version", "app_elf_sha256", "running_partition", "boot_confirmed")}
        if (ota.get("device_id"), ota.get("version"), ota.get("app_elf_sha256")) != (
                args.device_id.lower(), args.version, args.elf_sha256.lower()):
            raise RuntimeError("running firmware identity differs from the requested image")
        if ota.get("busy") or not ota.get("boot_confirmed"):
            raise RuntimeError("OTA is busy or this boot is not confirmed")
        before = reader.get("/api/eyes")
        power_before = reader.get("/api/status")["power"]
        if (before.get("frame_capacity", 0) < 2048 or before.get("frame_batch_max", 0) < 128
                or before.get("target_frame_hz_per_eye") != 250 or before.get("paused")
                or not all(e["fresh"] and e["i2c_hz"] == 400000 for e in before["eyes"])
                or len(before["eyes"]) != 2):
            raise RuntimeError("both eyes must be fresh in the 400 kHz / 2048-frame profile")
        boot = before["boot_id"], before["board_boot_id"]
        depth_before = depth_sample(reader, ota["device_id"], boot[1], args.depth_rate) if args.depth_rate else None
        depth_next_check = time.monotonic() + 1
        first = [None, None]
        last = [0, 0]
        lost = 0
        if args.board_window:
            if any("interval_gt_4500_us" not in e or "interval_gt_8000_us" not in e for e in before["eyes"]):
                raise RuntimeError("firmware does not expose per-quadrant interval counters")
            end = time.monotonic() + args.seconds + .25
            while time.monotonic() < end:
                time.sleep(min(1, max(0, end - time.monotonic())))
                if args.depth_rate:
                    depth_sample(reader, ota["device_id"], boot[1], args.depth_rate)
        else:
            binary_limit = min(512, before.get("binary_frame_batch_max", 0))
            frame_limit, wire_format = (binary_limit, "&format=binary") if binary_limit >= 128 else (128, "")
            cursor = reader.get(f"/api/eyes/frames?limit=1{wire_format}")["latest_seq"]
            start = time.monotonic()
            with (args.output/"frames.jsonl").open("w", encoding="utf-8") as stream:
                while time.monotonic()-start < args.seconds+10:
                    tick = time.monotonic()
                    if args.depth_rate and tick >= depth_next_check:
                        depth_sample(reader, ota["device_id"], boot[1], args.depth_rate)
                        depth_next_check = tick + 1
                    try:
                        batch = reader.get(f"/api/eyes/frames?after={cursor}&limit={frame_limit}{wire_format}")
                    except (OSError, ValueError, RuntimeError, http.client.HTTPException) as exc:
                        errors.append(str(exc))
                        reader.conn.close()
                        time.sleep(.1)
                        continue
                    if ((batch["boot_id"], batch["board_boot_id"]) != boot
                            or batch["cursor_ahead"] or batch.get("timestamp_kind") != "adc_channel_read_completion"):
                        raise RuntimeError("controller reboot, cursor reset, or unexpected timestamp semantics")
                    lost += batch["lost"]
                    for row in batch["frames"]:
                        stream.write(json.dumps(row, separators=(",", ":")) + "\n")
                        frames.append(row)
                        i = row["eye"]
                        first[i] = first[i] or row["read_us_ch"]
                        last[i] = row["read_us_ch"]
                        cursor = row["seq"]
                    if all(first[i] and min(last[i][j]-first[i][j] for j in range(4)) >= args.seconds*1e6
                           for i in range(2)):
                        break
                    if cursor >= batch["latest_seq"]:
                        time.sleep(max(0, .1-(time.monotonic()-tick)))
        after = reader.get("/api/eyes")
        power_after = reader.get("/api/status")["power"]
        after_ota = reader.get("/api/ota")
        depth_passed = True
        if depth_before is not None:
            depth_after = depth_sample(reader, ota["device_id"], boot[1], args.depth_rate)
            depth_summary = depth_result(depth_before, depth_after, args.seconds, args.depth_rate)
            summary[f"depth{args.depth_rate}"] = depth_summary
            depth_passed = depth_summary["pass"]
        counter_changes = [{k: b[k]-a[k] for k in EYE_FAULTS}
                           for a, b in zip(before["eyes"], after["eyes"])]
        scores = evaluate_board_window(before, after, args.seconds) if args.board_window else evaluate(frames, args.seconds)
        power_faults = {k: power_after[k]-power_before[k] for k in ("errors", "ina_forced_reads")}
        summary.update(boot_ids=list(boot), requested_seconds=args.seconds,
                       acquisition="board_counters" if args.board_window else "raw_frames",
                       received_frames=None if args.board_window else len(frames),
                       ring_lost=None if args.board_window else lost,
                       eye_fault_deltas=counter_changes, power_fault_deltas=power_faults,
                       raw=scores, ina_poll_ms=power_after["ina_poll_ms"], wire_crc_enabled=after.get("crc_enabled"),
                       eye_io=[eye_io_window(a, b) for a, b in zip(before["eyes"], after["eyes"])])
        if "scheduler_wake" in before and "scheduler_wake" in after:
            start_wake, end_wake = before["scheduler_wake"], after["scheduler_wake"]
            summary["scheduler_wake"] = {k: end_wake[k]-start_wake[k] for k in ("late_100us", "late_1ms")}
            summary["scheduler_wake"]["boot_max_late_us"] = end_wake["max_late_us"]
        summary["pass"] = (
            scores["pass"] and lost == 0 and not errors and depth_passed
            and (after["boot_id"], after["board_boot_id"]) == boot
            and after_ota.get("app_elf_sha256") == ota["app_elf_sha256"] and not after_ota.get("busy")
            and not after["paused"] and len(counter_changes) == 2
            and all(e["fresh"] and e["i2c_hz"] == 400000 for e in after["eyes"])
            and all(v == 0 for d in counter_changes for v in d.values())
            and power_after["fresh"] and power_after["ina_i2c_hz"] == [400000, 400000]
            and all(v == 0 for v in power_faults.values())
        )
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, IndexError, http.client.HTTPException) as exc:
        errors.append(str(exc))
    finally:
        reader.conn.close()
        summary["request_or_validation_errors"] = errors
        (args.output/"summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(summary, indent=2))
    return 0 if summary["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
