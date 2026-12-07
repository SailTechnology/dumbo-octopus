"""Read-only 250 Hz acceptance against a running controller; no OTA or PWM commands."""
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
            and c["p99_ms"] <= 4.5 and c["max_ms"] <= 8 for c in channels)
        eyes.append({"eye": i, "counter_breaks": breaks, "channels": channels, "pass": passed})
    return {"bad_rows": bad_rows, "seq_discontinuity_count": missing_seq, "eyes": eyes,
            "pass": not bad_rows and not missing_seq and all(e["pass"] for e in eyes)}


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
        return json.loads(payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--device-id", required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--elf-sha256", required=True)
    parser.add_argument("--seconds", type=float, default=120)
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
        cursor = reader.get("/api/eyes/frames?limit=1")["latest_seq"]
        start = time.monotonic()
        first = [None, None]
        last = [0, 0]
        lost = 0
        with (args.output/"frames.jsonl").open("w", encoding="utf-8") as stream:
            while time.monotonic()-start < args.seconds+10:
                tick = time.monotonic()
                try:
                    batch = reader.get(f"/api/eyes/frames?after={cursor}&limit=128")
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
        counter_changes = [{k: b[k]-a[k] for k in EYE_FAULTS}
                           for a, b in zip(before["eyes"], after["eyes"])]
        scores = evaluate(frames, args.seconds)
        power_faults = {k: power_after[k]-power_before[k] for k in ("errors", "ina_forced_reads")}
        summary.update(boot_ids=list(boot), requested_seconds=args.seconds, received_frames=len(frames),
                       ring_lost=lost, eye_fault_deltas=counter_changes, power_fault_deltas=power_faults,
                       raw=scores, ina_poll_ms=power_after["ina_poll_ms"])
        summary["pass"] = (
            scores["pass"] and lost == 0 and not errors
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
