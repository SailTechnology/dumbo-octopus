"""Read-only capture of ADC frames, per-channel host timestamps and calibration metadata."""
import argparse
import csv
import json
import time
import urllib.request
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="Current mainboard URL")
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--output", type=Path, required=True, help="New .csv file; existing files are never overwritten")
    args = parser.parse_args()
    if not 0 < args.seconds <= 3600:
        parser.error("--seconds must be in (0, 3600]")
    csv_path = args.output.resolve()
    meta_path = csv_path.with_suffix(".json")
    if csv_path.suffix.lower() != ".csv" or csv_path.exists() or meta_path.exists():
        parser.error("Provide a new .csv path with no existing .csv/.json files")
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    def get(path):
        with opener.open(args.url.rstrip("/") + path, timeout=4) as response:
            return json.load(response)
    initial = get("/api/eyes")
    if not initial.get("started") or not any(e.get("fresh") for e in initial["eyes"]):
        raise SystemExit("No fresh eye data; connect/restart the board and check /api/eyes first")
    cursor_info = get("/api/eyes/frames?limit=1")
    if cursor_info["boot_id"] != initial["boot_id"]:
        raise SystemExit("Board restarted before capture")
    cursor = cursor_info["latest_seq"]  # exclude history acquired before this session
    metadata = {"url": args.url, "initial": initial, "requested_seconds": args.seconds,
                "timestamp_meaning": "host I2C read completion, per ADC channel, not exposure time",
                "quadrant_channel_abcd": [1, 0, 3, 2], "lost_frames": 0, "rows": 0, "complete": False}
    start = time.monotonic()
    last_frame_at = start
    last_time = [-1, -1]
    failure = None
    try:
        with csv_path.open("x", newline="", encoding="utf-8-sig") as stream:
            fields = ["boot_id", "seq", "eye", "address"] + [f"read_us_ch{i}" for i in range(4)] + [f"counter_ch{i}" for i in range(4)] + [f"raw_ch{i}" for i in range(4)]
            writer = csv.writer(stream); writer.writerow(fields)
            while time.monotonic()-start < args.seconds:
                batch = get(f"/api/eyes/frames?after={cursor}&limit=64")
                if batch["boot_id"] != initial["boot_id"] or batch.get("cursor_ahead"):
                    raise RuntimeError("Board restart/cursor discontinuity; partial capture retained")
                metadata["lost_frames"] += batch["lost"]
                for frame in batch["frames"]:
                    eye = frame["eye"]
                    times, counters, raw = frame["read_us_ch"], frame["counter_ch"], frame["raw_ch"]
                    if eye not in (0, 1) or len(times) != 4 or len(counters) != 4 or len(raw) != 4:
                        raise RuntimeError("Malformed frame")
                    if frame["seq"] <= cursor or times[0] <= last_time[eye] or any(a >= b for a, b in zip(times, times[1:])):
                        raise RuntimeError("Non-monotonic sequence/timestamps")
                    if any((b-a) % 256 != 1 for a, b in zip(counters, counters[1:])):
                        raise RuntimeError("ADC counter discontinuity within frame")
                    writer.writerow([batch["boot_id"], frame["seq"], eye, f"0x{0x44+eye:02x}", *times, *counters, *raw])
                    cursor = frame["seq"]; last_time[eye] = times[-1]
                    metadata["rows"] += 1; last_frame_at = time.monotonic()
                stream.flush()
                if time.monotonic()-last_frame_at > 3:
                    raise RuntimeError("No new eye frames for 3 seconds")
                if cursor >= batch["latest_seq"]:
                    time.sleep(.1)
        metadata["final"] = get("/api/eyes")
        if metadata["final"]["boot_id"] != initial["boot_id"]:
            raise RuntimeError("Board restarted at end of capture")
        if metadata["lost_frames"]:
            raise RuntimeError(f"Ring buffer overran by {metadata['lost_frames']} frames; partial capture retained")
        if not metadata["rows"]:
            raise RuntimeError("No frames recorded")
        metadata["complete"] = True
    except (Exception, KeyboardInterrupt) as error:
        metadata["error"] = str(error) or "Interrupted"
        failure = error
    finally:
        metadata["elapsed_seconds"] = time.monotonic()-start
        meta_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(json.dumps({"csv": str(csv_path), "metadata": str(meta_path), "rows": metadata["rows"],
                      "lost": metadata["lost_frames"], "complete": metadata["complete"]}, ensure_ascii=False))
    if failure:
        raise SystemExit(str(failure) or "Interrupted")


if __name__ == "__main__":
    main()
