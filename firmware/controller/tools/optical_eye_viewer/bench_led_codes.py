"""Bounded five-stage two-LED optical bench capture; standard library only.

The actual LEDs are controlled only when this script is explicitly run.
Raw records use each ADC channel's I2C read-completion timestamp, not exposure time.
"""
import argparse
import csv
from datetime import datetime, timezone
import http.client
import json
import math
from pathlib import Path
import sys
import time
from urllib.parse import urlsplit

from optical_codes import decode, QUADRANT_CHANNELS, config_from_led

MODES = ("off", "led1", "led2", "both", "off")
ERROR_COUNTERS = ("io_errors", "crc_errors", "sequence_errors", "timeouts", "reconnects",
                  "i2c_timeouts", "conversion_timeouts")


class CaptureCancelled(RuntimeError):
    """The operator stopped capture; hardware restoration must still run."""


def check_cancel(cancel_event):
    if cancel_event is not None and cancel_event.is_set():
        raise CaptureCancelled("操作已停止，正在恢复普通状态灯")


class Client:
    def __init__(self, url):
        parsed = urlsplit(url if "://" in url else "http://" + url)
        if parsed.scheme != "http" or not parsed.hostname or parsed.username or parsed.query or parsed.fragment:
            raise ValueError("Use a plain http:// mainboard URL")
        self.host, self.port, self.prefix = parsed.hostname, parsed.port or 80, parsed.path.rstrip("/")
        self.connection = None

    def close(self):
        if self.connection:
            self.connection.close()
            self.connection = None

    def request(self, path, payload=None, text=False):
        if not self.connection:
            self.connection = http.client.HTTPConnection(self.host, self.port, timeout=3)
        body = json.dumps(payload).encode("utf-8") if payload is not None else None
        headers = {"Content-Type": "application/json"} if body is not None else {}
        try:
            self.connection.request("POST" if body is not None else "GET", self.prefix + path, body, headers)
            response = self.connection.getresponse()
            content = response.read().decode("utf-8")
            if response.status != 200:
                raise RuntimeError(f"{path}: HTTP {response.status}: {content[:300]}")
            return content if text else json.loads(content)
        except BaseException:
            self.close()
            raise


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def diagnostics(client, output, label):
    result = {}
    for name, endpoint in (("status", "/api/status"), ("eyes", "/api/eyes"),
                           ("ota", "/api/ota"), ("led", "/api/led-test")):
        try:
            result[name] = client.request(endpoint)
        except Exception as error:
            result[name] = {"request_error": str(error)}
        write_json(output / f"{label}_{name}.json", result[name])
    try:
        (output / f"{label}_logs.txt").write_text(client.request("/api/logs", text=True), encoding="utf-8")
    except Exception as error:
        result["logs_error"] = str(error)
    return result


def preflight(state, device_id):
    for name in ("status", "eyes", "ota", "led"):
        diagnostic = state.get(name)
        if not isinstance(diagnostic, dict) or diagnostic.get("request_error"):
            detail = diagnostic.get("request_error") if isinstance(diagnostic, dict) else "missing response"
            raise RuntimeError(f"{name} diagnostic unavailable: {detail}; LED test not started")
    status, eyes, ota, led = (state[key] for key in ("status", "eyes", "ota", "led"))
    if status.get("device_id") != device_id or ota.get("device_id") != device_id or led.get("device_id") != device_id:
        raise RuntimeError("Device identity does not match requested board")
    if status.get('version') not in ('0.6.3-n8r8','0.6.4-n8r8','0.6.5-n8r8','0.6.6-n8r8','0.6.7-n8r8') or ota.get('version') != status.get('version'):
        raise RuntimeError("This bench requires matching firmware 0.6.3/0.6.4/0.6.5/0.6.6/0.6.7-n8r8")
    if ota.get("busy") or not ota.get("boot_confirmed"):
        raise RuntimeError("OTA busy or firmware boot not confirmed")
    if status.get("servo_pwm_enabled") or status.get("servo_test", {}).get("enabled"):
        raise RuntimeError("Stop servo test first")
    navigation = status.get("navigation", {})
    if not navigation or any(navigation.get(key) for key in ("recording", "calibrating", "accel_calibrating")):
        raise RuntimeError("IMU is busy or its status is missing")
    entries = eyes.get("eyes", [])
    if not eyes.get("started") or len(entries) != 2 or entries[0].get("address") != 0x44 or not entries[0].get("online") or not entries[0].get("fresh") or entries[1].get("online"):
        raise RuntimeError("Require one fresh eye at 0x44 and no online second eye")
    if any(eye.get("calibration", {}).get("capture_kind") for eye in entries):
        raise RuntimeError("Finish/cancel optical calibration capture first")
    if led.get("active") or len(led.get("leds", [])) != 2 or not all(item.get("driver_ready") for item in led["leds"]):
        raise RuntimeError("LED drivers unavailable or another LED test is active")


def await_output(client, command, device_id, restore=False, cancel_event=None):
    deadline = time.monotonic() + 4
    state = command
    while True:
        if not restore:
            check_cancel(cancel_event)
        if state.get("device_id") != device_id or state.get("command_id") != command["command_id"]:
            raise RuntimeError("LED command replaced or board identity changed")
        applied = state.get("output_command_id") == command["command_id"]
        if restore:
            if applied and not state.get("active") and state.get("mode") == "restore":
                return state
        elif applied and state.get("active") and state.get("phase_start_us", 0) > 0:
            if not all(led.get("driver_ready") for led in state.get("leds", [])):
                raise RuntimeError("LED driver failed")
            return state
        elif not state.get("active"):
            raise RuntimeError(f"LED test exited: {state.get('reason')}")
        if time.monotonic() >= deadline:
            raise RuntimeError("LED output did not acknowledge command within 4 seconds")
        time.sleep(.04)
        state = client.request("/api/led-test")


def validate_frame(item, boot_id, previous):
    raw, stamps, counters = item["raw_ch"], item["read_us_ch"], item["counter_ch"]
    if item["eye"] != 0 or len(raw) != 4 or len(stamps) != 4 or len(counters) != 4:
        raise RuntimeError("Unexpected eye or malformed ADC frame")
    if any(not isinstance(value, int) for value in raw + stamps + counters) or any(not -8388608 <= value <= 8388607 for value in raw):
        raise RuntimeError("Invalid ADC values/timestamps/counters")
    if any(a >= b for a, b in zip(stamps, stamps[1:])) or any((b-a) % 256 != 1 for a, b in zip(counters, counters[1:])):
        raise RuntimeError("Within-frame timestamp/ADC counter discontinuity")
    if previous and (item["seq"] != previous["seq"] + 1 or stamps[0] <= previous["read_us_ch"][-1] or
                     (counters[0] - previous["counter_ch"][-1]) % 256 != 1):
        raise RuntimeError("Between-frame sequence/timestamp/ADC counter discontinuity")
    return dict(item, boot_id=boot_id, raw=raw)


def capture_stage(client, output, number, mode, command, boot_id, cursor, seconds, avdd, device_id,
                  cancel_event=None):
    name = f"{number:02d}_{mode}"
    phase = command["phase_start_us"]
    end_us = phase + seconds * 1e6
    host_deadline = time.monotonic() + seconds + 6
    frames, previous, lost = [], None, 0
    batch = None
    last_check = 0
    led_end = command
    result = {"stage": number, "mode": mode, "command": command, "complete": False,
              "requested_seconds": seconds, "lost": 0, "rows": 0}
    write_json(output / f"{name}_start.json", command)
    try:
        with (output / f"{name}.jsonl").open("x", encoding="utf-8") as raw_stream, (output / f"{name}.csv").open("x", newline="", encoding="utf-8-sig") as csv_stream:
            writer = csv.writer(csv_stream)
            writer.writerow(["boot_id", "seq", "eye"] + [f"read_us_ch{i}" for i in range(4)] +
                            [f"counter_ch{i}" for i in range(4)] + [f"raw_ch{i}" for i in range(4)] +
                            [f"voltage_{q}_V" for q in "ABCD"])
            finished = False
            while not finished:
                check_cancel(cancel_event)
                if time.monotonic() > host_deadline:
                    raise RuntimeError("Capture did not reach requested board time")
                batch = client.request(f"/api/eyes/frames?after={cursor}&limit=64")
                if batch["boot_id"] != boot_id or batch.get("cursor_ahead"):
                    raise RuntimeError("Board restarted or cursor reset during stage")
                lost += batch.get("lost", 0)
                if lost:
                    raise RuntimeError(f"Eye ring buffer lost {lost} frames")
                for item in batch["frames"]:
                    if item["seq"] != cursor + 1:
                        raise RuntimeError("Frame cursor sequence gap")
                    frame = validate_frame(item, boot_id, previous)
                    cursor = item["seq"]
                    previous = item
                    if item["read_us_ch"][-1] >= end_us:
                        finished = True
                    if item["read_us_ch"][0] < phase or item["read_us_ch"][-1] > end_us:
                        continue
                    frames.append(frame)
                    raw_stream.write(json.dumps(frame, ensure_ascii=False, separators=(",", ":")) + "\n")
                    writer.writerow([boot_id, item["seq"], item["eye"], *item["read_us_ch"], *item["counter_ch"],
                                     *item["raw_ch"], *[item["raw_ch"][ch] * avdd / 8388608 for ch in QUADRANT_CHANNELS]])
                raw_stream.flush()
                csv_stream.flush()
                if time.monotonic() - last_check >= 1 or finished:
                    led_end = client.request("/api/led-test")
                    if led_end.get("device_id") != device_id or not led_end.get("active") or led_end.get("command_id") != command["command_id"] or not all(led.get("driver_ready") for led in led_end.get("leds", [])):
                        raise RuntimeError("LED mode exited, was replaced, or driver failed")
                    last_check = time.monotonic()
                if not finished and cursor >= batch["latest_seq"]:
                    time.sleep(.08)
        result["complete"] = True
    except BaseException as error:
        result["error"] = str(error) or type(error).__name__
        if batch is not None:
            write_json(output / f"{name}_failure_batch.json", batch)
        raise
    finally:
        config = config_from_led(command)
        result.update(rows=len(frames), lost=lost, final_led=led_end,
                      decode=decode(frames, eye=0, window_s=config['window_s'], nominal_avdd=avdd,
                                    frequencies=config['frequencies_hz']) if config.get('valid') else
                             {'valid':False,'reason':'unsupported_profile','samples':len(frames)})
        result["expected_ids"] = {"off": [], "led1": [1], "led2": [2], "both": [1, 2]}[mode]
        result["detected_ids"] = [item["id"] for item in result["decode"].get("ids", []) if item["present"]]
        result["identification_matches"] = bool(result["decode"].get("valid") and
                                                result["detected_ids"] == result["expected_ids"])
        if frames:
            result["seconds_recorded"] = (frames[-1]["read_us_ch"][-1] - frames[0]["read_us_ch"][0]) / 1e6
        write_json(output / f"{name}_summary.json", result)
    return result


def run(args):
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = Client(args.url)
    summary = {"started_utc": datetime.now(timezone.utc).isoformat(), "url": args.url,
               "device_id": args.device_id, "peak": args.peak, "seconds_per_stage": args.seconds,
               "stages": [], "complete": False, "restore_verified": False,
               "quadrant_channel_abcd": list(QUADRANT_CHANNELS),
               "timestamp_meaning": "per-channel host I2C completion, not simultaneous exposure"}
    touched, failure = False, None
    start = time.monotonic()
    try:
        before = diagnostics(client, output, "before")
        summary["before"] = before
        preflight(before, args.device_id)
        boot_id = before["eyes"]["boot_id"]
        avdd = float(before["eyes"].get("nominal_avdd_v", 2.8))
        for number, mode in enumerate(MODES, 1):
            info = client.request("/api/eyes/frames?limit=1")
            if info["boot_id"] != boot_id:
                raise RuntimeError("Board restarted between stages")
            cursor = info["latest_seq"]
            touched = True  # POST may apply even when its HTTP response is lost.
            payload = {"mode": mode, "peak": args.peak,
                       "lease_ms": min(120000, math.ceil((args.seconds + 12) * 1000))}
            if getattr(args, 'profile', 'slow') == 'fast':
                payload['profile'] = 'fast'
            command = client.request("/api/led-test", payload)
            applied = await_output(client, command, args.device_id)
            print(f"{number}/5 {mode}: peak={args.peak}, phase_start_us={applied['phase_start_us']}", flush=True)
            stage = capture_stage(client, output, number, mode, applied, boot_id, cursor, args.seconds, avdd, args.device_id)
            stage["eyes_after"] = client.request("/api/eyes")
            if stage["eyes_after"]["boot_id"] != boot_id:
                raise RuntimeError("Board restarted at stage end")
            base_eye = before["eyes"]["eyes"][0]
            end_eye = stage["eyes_after"]["eyes"][0]
            stage["eye_error_deltas"] = {key: end_eye.get(key, 0)-base_eye.get(key, 0) for key in ERROR_COUNTERS}
            summary["stages"].append(stage)
            write_json(output / "summary.json", summary)
            print(json.dumps({"mode": mode, "rows": stage["rows"], "decode": stage["decode"]}, ensure_ascii=False), flush=True)
            if any(stage["eye_error_deltas"].values()):
                raise RuntimeError("Eye diagnostic errors increased; inspect raw data and counters")
        summary["complete"] = True
        summary["identification_matches_all_stages"] = all(stage["identification_matches"] for stage in summary["stages"])
    except BaseException as error:
        failure = error
        summary["error"] = str(error) or type(error).__name__
    finally:
        if touched:
            try:
                identity = client.request("/api/led-test")
                if identity.get("device_id") != args.device_id:
                    raise RuntimeError("Identity changed; restore POST withheld")
                command = client.request("/api/led-test", {"mode": "restore"})
                summary["restore"] = await_output(client, command, args.device_id, restore=True)
                summary["restore_verified"] = True
            except BaseException as error:
                summary["restore_error"] = str(error) or type(error).__name__
                summary["complete"] = False
                failure = failure or error
        summary["after"] = diagnostics(client, output, "after")
        summary["elapsed_seconds"] = time.monotonic() - start
        write_json(output / "summary.json", summary)
        client.close()
    print(json.dumps({"output": str(output), "complete": summary["complete"],
                      "restore_verified": summary["restore_verified"], "error": summary.get("error"),
                      "restore_error": summary.get("restore_error")}, ensure_ascii=False), flush=True)
    return 1 if failure else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://172.20.10.11")
    parser.add_argument("--device-id", default="ac276ed30abc")
    parser.add_argument("--peak", type=int, default=2)
    parser.add_argument('--profile', choices=('slow','fast'), default='slow')
    parser.add_argument("--seconds", type=float, default=6)
    parser.add_argument("--output", type=Path, required=True, help="New output directory; never overwritten")
    args = parser.parse_args()
    if args.profile == 'fast' and args.peak < 4:
        parser.error('fast profile needs peak 4..32')
    if not 1 <= args.peak <= 32 or not math.isfinite(args.seconds) or not 4 <= args.seconds <= 100:
        parser.error("peak must be 1..32 and seconds must be 4..100")
    if len(args.device_id) != 12 or any(char not in "0123456789abcdef" for char in args.device_id.lower()):
        parser.error("device-id must be 12 hexadecimal characters")
    args.device_id = args.device_id.lower()
    if args.output.exists():
        parser.error("output directory already exists; choose a new path")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
