"""Run one bounded, unloaded S4 test; always request stop on exit."""
import argparse
import datetime
import json
import time
import urllib.request
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://172.20.10.11")
    parser.add_argument("--device-id", default="ac276ed30abc")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    url = args.url.rstrip("/")
    result = {"started_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
              "pulses_us": [1500, 1520, 1500, 1480, 1500], "samples": [], "completed": False,
              "actual_angle_measured": False, "hardware_power_cut_available": False}
    baseline_uptime = None

    def state():
        nonlocal baseline_uptime
        with opener.open(url + "/api/status", timeout=2) as response:
            s = json.load(response)
        if s["device_id"] != args.device_id:
            raise RuntimeError("Wrong device")
        if baseline_uptime is not None and s["uptime_ms"] < baseline_uptime:
            raise RuntimeError("Device restarted during servo test")
        baseline_uptime = s["uptime_ms"]
        result["samples"].append({"host_monotonic_s": time.monotonic(), "status": s})
        return s

    def command(action, pulse=1500, lease=1200):
        body = json.dumps({"servo": 4, "action": action, "pulse_us": pulse, "lease_ms": lease}).encode()
        req = urllib.request.Request(url + "/api/servo", data=body, headers={"Content-Type": "application/json"})
        with opener.open(req, timeout=2) as response:
            if not json.load(response).get("accepted"):
                raise RuntimeError("Servo command rejected")

    def check(s):
        p = s["power"]; ch = p["channels"][4]
        if not p["fresh"] or not ch["valid"] or not 4.8 <= ch["bus_v"] <= 8.4 or abs(ch["current_a"]) >= .60:
            raise RuntimeError("S4 power does not meet unloaded test limits")

    try:
        before = state(); check(before)
        if before["servo_pwm_enabled"]:
            raise RuntimeError("Another servo test is already active")
        nav = before["navigation"]
        if nav["recording"] or nav["calibrating"] or nav["accel_calibrating"]:
            raise RuntimeError("Navigation experiment active")
        command("enable")
        for pulse in result["pulses_us"]:
            command("move", pulse)
            print(f"S4 target {pulse} us", flush=True)
            end = time.monotonic() + .8
            while time.monotonic() < end:
                s = state(); check(s)
                if not s["servo_test"]["enabled"]:
                    raise RuntimeError("PWM stopped: " + s["servo_test"]["reason"])
                time.sleep(.10)
        command("stop")
        time.sleep(.15)
        if state()["servo_pwm_enabled"]:
            raise RuntimeError("Manual stop did not disable PWM")
        command("enable", lease=300)
        end = time.monotonic() + 1.2
        while time.monotonic() < end:
            s = state(); check(s)
            if not s["servo_test"]["enabled"]:
                if s["servo_test"]["reason"] != "timeout":
                    raise RuntimeError("Unexpected stop during watchdog test")
                result["watchdog_stop_verified"] = True
                break
            time.sleep(.08)
        else:
            raise RuntimeError("Lease watchdog did not stop PWM")
        result["completed"] = True
    except Exception as exc:
        result["error"] = str(exc)
        raise
    finally:
        try:
            command("stop")
            result["final_status"] = state()
        except Exception as exc:
            result["stop_or_status_error"] = str(exc)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    samples = [s["status"]["power"]["channels"][4] for s in result["samples"]]
    print(json.dumps({"completed": result["completed"], "voltage_min_v": min(s["bus_v"] for s in samples),
                      "voltage_max_v": max(s["bus_v"] for s in samples), "current_max_a": max(s["current_a"] for s in samples),
                      "watchdog_stop_verified": result["watchdog_stop_verified"], "final_pwm_enabled": result["final_status"]["servo_pwm_enabled"]}))


if __name__ == "__main__":
    main()
