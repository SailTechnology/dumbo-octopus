"""Run the compiled production optical + power state machines in a timed host model.

Not an ESP32 emulator or electrical bench test. All latency inputs are explicit
assumptions; the output never certifies a physical board or angle accuracy.
"""
import argparse
import csv
import json
import subprocess
from pathlib import Path


# API overhead, wake jitter maximum, effective SCL, CPU stall interval/duration,
# duration, consumer pause, 100k eye fallback, recorder/publication cost per frame,
# timed-probe INA mode (0=5 Hz, 1=10 Hz), direct path (1=hybrid, 2=timer wait).
CASES = {
    "nominal_400k": (25, 20, 400000, 50000, 80, 120, 0, 0, 25, 0),
    "consumer_pause_3s": (25, 20, 400000, 50000, 80, 120, 3000, 0, 25, 0),
    "consumer_pause_5s": (25, 20, 400000, 50000, 80, 120, 5000, 0, 25, 0),
    "api_50us": (50, 20, 400000, 50000, 80, 120, 0, 0, 25, 0),
    "api_50us_probe10hz": (50, 20, 400000, 50000, 80, 120, 0, 0, 25, 1),
    "api_75us": (75, 20, 400000, 50000, 80, 120, 0, 0, 25, 0),
    "api_100us": (100, 30, 400000, 50000, 80, 120, 0, 0, 25, 0),
    "effective_340k": (25, 20, 340000, 50000, 80, 120, 0, 0, 25, 0),
    "effective_340k_api50": (50, 20, 340000, 50000, 80, 120, 0, 0, 25, 0),
    "effective_340k_probe10hz": (50, 20, 340000, 50000, 80, 120, 0, 0, 25, 1),
    "wake_100us": (25, 100, 400000, 50000, 80, 120, 0, 0, 25, 0),
    "recorder_100us": (25, 20, 400000, 50000, 80, 120, 0, 0, 100, 0),
    "cpu_stall_2ms_every20ms": (25, 20, 400000, 20000, 2000, 120, 0, 0, 25, 0),
    "safe_bus_100k": (25, 20, 400000, 50000, 80, 120, 0, 1, 25, 0),
    "direct_400k_stock_aux_150us": (150, 20, 400000, 50000, 80, 120, 0, 0, 25, 0, 1),
    "direct_340k_stock_aux_75us": (75, 20, 340000, 50000, 80, 120, 0, 0, 25, 0, 1),
    "direct_timer_400k": (150, 20, 400000, 50000, 80, 120, 0, 0, 25, 0, 2),
    "direct_timer_wake100us": (150, 100, 400000, 50000, 80, 120, 0, 0, 25, 0, 2),
    "direct_timer_cpu_stall2ms": (150, 20, 400000, 20000, 2000, 120, 0, 0, 25, 0, 2),
}


def fields(line):
    return {k: float(v) for word in line.split() if "=" in word
            for k, v in [word.split("=", 1)] if "/" not in v}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for name, parameters in CASES.items():
        process = subprocess.run([str(args.runtime), *map(str, parameters)],
                                 capture_output=True, text=True, timeout=60)
        (args.output / f"{name}.log").write_text(process.stdout + process.stderr, encoding="utf-8")
        channels = [fields(line) for line in process.stdout.splitlines() if line.startswith("eye=")]
        summary = next((fields(line) for line in process.stdout.splitlines() if line.startswith("ina_reads=")), {})
        result = dict(name=name, assumptions=parameters, exit_code=process.returncode,
                      channels=channels, load=summary,
                      model_only=True, startup_warmup_seconds=2.5)
        if channels:
            result.update(min_hz=min(c["wall_hz"] for c in channels),
                          max_p99_ms=max(c["p99_ms"] for c in channels),
                          max_interval_ms=max(c["max_ms"] for c in channels),
                          missed_slots=sum(c["missed"] for c in channels[::4]),
                          drops=sum(c["drops"] for c in channels[::4]))
        result["meets_model_gate"] = (process.returncode == 0 and len(channels) == 8
            and result["min_hz"] >= 249.5 and result["max_p99_ms"] <= 4.5
            and result["max_interval_ms"] <= 8.0 and result["missed_slots"] == 0
            and result["drops"] == 0 and summary.get("consumer_lost") == 0
            and summary.get("ina_forced") == 0
            and summary.get("audit_overdue_steps") == 0
            and summary.get("max_current_age_ms", 999) <= (250 if parameters[9] else 350)
            and all(c["crc"] == c["seq_errors"] == 0 for c in channels))
        results.append(result)
        print(name, {k: result.get(k) for k in
                    ("min_hz", "max_p99_ms", "max_interval_ms", "missed_slots", "meets_model_gate")}, flush=True)
    (args.output / "results.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    keys = ("name", "min_hz", "max_p99_ms", "max_interval_ms", "missed_slots", "drops", "meets_model_gate")
    with (args.output / "summary.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows({k: r.get(k) for k in keys} for r in results)
    if any(r["exit_code"] for r in results):
        raise SystemExit("A scenario failed to complete; see its log. Failed gates remain in results.")


if __name__ == "__main__":
    main()
