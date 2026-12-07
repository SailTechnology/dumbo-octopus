"""Offline optical-link control and verified binary download; no automatic release."""
import argparse
import csv
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import struct
import urllib.error
import urllib.parse
import urllib.request

ROOT = Path(r"H:\Projects\小飞象章鱼仿生_光回传\outputs\optical_link")
FORMATS = {"raw": struct.Struct("<QiBBBB"), "packets": struct.Struct("<QQffHHHBBB11s4x"),
           "imu": struct.Struct("<QQQII16f"), "depth": struct.Struct("<QIiiIII")}
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def request(base, query=None, body=None):
    url = base.rstrip("/") + "/api/optical-link"
    if query is not None:
        url += "?" + urllib.parse.urlencode(query)
    data = None if body is None else json.dumps(body, allow_nan=False).encode()
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"} if data else {})
    with OPENER.open(req, timeout=30) as response:
        return response.read(), response.headers


def status(base):
    data, _ = request(base)
    value = json.loads(data)
    if value.get("protocol") != "optical_link_v1" or not value.get("device_id") or not value.get("boot_id"):
        raise ValueError("invalid status identity")
    return value


def identity(meta):
    return {k: meta[k] for k in ("device_id", "boot_id", "session_id")}


def control(base, action, expected=None, **parameters):
    before = status(base)
    if action == "start" and parameters.get("auto_select") and not before.get("auto_select_supported"):
        raise ValueError("主板固件不支持自动选路，请升级 1.1.4-optlock 版本")
    if expected is not None and identity(before) != identity(expected):
        raise ValueError("session changed before control")
    data, _ = request(base, body={**identity(before), "action": action, **parameters})
    result = json.loads(data)
    if result.get("device_id") != before["device_id"] or result.get("boot_id") != before["boot_id"]:
        raise ValueError("device or boot changed during control")
    if action != "start" and result.get("session_id") != before["session_id"]:
        raise ValueError("session changed during control")
    return result


def rows_csv(part, source, target):
    fields = {
        "raw": ["read_us", "raw", "eye", "channel", "counter", "flags"],
        "packets": ["start_us", "end_us", "amplitude_counts", "header_error", "source_ms16_unsynced", "x_cm", "y_cm", "sequence", "test", "inverted", "wire_hex"],
        "imu": ["seq", "board_us", "sensor_us", "dt_us", "flags"] + [f"value_{i}" for i in range(16)],
        "depth": ["board_us", "seq", "pressure_pa", "temp_centi_c", "raw_d1", "raw_d2", "reserved"],
    }
    with source.open("rb") as inp, target.open("w", newline="", encoding="utf-8") as out:
        writer = csv.writer(out); writer.writerow(fields[part])
        while True:
            data = inp.read(FORMATS[part].size)
            if not data: break
            if len(data) != FORMATS[part].size: raise ValueError("partial record")
            row = list(FORMATS[part].unpack(data))
            if part == "packets":
                row[5] /= 10; row[6] /= 10; row[10] = row[10].hex()
            writer.writerow(row)


def download(base, root=ROOT):
    meta = status(base)
    if meta.get("state") != "frozen" or meta.get("decoder_inflight") or not meta.get("session_id"):
        raise ValueError("a complete frozen session is required")
    root.mkdir(parents=True, exist_ok=True)
    run = root / (dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + str(meta["session_id"]))
    run.mkdir()
    hashes = {}
    for part, fmt in FORMATS.items():
        total, size = meta[part + "_count"], meta[part + "_size"]
        if not isinstance(total, int) or total < 0 or size != fmt.size:
            raise ValueError("invalid record count or size for " + part)
        target = run / (part + ".bin"); digest = hashlib.sha256()
        with target.open("xb") as out:
            for offset in range(0, total, 512):
                count = min(512, total - offset)
                page, headers = request(base, {"part": part, "device_id": meta["device_id"], "boot_id": meta["boot_id"], "session_id": meta["session_id"], "offset": offset, "limit": count})
                expected = f"1,{meta['device_id']},{meta['boot_id']},{meta['session_id']},{part},{offset},{count}"
                if headers.get("X-Optical-Link-Page") != expected or len(page) != count * size:
                    raise ValueError("page identity or length mismatch: " + part)
                out.write(page); digest.update(page)
        if target.stat().st_size != total * size or hashlib.sha256(target.read_bytes()).hexdigest() != digest.hexdigest():
            raise ValueError("download verification failed: " + part)
        rows_csv(part, target, run / (part + ".csv"))
        hashes[target.name] = digest.hexdigest()
    after = status(base)
    if identity(after) != identity(meta) or after.get("state") != "frozen" or any(after[k + "_count"] != meta[k + "_count"] for k in FORMATS):
        raise ValueError("session changed during download")
    (run / "metadata.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    for name in ["metadata.json"] + [part + ".csv" for part in FORMATS]:
        hashes[name] = hashlib.sha256((run / name).read_bytes()).hexdigest()
    (run / "sha256.json").write_text(json.dumps(hashes, indent=2), encoding="utf-8")
    return run


def verify_archive(path, current):
    meta = json.loads((path / "metadata.json").read_text(encoding="utf-8"))
    hashes = json.loads((path / "sha256.json").read_text(encoding="utf-8"))
    if identity(meta) != identity(current) or current.get("state") != "frozen":
        raise ValueError("archive does not match current frozen session")
    for name in ["metadata.json"] + [part + ".bin" for part in FORMATS]:
        content = (path / name).read_bytes()
        if hashes.get(name) != hashlib.sha256(content).hexdigest():
            raise ValueError("archive SHA-256 mismatch: " + name)
        if name.endswith(".bin"):
            part = name[:-4]
            if meta[part + "_size"] != FORMATS[part].size or len(content) != meta[part + "_count"] * FORMATS[part].size:
                raise ValueError("archive length mismatch: " + name)
            if current[part + "_count"] != meta[part + "_count"]:
                raise ValueError("archive count mismatch: " + name)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--url", required=True, help="controller HTTP base URL")
    sub = p.add_subparsers(dest="action")
    sub.add_parser("status")
    start = sub.add_parser("start")
    start.add_argument("--eye", type=int, choices=range(2), help="与 --channel 一起指定时手选，否则自动扫描八路并锁定")
    start.add_argument("--channel", type=int, choices=range(4))
    start.add_argument("--delay-s", type=int, default=30, choices=range(121))
    start.add_argument("--duration-s", type=int, default=60, choices=range(1, 61))
    start.add_argument("--bitrate", type=int, choices=[25, 50, 100, 125, 250, 500], default=50)
    start.add_argument("--equalize", action="store_true")
    start.add_argument("--min-amplitude-counts", type=float, default=64)
    sub.add_parser("stop"); rel = sub.add_parser("release"); rel.add_argument("--archive", type=Path, required=True)
    dl = sub.add_parser("download"); dl.add_argument("--output", type=Path, default=ROOT)
    a = p.parse_args()
    if a.action == "download": print(download(a.url, a.output)); return
    if a.action == "start":
        if not math.isfinite(a.min_amplitude_counts) or a.min_amplitude_counts <= 0: p.error("amplitude must be finite and positive")
        if (a.eye is None) != (a.channel is None): p.error("手选时必须同时提供 --eye 和 --channel")
        selection = {"auto_select": True} if a.eye is None else {"eye": a.eye, "channel": a.channel}
        result = control(a.url, "start", **selection, delay_s=a.delay_s, duration_s=a.duration_s, bitrate=a.bitrate, equalize=a.equalize, min_amplitude_counts=a.min_amplitude_counts)
    elif a.action == "release":
        current = status(a.url); verify_archive(a.archive, current)
        result = control(a.url, "release", expected=current)
    elif a.action == "stop": result = control(a.url, a.action)
    else: result = status(a.url)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__": main()
