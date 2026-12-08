"""Optical-link control, online status logging and verified download; no automatic release."""
import argparse
import csv
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import struct
import time
import urllib.error
import urllib.parse
import urllib.request

ROOT = Path(r"H:\Projects\小飞象章鱼仿生_光回传\outputs\optical_link")
FORMATS = {"raw": struct.Struct("<QiBBBB"), "packets": struct.Struct("<QQffHHHBBB11s4x"),
           "imu": struct.Struct("<QQQII16f"), "depth": struct.Struct("<QIiiIII")}
PACKET_READY = struct.Struct("<QQffHHHBBB11sI")
OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def request(base, query=None, body=None, timeout=30):
    url = base.rstrip("/") + "/api/optical-link"
    if query is not None:
        url += "?" + urllib.parse.urlencode(query)
    data = None if body is None else json.dumps(body, allow_nan=False).encode()
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"} if data else {})
    with OPENER.open(req, timeout=timeout) as response:
        return response.read(), response.headers


def status(base, timeout=None):
    data, _ = request(base, **({"timeout": timeout} if timeout is not None else {}))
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
    if action == "start" and parameters.get("rescan_interval_s", 0) and not before.get("periodic_rescan_supported"):
        raise ValueError("主板固件不支持周期重扫，请升级 1.1.4-poolrx4 版本")
    if action == "start" and parameters.get("scan_mode") == "interleaved" and not before.get("fast_scan_supported"):
        raise ValueError("主板固件不支持穿插快扫，请升级 1.1.4-poolrx5 版本")
    expected_crc = parameters.get("crc_bits", 8 if parameters.get("bitrate") == 400 else 16)
    if action == "start" and not before.get("crc8_supported"):
        if expected_crc == 8:
            raise ValueError("主板固件不支持CRC8，请升级1.1.4-poolrx5，或两端显式使用CRC16对照")
        parameters.pop("crc_bits", None)
    if expected is not None and identity(before) != identity(expected):
        raise ValueError("session changed before control")
    data, _ = request(base, body={**identity(before), "action": action, **parameters})
    result = json.loads(data)
    if result.get("device_id") != before["device_id"] or result.get("boot_id") != before["boot_id"]:
        raise ValueError("device or boot changed during control")
    if action != "start" and result.get("session_id") != before["session_id"]:
        raise ValueError("session changed during control")
    if action == "start" and result.get("crc_bits", 16) != expected_crc:
        raise ValueError("receiver CRC mode readback mismatch")
    return result


def rows_csv(part, source, target, metadata=None):
    fields = {
        "raw": ["read_us", "raw", "eye", "channel", "counter", "flags"],
        "packets": ["start_us", "end_us", "amplitude_counts", "header_error", "source_ms16_unsynced", "x_cm", "y_cm", "sequence", "test", "inverted", "wire_hex"],
        "imu": ["seq", "board_us", "sensor_us", "dt_us", "flags"] + [f"value_{i}" for i in range(16)],
        "depth": ["board_us", "seq", "pressure_pa", "temp_centi_c", "raw_d1", "raw_d2", "reserved"],
    }
    ready = part == "packets" and bool((metadata or {}).get("packet_ready_time_available"))
    if ready:
        fields[part] += ["decode_delay_us", "ready_us"]
    with source.open("rb") as inp, target.open("w", newline="", encoding="utf-8") as out:
        writer = csv.writer(out); writer.writerow(fields[part])
        while True:
            data = inp.read(FORMATS[part].size)
            if not data: break
            if len(data) != FORMATS[part].size: raise ValueError("partial record")
            row = list((PACKET_READY if ready else FORMATS[part]).unpack(data))
            if part == "packets":
                if (metadata or {}).get("source_time_available") is False:row[4] = ""
                row[5] /= 10; row[6] /= 10
                meta = metadata or {}
                wire_bytes = (7 if meta.get("crc_bits", 16) == 8 else 8) if meta.get("bitrate") == 400 else 11
                row[10] = row[10][:wire_bytes].hex()
                if ready:row.append(row[1]+row[-1])
            writer.writerow(row)


def download(base, root=ROOT, expected=None):
    meta = status(base)
    if expected is not None and identity(meta) != identity(expected):
        raise ValueError("session changed before download")
    if meta.get("state") != "frozen" or meta.get("decoder_inflight") or not meta.get("session_id"):
        raise ValueError("a complete frozen session is required")
    root.mkdir(parents=True, exist_ok=True)
    run = root / (dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + str(meta["session_id"]))
    run.mkdir()
    # Preserve the actual status before a later interrupted transfer. This is
    # explicitly partial evidence, never a fabricated completed archive.
    (run / "capture_metadata.partial.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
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
        rows_csv(part, target, run / (part + ".csv"), meta)
        hashes[target.name] = digest.hexdigest()
        (run / "download_progress.partial.json").write_text(json.dumps({"complete": False, "verified_parts": hashes}, indent=2), encoding="utf-8")
    after = status(base)
    if identity(after) != identity(meta) or after.get("state") != "frozen" or any(after[k + "_count"] != meta[k + "_count"] for k in FORMATS):
        raise ValueError("session changed during download")
    (run / "metadata.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    for name in ["metadata.json"] + [part + ".csv" for part in FORMATS]:
        hashes[name] = hashlib.sha256((run / name).read_bytes()).hexdigest()
    (run / "sha256.json").write_text(json.dumps(hashes, indent=2), encoding="utf-8")
    (run / "download_progress.partial.json").write_text(json.dumps({"complete": True, "verified_parts": hashes}, indent=2), encoding="utf-8")
    (run / "download_progress.partial.json").rename(run / "download_progress.json")
    (run / "capture_metadata.partial.json").rename(run / "capture_metadata.json")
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


def online_line(meta):
    """Display only observations from this response; never reuse old XY on an error."""
    state = meta.get("state")
    route = f"眼{meta.get('eye', '?')}/通道{meta.get('channel', '?')}"
    if state == "scanning":
        index = meta.get("scan_channel_index", 0)
        rows = meta.get("scan_results", [])
        row = rows[index] if isinstance(index, int) and 0 <= index < len(rows) else {}
        stage = "恢复/切换" if meta.get("scan_restore_pending") else "观察"
        kind = meta.get("scan_stage")
        label = {"strength_sweep":"快速测强度", "strength_probe":"穿插测强度", "candidate_verification":"验证候选通道"}.get(
            kind,"运动重扫" if meta.get("rescan_active") else "扫描")
        target = meta.get("scan_channels_target",8)
        strength = (f"强度估计 {row.get('probe_strength', 0):.1f} counts" if kind in ("strength_sweep","strength_probe")
                    else f"本路有效包 {row.get('packets', 0)} | 调制幅值 {row.get('amplitude_counts', 0):.1f} counts")
        return f"{label} {meta.get('scan_channels_completed', 0)}/{target} | {route} {stage} | {strength}"
    labels = {"locking": "配置所选通道", "countdown": "准备", "recording": "记录", "frozen": "已冻结", "idle": "空闲"}
    text = f"{labels.get(state, state)} | {route} | 有效包 {meta.get('packets_count', 0)}"
    if meta.get("rescan_active"):
        text += " | 重扫后配置通道，等待新光包"
    elif meta.get("signal_lost"):
        text += " | 光信号丢失，等待重新选路" if meta.get("rescan_interval_s") else " | 光信号丢失，仍保留原通道"
    elif state != "frozen" and meta.get("current_packet_available") is False:
        text += " | 等待本次锁定后的新光包"
    else:
        packet = meta.get("last_packet")
        if packet:
            kind = "最近测试坐标" if packet.get("test") else "最近接收坐标"
            text += f" | {kind} X={packet['x_cm']:.1f} cm Y={packet['y_cm']:.1f} cm 序号={packet['sequence']}"
        elif state == "recording":
            text += " | 等待首个有效光包"
    if meta.get("reason"):
        text += " | " + meta["reason"]
    return text


def watch(base, root=ROOT, interval=1.0, timeout_s=300, download_on_finish=False, expected=None):
    """Read-only observer bound to one device/boot/session. Never starts, stops,
    releases or rebinds a session. Status snapshots are not a full packet stream.
    """
    if not math.isfinite(interval) or not .5 <= interval <= 5:
        raise ValueError("在线刷新间隔须为 0.5..5 秒")
    if not math.isfinite(timeout_s) or not 1 <= timeout_s <= 3600:
        raise ValueError("在线等待时限须为 1..3600 秒")
    first = status(base, timeout=3)
    if expected is not None and identity(first) != identity(expected):
        raise ValueError("session changed before online monitoring")
    if first.get("state") == "idle" or not first.get("session_id"):
        raise ValueError("请先启动一次接收试验，再在线监看")
    bound = identity(first)
    root = Path(root); root.mkdir(parents=True, exist_ok=True)
    run = root / (dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + f"_{first['session_id']}_online")
    run.mkdir()
    print("在线状态日志:", run)
    print("按 Ctrl+C 只结束监看；板端仍按原定时限记录。")
    outcome = {"format": "optical_link_online_v1", **bound, "interval_s": interval,
               "scope": "HTTP status snapshots, not a complete packet stream; full raw/packet data requires frozen download",
               "result": "monitoring", "download": None}
    started = time.monotonic(); current = first; polls = 0; errors = 0
    with (run / "status.jsonl").open("x", encoding="utf-8") as log:
        def event(kind, **values):
            log.write(json.dumps({"kind": kind, "observed_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
                                  "elapsed_s": round(time.monotonic() - started, 3), **values}, ensure_ascii=False, allow_nan=False) + "\n")
            log.flush()
        try:
            while True:
                if current is not None:
                    if identity(current) != bound or current.get("state") == "idle":
                        event("session_changed", status=current)
                        raise ValueError("设备、启动或会话已改变；停止监看，不下载其他会话")
                    polls += 1; event("status", status=current); print(online_line(current), flush=True)
                    if current.get("state") == "frozen" and not current.get("decoder_inflight"):
                        outcome["result"] = "frozen"
                        outcome["board_reason"] = current.get("reason", "")
                        if download_on_finish:
                            target = download(base, run, expected=bound)
                            outcome["download"] = str(target)
                            event("download_verified", path=str(target))
                            print("完整记录已下载并校验:", target)
                        break
                remaining = timeout_s - (time.monotonic() - started)
                if remaining <= 0:
                    raise TimeoutError("在线等待超时；板端按原定时限记录，稍后可单独下载")
                time.sleep(min(interval, remaining))
                if time.monotonic() - started >= timeout_s:
                    raise TimeoutError("在线等待超时；板端按原定时限记录，稍后可单独下载")
                try:
                    current = status(base, timeout=max(.001, min(3, timeout_s - (time.monotonic() - started))))
                except (OSError, urllib.error.URLError) as exc:
                    errors += 1; current = None
                    event("connection_error", error=str(exc))
                    print("网络状态不可用，当前坐标未更新；继续等待同一会话。", flush=True)
        except KeyboardInterrupt:
            outcome["result"] = "observer_stopped"
            event("observer_stopped")
            print("已结束监看；未发送停止或释放命令。")
        except Exception as exc:
            outcome["result"] = "error"; outcome["error"] = str(exc)
            event("error", error=str(exc))
            raise
        finally:
            outcome.update(polls=polls, connection_errors=errors)
            (run / "summary.json").write_text(json.dumps(outcome, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return run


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
    start.add_argument("--bitrate", type=int, choices=[25, 50, 100, 125, 250, 400, 500], default=50)
    start.add_argument("--crc-bits", type=int, choices=[8, 16], help="400bit/s默认CRC8；旧池协议对照选16；其他速率只支持16")
    start.add_argument("--scan-mode", choices=["interleaved", "full"], help="400 bit/s自动模式默认穿插快扫；full为逐路完整验证")
    start.add_argument("--rescan-interval-s", type=int, help="锁定接收多少秒后再探测；穿插默认2，full默认10，0关闭周期扫描")
    start.add_argument("--switch-margin-pct", type=int, help="新通道至少增强百分之多少才换路，默认20；0..100")
    start.add_argument("--equalize", action=argparse.BooleanOptionalAction, default=None)
    start.add_argument("--min-amplitude-counts", type=float, default=64)
    start.add_argument("--watch", action="store_true", help="启动后在线显示当前会话并保存状态日志")
    start.add_argument("--download", action="store_true", help="配合 --watch，在冻结后下载完整记录")
    start.add_argument("--output", type=Path, default=ROOT)
    monitor = sub.add_parser("watch", help="在线监看已开始的会话，不发送控制命令")
    monitor.add_argument("--interval-s", type=float, default=1.0)
    monitor.add_argument("--timeout-s", type=float, default=300)
    monitor.add_argument("--download", action="store_true", help="冻结后下载完整记录，不自动释放")
    monitor.add_argument("--output", type=Path, default=ROOT)
    sub.add_parser("stop"); rel = sub.add_parser("release"); rel.add_argument("--archive", type=Path, required=True)
    dl = sub.add_parser("download"); dl.add_argument("--output", type=Path, default=ROOT)
    a = p.parse_args()
    if a.action == "download": print(download(a.url, a.output)); return
    if a.action == "watch":
        print(watch(a.url, a.output, a.interval_s, a.timeout_s, a.download)); return
    if a.action == "start":
        if not math.isfinite(a.min_amplitude_counts) or a.min_amplitude_counts <= 0: p.error("amplitude must be finite and positive")
        if (a.eye is None) != (a.channel is None): p.error("手选时必须同时提供 --eye 和 --channel")
        if a.download and not a.watch: p.error("start 的 --download 须与 --watch 一起使用")
        selection = {"auto_select": True} if a.eye is None else {"eye": a.eye, "channel": a.channel}
        scan_mode = a.scan_mode
        if scan_mode is None and a.eye is None and a.bitrate == 400: scan_mode = "interleaved"
        if scan_mode is not None:
            if scan_mode == "interleaved" and (a.eye is not None or a.bitrate != 400):
                p.error("穿插快扫只用于400 bit/s自动选路")
            selection["scan_mode"] = scan_mode
        rescan = a.rescan_interval_s
        if rescan is None and a.eye is None and a.bitrate == 400: rescan = 2 if scan_mode == "interleaved" else 10
        if rescan is not None:
            if not 0 <= rescan <= 3600: p.error("重扫间隔须为0..3600秒")
            if rescan and a.eye is not None: p.error("周期重扫需要自动选路，不能同时手选眼/通道")
            selection["rescan_interval_s"] = rescan
        if a.switch_margin_pct is not None:
            if not 0 <= a.switch_margin_pct <= 100: p.error("换路门限须为0..100%")
            selection["switch_margin_pct"] = a.switch_margin_pct
        equalize = a.bitrate == 400 if a.equalize is None else a.equalize
        crc_bits = a.crc_bits if a.crc_bits is not None else (8 if a.bitrate == 400 else 16)
        if crc_bits == 8 and a.bitrate != 400: p.error("CRC8只支持400bit/s池协议")
        result = control(a.url, "start", **selection, delay_s=a.delay_s, duration_s=a.duration_s, bitrate=a.bitrate, equalize=equalize, min_amplitude_counts=a.min_amplitude_counts, crc_bits=crc_bits)
        if a.watch:
            print(watch(a.url, a.output, download_on_finish=a.download, expected=result)); return
    elif a.action == "release":
        current = status(a.url); verify_archive(a.archive, current)
        result = control(a.url, "release", expected=current)
    elif a.action == "stop": result = control(a.url, a.action)
    else: result = status(a.url)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__": main()
