"""Recover an identified batch and inventory its original force recording."""
import csv
import hashlib
import json
import math
import os
import shutil
import sqlite3
import tempfile
from contextlib import closing
from datetime import datetime
from pathlib import Path


LOGS = (
    ("frames", "frames", 160000, ["frame_index", "time_us", *[f"s{i}_us" for i in range(5)]]),
    ("power", "power_rows", 24032, ["observed_us", "adc_sample_ms", "pack_v", "cell0_v", "cell1_v", "valid_mask",
        *[f"s{i}_{name}" for i in range(5) for name in ("sample_ms", "bus_v", "current_a")]]),
    ("events", "event_rows", 2048, ["observed_us", "event_type", "group", "value", "nominal_group_us"]),
    ("imu", "imu_rows", 90000, ["time_us", "roll_cdeg", "pitch_cdeg", "yaw_cdeg",
        "gyro_x_ddeg_s", "gyro_y_ddeg_s", "gyro_z_ddeg_s",
        "accel_x_mm_s2", "accel_y_mm_s2", "accel_z_mm_s2"]),
)
TERMINAL = ("complete", "failed", "archived")
DAQ_FILES = ("metadata.json", "samples.csv", "adc_payload.bin", "usb_transfers.bin", "transfers.jsonl")
LOG_PAGE_ROWS = 64


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for block in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def save(path, data):
    with path.open("w", encoding="utf-8") as file:
        json.dump(data, file, ensure_ascii=False, indent=2, allow_nan=False)
        file.write("\n")


def matching(board, manifest, manifest_sha):
    return (board.get("protocol") == "fin_batch_v1" and
            all(board.get(key) == manifest[key] for key in ("run_id", "device_id", "wave_sha256")) and
            board.get("manifest_sha256") == manifest_sha)


def recover_board(batch, request):
    manifest_file = batch / "manifest.json"
    raw = manifest_file.read_bytes()
    manifest, manifest_sha = json.loads(raw), hashlib.sha256(raw).hexdigest()
    require(manifest["mode"] == "real", "只有实机批次可回收")
    dest = batch / "collected"
    expected_files = {"board.json", *[kind + ".csv" for kind, _, _, _ in LOGS]}
    if dest.exists():
        receipt = read(dest / "manifest.json")
        require(receipt["run_id"] == manifest["run_id"] and set(receipt["files"]) == expected_files and
                all(sha(dest / n) == value for n, value in receipt["files"].items()), "已有回收文件校验失败")
        board = read(dest / "board.json")
        require(matching(board, manifest, manifest_sha), "已有回收文件与当前批次不符")
        return board
    require(request is not None, "出水重连到该批次机器人后再回收")
    board = request("/api/fin-batch")
    require(matching(board, manifest, manifest_sha) and board.get("state") in TERMINAL,
            "批次未结束，或连接的机器人运行身份不符")
    require(board.get("trace_available") and board.get("boot_id") == board.get("trial_boot"),
            "板端易失日志不可用，请保留测力原始记录")
    cache_path = batch / ".fin-batch-download.sqlite3"
    identity = json.dumps({key: board[key] for key in (
        "run_id", "device_id", "manifest_sha256", "wave_sha256", "boot_id",
        "trial_boot", "armed_us", "completed_groups", "group_records",
        *(key for _, key, _, _ in LOGS),
    )}, sort_keys=True, separators=(",", ":"))
    with closing(sqlite3.connect(cache_path)) as cache, tempfile.TemporaryDirectory(prefix=".collected-", dir=batch) as temp:
        with cache:
            cache.execute("CREATE TABLE IF NOT EXISTS batch (id INTEGER PRIMARY KEY, identity TEXT NOT NULL)")
            cache.execute("INSERT OR IGNORE INTO batch VALUES (1, ?)", (identity,))
            require(cache.execute("SELECT identity FROM batch WHERE id = 1").fetchone() == (identity,),
                    "板端日志身份或记录数量已变化，已保留上次下载")
            cache.execute("CREATE TABLE IF NOT EXISTS pages (kind TEXT, offset INTEGER, rows TEXT NOT NULL, "
                          "PRIMARY KEY (kind, offset))")
        stage = Path(temp) / "collected"
        stage.mkdir()
        save(stage / "board.json", board)
        # Recover the IMU and timing events ahead of the larger PWM log.
        for kind, key, limit, columns in reversed(LOGS):
            count = board[key]
            require(type(count) is int and 0 <= count <= limit, f"{kind} 行数无效")
            with (stage / f"{kind}.csv").open("w", encoding="utf-8-sig", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(columns)
                for offset in range(0, count, LOG_PAGE_ROWS):
                    cached = cache.execute("SELECT rows FROM pages WHERE kind = ? AND offset = ?",
                                           (kind, offset)).fetchone()
                    if cached is None:
                        page = request(f"/api/fin-batch-log?kind={kind}&offset={offset}&count={LOG_PAGE_ROWS}")
                        require(all(page.get(k) == board[k] for k in ("boot_id", "run_id", "wave_sha256")) and
                                page.get("offset") == offset and page.get("total") == count,
                                f"{kind} 日志身份或总行数不符")
                        rows = page["rows"]
                    else:
                        rows = json.loads(cached[0])
                    require(isinstance(rows, list) and len(rows) == min(LOG_PAGE_ROWS, count - offset),
                            f"{kind} 日志页长度不符")
                    for row in rows:
                        require(isinstance(row, list) and len(row) == len(columns) and
                                all((v is None and kind == "power") or
                                    (type(v) in (int, float) and math.isfinite(v)) for v in row), f"{kind} 日志列异常")
                    if cached is None:
                        with cache:
                            cache.execute("INSERT INTO pages VALUES (?, ?, ?)",
                                          (kind, offset, json.dumps(rows, separators=(",", ":"))))
                    writer.writerows(rows)
                file.flush()
                os.fsync(file.fileno())
        save(stage / "manifest.json", dict(run_id=manifest["run_id"],
             files={name: sha(stage / name) for name in sorted(expected_files)}))
        stage.rename(dest)
    cache_path.unlink(missing_ok=True)
    return board


def force_alignment(board, clock, metadata):
    if (clock.get("run_id") != board["run_id"] or clock.get("boot_id") != board["boot_id"] or
            clock.get("board_armed_us") != board["armed_us"] or "host_midpoint_unix_ns" not in clock):
        return dict(method="unavailable")
    rate = metadata["nominal_rate_hz"]
    before = metadata.get("trigger_before_unix_ns")
    after = metadata.get("trigger_after_unix_ns")
    arm = clock["host_midpoint_unix_ns"]
    source = "host_unix"
    monotonic = (metadata.get("trigger_before_monotonic_ns"), metadata.get("trigger_after_monotonic_ns"),
                 clock.get("host_midpoint_monotonic_ns"))
    if all(type(t) is int for t in monotonic) and 0 < monotonic[0] <= monotonic[1] <= monotonic[2]:
        before, after, arm = monotonic
        source = "host_monotonic"
    if type(before) is int and type(after) is int and before <= after:
        start_ns = (before + after) // 2
        trigger_bound = (after - before) / 2e9
    else:
        start_ns = round(datetime.fromisoformat(metadata["start_utc"]).timestamp() * 1e9)
        trigger_bound = None
    offset = board["armed_us"] / 1e6 - (arm - start_ns) / 1e9
    return dict(method="arm_estimate", board_s_at_force_zero=offset, force_rate_hz=rate,
                host_clock=source,
                arm_round_trip_bound_s=clock["uncertainty_s"], usb_trigger_bound_s=trigger_bound,
                sampler_clock_drift_measured=False, phase_metrics_available=False)


def export_session(session, board, force_dir=None, vendor_file=None):
    batch = session / "批次"
    out = batch / "整理"
    if out.exists():
        receipt = read(out / "汇总.json")
        require(receipt["run_id"] == board["run_id"] and
                all(sha(session / path) == digest for path, digest in receipt["sha256"].items()),
                "已有整理文件校验失败")
        return receipt
    clock_file = batch / "arm_clock.json"
    clock = read(clock_file) if clock_file.is_file() else {}
    bound = clock.get("force", {}).get("source")
    if bound:
        recorded = session / "USB采集" / Path(bound).parent.name
        require(force_dir is None or force_dir.resolve() == recorded.resolve(), "当前测力文件与 ARM 绑定不同")
        force_dir = recorded
    require(force_dir is not None or vendor_file is not None, "板端日志已回收，请接入本轮力文件再整理")
    files = [batch / "manifest.json", batch / "wave.u16le", batch / "collected" / "manifest.json",
             *[p for p in (batch / "collected").iterdir() if p.suffix == ".csv" or p.name == "board.json"]]
    files.extend(batch / name for name in ("release.json", "plan.json", "command_angles.csv", "side_view.json",
                 "execution.csv", "notes.json", "board_snapshot.json", "uploaded.json", "arm_ack.json",
                 "arm_intent.json", "arm_clock.json") if (batch / name).is_file())
    for folder in ("sources", "evidence"):
        files.extend(p for p in (batch / folder).rglob('*') if p.is_file())
    alignment = dict(method="unavailable")
    with tempfile.TemporaryDirectory(prefix=".export-", dir=batch) as temp:
        stage = Path(temp) / "整理"
        stage.mkdir()
        hashes = {}
        force = {}
        if force_dir is not None:
            require(force_dir.resolve().is_relative_to((session / "USB采集").resolve()), "USB 目录不在本次会话")
            meta = read(force_dir / "metadata.json")
            require(meta["state"] in ("stopped", "error"), "停止 USB 采集并落盘后再整理")
            require(sha(force_dir / "adc_payload.bin") == meta["adc_sha256"] and
                    sha(force_dir / "usb_transfers.bin") == meta["usb_sha256"], "USB 原始数据校验失败")
            files.extend(force_dir / name for name in DAQ_FILES)
            force = {key: meta.get(key) for key in ("samples", "state", "rail_counts", "trailing_bytes", "usb_status_errors", "error", "stop_error")}
            if bound:
                alignment = force_alignment(board, clock, meta)
            force["run_binding"] = "arm" if bound else "operator_selected"
        else:
            require(vendor_file.is_file(), "厂家力文件不存在")
            before = vendor_file.stat()
            name = "manufacturer" + vendor_file.suffix.lower()
            shutil.copyfile(vendor_file, stage / name)
            after = vendor_file.stat()
            require((before.st_ino, before.st_mtime_ns, before.st_size) ==
                    (after.st_ino, after.st_mtime_ns, after.st_size), "厂家文件仍在追加，请停止厂家采集后重试")
            hashes[(out / name).relative_to(session).as_posix()] = sha(stage / name)
            files.append(session / "测力配置.json")
            force = dict(run_binding="operator_selected", filename=vendor_file.name)
        hashes.update((p.relative_to(session).as_posix(), sha(p)) for p in files)
        manifest = read(batch / "manifest.json")
        require(hashes[(batch / "wave.u16le").relative_to(session).as_posix()] == manifest["wave_sha256"],
                "批次波形哈希不一致")
        if manifest.get("side_view_sha256"):
            require(hashes.get((batch / "side_view.json").relative_to(session).as_posix()) == manifest["side_view_sha256"],
                    "批次侧视轨迹哈希不一致")
        offset = alignment.get("board_s_at_force_zero")
        rate = alignment.get("force_rate_hz")
        records = board.get("group_records", [])
        require(len(records) == len(manifest["groups"]), "板端组记录与清单组数不符")
        with (stage / "批次索引.csv").open("w", encoding="utf-8-sig", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["group", "condition", "label", "group_state", "start_board_us", "stop_board_us",
                             "written_frames", "start_force_s_estimate", "stop_force_s_estimate",
                             "first_force_sample_estimate", "last_force_sample_estimate", "force_window"])
            for record, group in zip(records, manifest["groups"]):
                number, _, _, _, start, stop, count, *_ = record
                force_times = [round(t / 1e6 - offset, 6) if t and offset is not None else None for t in (start, stop)]
                first = last = None
                coverage = "unavailable"
                if rate and type(force.get("samples")) is int and all(t is not None for t in force_times):
                    first = math.ceil(force_times[0] * rate)
                    last = math.floor(force_times[1] * rate)
                    coverage = "within_record_extent" if 0 <= first <= last < force["samples"] else "outside_record_extent"
                state = "complete" if number <= board["completed_groups"] else "interrupted" if start or count else "not_started"
                writer.writerow([number, group["condition_id"], group["label"], state, start or None,
                                 stop or None, count, *force_times, first, last, coverage])
        hashes[(out / "批次索引.csv").relative_to(session).as_posix()] = sha(stage / "批次索引.csv")
        setup = read(batch / "release.json").get("setup", {}) if (batch / "release.json").is_file() else {}
        receipt = dict(run_id=board["run_id"], state=board["state"], reason=board.get("reason"), setup=setup,
                       planned_groups=len(manifest["groups"]), rehearsal=manifest.get("rehearsal"),
                       completed_groups=board["completed_groups"], imu_rows=board["imu_rows"],
                       imu_dropped=board.get("imu_dropped"), force=force, alignment=alignment, sha256=hashes)
        save(stage / "汇总.json", receipt)
        stage.rename(out)
    return receipt
