"""Read a complete Flash backup in bounded chunks, with whole-device MD5 verification."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import site
import subprocess
import sys
import threading
import time

CHUNK_BYTES = 256 * 1024


def worker(args):
    esptool_dir = Path.home() / ".platformio/packages/tool-esptoolpy"
    site.addsitedir(str(esptool_dir / "_contrib"))
    sys.path.insert(0, str(esptool_dir / "_contrib"))
    sys.path.insert(0, str(esptool_dir))
    import esptool
    from esptool.cmds import detect_flash_size
    from esptool.util import flash_size_bytes

    target = Path(args.output)
    partial = target.with_suffix(target.suffix + ".partial")
    identity_file = target.with_suffix(target.suffix + ".device.json")
    if target.exists():
        raise RuntimeError("Refusing to overwrite a completed backup")
    esp = esptool.get_default_connected_device([args.port], args.port, 3, 115200, chip="esp32s3")
    success = False
    try:
        identity = {"mac": ":".join(f"{part:02x}" for part in esp.read_mac()), "expected_bytes": args.expected_bytes}
        if identity_file.exists():
            if json.loads(identity_file.read_text(encoding="utf-8")) != identity:
                raise RuntimeError("Backup belongs to a different device")
        else:
            identity_file.write_text(json.dumps(identity, indent=2) + "\n", encoding="utf-8")
        print("Backup device: " + identity["mac"], flush=True)
        esp = esp.run_stub()
        esp.change_baud(460800)
        esp.flash_spi_attach(0)
        size = flash_size_bytes(detect_flash_size(esp))
        if size != args.expected_bytes:
            raise RuntimeError(f"Flash capacity mismatch: detected {size}, expected {args.expected_bytes}")
        esp.flash_set_parameters(size)
        offset = partial.stat().st_size if partial.exists() else 0
        if offset > size:
            raise RuntimeError("Partial backup is too large")
        # Only the incomplete trailing block of this task's candidate may be discarded.
        offset = offset // CHUNK_BYTES * CHUNK_BYTES
        with partial.open("r+b" if partial.exists() else "x+b") as output:
            output.truncate(offset)
            output.seek(offset)
            while offset < size:
                amount = min(CHUNK_BYTES, size - offset)
                data = esp.read_flash(offset, amount)
                if len(data) != amount:
                    raise RuntimeError("Incomplete Flash block")
                output.write(data)
                output.flush()
                os.fsync(output.fileno())
                offset += amount
                print(f"Backup verified chunk: {offset}/{size} bytes", flush=True)
        print("Verifying the complete backup against device Flash MD5...", flush=True)
        device_md5 = esp.flash_md5sum(0, size).lower()
        host_md5 = hashlib.md5(partial.read_bytes()).hexdigest()
        if device_md5 != host_md5:
            raise RuntimeError("Whole-device Flash MD5 mismatch; upload remains blocked")
        partial.replace(target)
        print("Complete Flash MD5 verified: " + host_md5, flush=True)
        esp.hard_reset()
        success = True
    finally:
        esp._port.close()
    return success


def bounded_backup(args):
    target = Path(args.output)
    target.parent.mkdir(parents=True, exist_ok=True)
    for attempt in range(2):
        messages = queue.Queue()
        command = [sys.executable, "-u", str(Path(__file__).resolve()), "--worker", "--port", args.port,
                   "--output", str(target), "--expected-bytes", str(args.expected_bytes)]
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   encoding="utf-8", errors="replace",
                                   creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)

        def read_output(stream=process.stdout, destination=messages):
            for line in stream:
                destination.put(line)

        reader = threading.Thread(target=read_output, daemon=True)
        reader.start()
        last_progress = time.monotonic()
        stalled = False
        while process.poll() is None or not messages.empty():
            try:
                line = messages.get(timeout=0.2)
                print(line.rstrip(), flush=True)
                last_progress = time.monotonic()
            except queue.Empty:
                pass
            if process.poll() is None and time.monotonic() - last_progress > 35:
                print("Flash read made no progress for 35s; restarting from the last completed chunk.", flush=True)
                if os.name == "nt":
                    # The venv Python redirector can own another Python process holding COM9.
                    subprocess.run(["taskkill.exe", "/PID", str(process.pid), "/T", "/F"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, timeout=5)
                else:
                    process.kill()
                stalled = True
                break
        process.wait(timeout=5)
        reader.join(timeout=2)
        while not messages.empty():
            print(messages.get_nowait().rstrip(), flush=True)
        if not stalled and process.returncode == 0 and target.exists():
            return 0
        if target.exists():
            # A reset failure after verification must not be treated as an unverified backup.
            print("Backup file exists, but worker did not finish cleanly. Upload remains blocked.", flush=True)
            return 1
        print(f"Backup attempt {attempt + 1} failed; no Flash write has been performed.", flush=True)
    return 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--expected-bytes", required=True, type=int, choices=[4194304, 8388608])
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    options = parser.parse_args()
    if options.worker:
        worker(options)
    else:
        sys.exit(bounded_backup(options))
