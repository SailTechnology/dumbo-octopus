"""Upload an application image to the inactive slot and verify its new boot."""
import argparse
import hashlib
import json
import re
import time
import urllib.error
import urllib.request
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--device-id", required=True)
    parser.add_argument("--image", type=Path, required=True)
    parser.add_argument("--token-file", type=Path, default=Path.home() / ".cache/dumbo-beacon/private/ota_credentials.local.h")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    url = args.url.rstrip("/")

    def state():
        with opener.open(url + "/api/ota", timeout=5) as response:
            return json.load(response)

    before = state()
    if before.get("project") != "dumbo_beacon" or before.get("device_id") != args.device_id.lower():
        raise RuntimeError("Device is not the explicitly confirmed independent beacon")
    if before["busy"] or not before["boot_confirmed"] or not before["credential_configured"]:
        raise RuntimeError("OTA not ready; wait for boot confirmation")
    image = args.image.read_bytes()
    if not 288 <= len(image) <= before["max_image_bytes"] or image[0] != 0xE9:
        raise RuntimeError("Image does not fit application slot")
    version = image[48:80].split(b"\0", 1)[0].decode("ascii")
    project = image[80:112].split(b"\0", 1)[0].decode("ascii")
    elf_hash = image[176:208].hex()
    suffix = "-" + before["board_profile"]
    if project != "dumbo_beacon" or not version.endswith(suffix):
        raise RuntimeError("Expected dumbo_beacon image matching the target board profile")
    match = re.search(r'^#define\s+DUMBO_OTA_TOKEN\s+"([0-9a-f]{64})"\s*$', args.token_file.read_text(), re.M)
    if not match:
        raise RuntimeError("Local OTA credential missing or invalid")
    digest = hashlib.sha256(image).hexdigest()
    print(f"Uploading {len(image)} bytes: {version}, {before['running_partition']} -> {before['update_partition']}", flush=True)
    request = urllib.request.Request(url + "/api/ota", data=image, method="POST", headers={
        "Content-Type": "application/octet-stream", "Authorization": "Bearer " + match[1],
        "X-Firmware-SHA256": digest, "X-Device-ID": before["device_id"],
    })
    with opener.open(request, timeout=120) as response:
        accepted = json.load(response)
    if not accepted.get("accepted"):
        raise RuntimeError("OTA upload rejected")
    print("Image accepted; verifying reboot and boot checks...", flush=True)
    deadline = time.monotonic() + 90
    after = None
    while time.monotonic() < deadline:
        try:
            after = state()
            if (after["device_id"] == before["device_id"] and after["version"] == version and
                    after["app_elf_sha256"] == elf_hash and after["running_partition"] == before["update_partition"] and
                    after["boot_confirmed"] and after["image_state"] == 2):
                break
        except (OSError, ValueError, urllib.error.URLError):
            pass
        time.sleep(1)
    else:
        raise RuntimeError("Upload accepted but new image did not pass boot verification")
    result = {"image": str(args.image.resolve()), "bytes": len(image), "sha256": digest,
              "before": before, "after": after, "new_slot_boot_verified": True}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"version": after["version"], "partition": after["running_partition"],
                      "boot_confirmed": after["boot_confirmed"], "rollback_enabled": after["rollback_enabled"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
