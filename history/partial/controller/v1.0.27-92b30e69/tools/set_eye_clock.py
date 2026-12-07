"""Select or inspect the verified hardware-clock sampler on the current Wi-Fi boot."""
import argparse
import json
import time
from urllib.request import ProxyHandler, Request, build_opener


def select(url, device, action, elf=None):
    client = build_opener(ProxyHandler({}))

    def request(path, body=None):
        data = json.dumps(body).encode() if body is not None else None
        query = Request(url.rstrip("/") + "/api/" + path, data=data,
                        headers={"Content-Type": "application/json", "Cache-Control": "no-cache"})
        with client.open(query, timeout=5) as response:
            return json.load(response)

    ota = request("ota")
    if ota["device_id"] != device or (elf and ota["app_elf_sha256"] != elf):
        raise ValueError("主板身份或固件摘要不匹配")
    status, eyes = request("status"), request("eyes")
    boot = status["boot_id"]
    if status["device_id"] != device or eyes["board_boot_id"] != boot:
        raise ValueError("主板或启动会话已变化")
    if "paced" not in eyes["sampler"]:
        raise ValueError("当前固件未提供硬件定时采样")
    if action != "status":
        if ota["busy"] or not ota["boot_confirmed"]:
            raise ValueError("等待当前固件完成启动确认")
        enable = action == "enable"
        if enable and (eyes["paused"] or len(eyes["eyes"]) != 2 or
                       not all(e["fresh"] and e["i2c_hz"] == 400000 for e in eyes["eyes"])):
            raise ValueError("双眼须在线并已建立 400 kHz 通信")
        reply = request("eyes", {"action": "sampler", "device_id": device, "boot_id": boot,
                                 "direct": enable, "irq_wait": enable, "paced": enable})
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            eyes = request("eyes")
            if eyes["board_boot_id"] != boot:
                raise ValueError("等待命令回执期间主板已重启")
            if eyes["sampler"]["command_id"] == reply["command_id"]:
                break
            time.sleep(.05)
        state = eyes["sampler"]
        if (state["command_id"] != reply["command_id"] or state["paced"] != enable or
                state["direct_enabled"] != enable):
            raise RuntimeError("采样模式未生效：" + str(state))
    return {"device_id": device, "boot_id": boot, "version": ota["version"],
            "sampler": eyes["sampler"], "hardware_clock": eyes["hardware_clock"]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("status", "enable", "standard"))
    parser.add_argument("--url", required=True)
    parser.add_argument("--device-id", required=True)
    parser.add_argument("--elf-sha256")
    options = parser.parse_args()
    print(json.dumps(select(options.url, options.device_id, options.action, options.elf_sha256),
                     ensure_ascii=False, indent=2))
