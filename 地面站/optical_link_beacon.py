"""R8 optical XY transmitter CLI. Commands require explicit action; never OTA."""
import argparse
import datetime as dt
import json
import math
from pathlib import Path
import urllib.request

ROOT = Path("H:/Projects/小飞象章鱼仿生_光回传/outputs/optical_link/control")


def request(base, body=None):
    data = None if body is None else json.dumps(body, allow_nan=False).encode("utf-8")
    req = urllib.request.Request(base.rstrip("/") + "/api/optical-link", data=data,
        headers={"Content-Type": "application/json"} if data else {})
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(req, timeout=8) as response:
        return json.load(response)


def status(base):
    value = request(base)
    if (value.get("protocol") != "optical_xy_v1" or value.get("project") != "dumbo_beacon"
            or len(str(value.get("device_id", ""))) != 12):
        raise ValueError("不是支持光回传的 R8 信标")
    return value


def execute(base, action, **parameters):
    before = status(base)
    expected_crc = parameters.get("crc_bits",8 if parameters.get("bitrate")==400 else 16)
    if action == "start" and not before.get("pool_crc8_supported"):
        if parameters.get("bitrate") == 400 or expected_crc != 16:
            raise ValueError("信标固件不支持池模式与 CRC 配置，请升级灯板固件")
        parameters.pop("crc_bits", None)  # Preserve the earlier 88-bit API.
    body = {"action": action, "device_id": before["device_id"], **parameters}
    ack = request(base, body)
    if ack.get("device_id") != before["device_id"] or ack.get("accepted") is not True:
        raise ValueError("信标命令未确认")
    after = status(base)
    if (after.get("device_id") != before["device_id"] or
            after.get("applied_command_id") != ack.get("command_id") or
            after.get("last_command_result") != "ok"):
        raise ValueError("信标独立回读与命令确认不一致，请读取状态")
    if action == "start" and (not after.get("active") or
            any(after.get(k) != parameters[k] for k in ("channel", "mode", "offline", "bitrate"))):
        raise ValueError("信标实际运行参数与请求不一致")
    if action == "start" and after.get("crc_bits",16) != expected_crc:
        raise ValueError("信标 CRC 配置回读不一致")
    if action == "stop" and after.get("active"):
        raise ValueError("信标尚未停止")
    return {"request": body, "acknowledgement": ack, "readback": after}


def millimetres(cm):
    value = cm * 10
    if not math.isfinite(value) or value < 0 or value > 65535 or abs(value - round(value)) > 1e-7:
        raise argparse.ArgumentTypeError("坐标须为 0..6553.5 cm，步长 0.1 cm")
    return int(round(value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="R8 HTTP 地址")
    parser.add_argument("--output", type=Path, default=ROOT, help="控制确认日志目录（默认 H 盘）")
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("status")
    start = sub.add_parser("start")
    start.add_argument("--channel", type=int, choices=range(1, 11), required=True)
    start.add_argument("--bitrate", type=int, choices=[25, 50, 100, 125, 250, 400, 500], default=50)
    start.add_argument("--crc-bits", type=int, choices=[8, 16])
    start.add_argument("--mode", choices=["test", "live"], default="test")
    start.add_argument("--offline", action="store_true", help="允许断 Wi-Fi 后运行至原租约结束")
    start.add_argument("--lease-s", type=int, default=120)
    start.add_argument("--expiry-ms", type=int, default=1000)
    update = sub.add_parser("update")
    update.add_argument("--x-cm", type=float, required=True)
    update.add_argument("--y-cm", type=float, required=True)
    update.add_argument("--source-ms16", type=int, required=True,
                        help="原始动捕测量时刻的毫秒低16位；并非主板时刻")
    sub.add_parser("stop")
    args = parser.parse_args()
    if args.action == "start":
        if not 1 <= args.lease_s <= 3600 or not 500 <= args.expiry_ms <= 5000:
            parser.error("租约须为1..3600秒，数据有效期须为500..5000毫秒")
        crc_bits = args.crc_bits if args.crc_bits is not None else (8 if args.bitrate == 400 else 16)
        if crc_bits == 8 and args.bitrate != 400:
            parser.error("CRC8 仅适用于 400 bit/s 池模式")
        value = execute(args.url, "start", channel=args.channel, bitrate=args.bitrate, crc_bits=crc_bits,
                        mode=args.mode, offline=args.offline, lease_ms=args.lease_s * 1000,
                        expiry_ms=args.expiry_ms)
    elif args.action == "update":
        if not 0 <= args.source_ms16 <= 65535:
            parser.error("source-ms16须为0..65535")
        try:
            x, y = millimetres(args.x_cm), millimetres(args.y_cm)
        except argparse.ArgumentTypeError as exc:
            parser.error(str(exc))
        value = execute(args.url, "update", x_mm=x, y_mm=y, source_ms16=args.source_ms16)
    elif args.action == "stop":
        value = execute(args.url, "stop")
    else:
        value = {"readback": status(args.url)}
    args.output.mkdir(parents=True, exist_ok=True)
    target = args.output / (dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + args.action + ".json")
    target.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(value["readback"], ensure_ascii=False, indent=2))
    print("控制记录:", target)


if __name__ == "__main__":
    main()
