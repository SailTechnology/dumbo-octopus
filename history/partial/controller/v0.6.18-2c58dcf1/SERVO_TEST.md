# 五号舵机与无线升级

2026-10-21，固件 0.5.1-n8r8（功能自 0.5.0 加入）。五号表示第五路 S4，不存在 S5；PWM 为 GPIO8 → U4.6/14 → CN1.13，GND 为 CN1.14，V+ 为 CN1.15。电流来自 INA3221 0x41 CH2，使用原 10 mΩ 换算，未新增电压、电流修正。

## 空载试验

所有舵机上电默认 LOW，S0–S3 不启动 PWM。仅 S4 可通过 `POST /api/servo` 显式使能。50 Hz、LEDC 14 bit（20 ms 周期，约 1.22 μs/计数）；初次使能固定 1500 μs，后续只接收整数 1400–1600 μs，目标变化为 100 μs/s。指令脉宽不代表已测得的输出角。

每条指令有效期 100–1500 ms；整次使能最长 15 秒。超时、支路采样超过 500 ms、采样错误、支路电压不在 4.8–8.4 V、绝对电流达到 0.60 A 时停发。0.60 A 是本次空载筛查阈值，不是已确认的舵机额定/堵转电流。电流软件检查使用约 10 Hz 的现有测量，不能替代快速硬件限流。停 PWM 没有切断舵机电源，舵机失去信号后的保持行为需要实际验证。

网页提供中位及 ±20 μs 单次动作、停止按钮。自动试验工具执行中位 → +20 → 中位 → −20 → 中位，每步约 0.8 秒，记录电压、电流、复位状态；另用中位验证超时停发，退出时请求停止：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/test_servo5.py --output outputs/controller_servo_20261021/motion.json
```

工具通过电流和设备状态观察指令响应；没有角度反馈，机械转动、抖动、限位和真实 PWM 波形分别需要目视或仪器证据。用户已确认本次舵机空载，可以自由转动。

## 后续统一使用 OTA

本次首次用 USB 安装 OTA 与回滚启动加载器，此后应用更新走 `GET/POST /api/ota`。只接收本项目 ESP32-S3 N8R8 的应用 BIN；绑定设备 ID，验证请求 SHA256、ESP 镜像及项目/板型，写入未运行的应用槽，通过校验后重启。接口需要独立本机凭据，保存在工作区外 `~/.cache/dumbo-controller/private/ota_credentials.local.h`；工具自动读取，不在日志显示。

```powershell
# 一条命令编译、通过 Wi-Fi 上传并验证启动，不需要 USB
powershell -NoProfile -ExecutionPolicy Bypass -File firmware/controller/tools/dev.ps1 -Action ota
```

升级期间锁定 S4 并停发 PWM，不接受导航校准或记录。新应用至少运行 5 秒，通信服务、Wi-Fi、导航数值自检、传感器采样、电源与舵机驱动检查通过后标记 VALID；未确认应用在 60 秒仍未通过时尝试回滚。上传工具核对同一设备、目标应用槽、版本、ELF 哈希和 VALID 状态。

回滚需要上一有效槽仍完好；普通 OTA 不更新启动加载器、分区表或 NVS。当前没有独立维护应用、替代热点配网或已验证的断电救援，不能把日常 OTA 当作灌封后的完整救援方案。实机测试证据见 `outputs/controller_servo_20261021`；以结果文件为准，编译通过不代表已验证动作或断电回滚。
