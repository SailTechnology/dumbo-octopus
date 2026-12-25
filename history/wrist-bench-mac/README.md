# Mac 腕部拍动调试台与地面站 1.0.2

本目录保存 Mac 上的单舵机调试网页、启动脚本、原测试、旧地面站源码和地面站依赖的光学工具。仓库根目录的[地面站 1.6.1](../../地面站/)另行保留。两套地面站使用各自的代码和数据目录。

**本地调试台关闭网页后不会自动停止。** 使用时请核对主板、通道、行程和停顿参数。结束前点击停止，并确认主板已停止 PWM 输出。停止 PWM 不会切断舵机电源。

## 入口

- Mac 启动脚本为[腕部拍动调试.command](firmware/controller/tools/腕部拍动调试.command)。下载后保留本目录结构。调试台使用本机端口 `8877`，默认主板地址需按实际连接核对。
- [调试台源码](firmware/controller/tools/wrist_flap_debug.py) · [原使用说明](firmware/controller/WRIST_FLAP_DEBUG.md) · [原测试](firmware/controller/tests/test_wrist_flap_debug.py)
- [旧地面站入口](地面站/app.py) · [旧地面站说明](地面站/README.md) · [光学工具](firmware/controller/tools/optical_eye_viewer/)

在仓库根目录运行以下命令可离线预览旧地面站。使用单独的端口，关闭设备自动搜索。

```sh
cd history/wrist-bench-mac
python3 地面站/app.py --no-discovery --port 8871 --page servos
```

## 归档核对（2026-12-26）

- 旧地面站在离线模式下返回版本 1.0.2。首页、主脚本、舵机页和测力页脚本、模型说明均能读取。
- 腕部脚本通过启动文件语法检查。原 Python 测试使用本机模拟主板，29 项中 24 项通过、5 项失败。代码和测试保持原样。未连接实机或下发动作。
- **原说明和部分测试写的是旧默认值。** 本地 `FlapConfig` 默认释放占比为 67%，A 端停顿 200 ms，B 端保持 150 ms。旧默认值为 50% 和两端 0 ms。给遗漏这些参数的测试输入显式补上旧值后，可以复现旧的时间和波形预期。

| 失败用例 | 本地代码的结果 | 原测试预期 |
| --- | --- | --- |
| `test_default_is_valid` | 释放占比 67% | 50% |
| `test_hold_validation_and_timing` | 拍动 300 ms | 400 ms |
| `test_known_wrist_cycle_preset` | 拍动约 310 ms | 约 350 ms |
| `test_timing_and_speed_summary` | 拍动 162.5 ms | 250 ms |
| `test_pulse_direction` | 半周期指令 1257 µs | 1200 µs |

在本目录运行 `python3 -m unittest -v firmware/controller/tests/test_wrist_flap_debug.py` 可复查原测试。波形数值表示指令，机械角度和带载表现需另行测量。

## 固件和实验资料

| 日期 | 归档内容 |
| --- | --- |
| 2026-11-25 | 测试主板 0.9.7-n8r8 的[升级记录](records/2026-11-25/ota_result.json)和[镜像 SHA-256](records/2026-11-25/controller-0.9.7-n8r8.bin.sha256)。镜像内置联网和升级凭据，仅保留在原机。记录中的镜像路径已改为发布文件名。 |
| 2026-12-11 | A55 [原批次计划](records/2026-12-11/plan_wrist_7mm.json)与[现场标注](records/2026-12-11/会话标注.json)。批次垫距为 7 mm，现场标注为距离腕部上表面 8 mm，二者测量基准不同。该批次 59 个本地文件逐项匹配[原始校验清单](../../docs/experiments/2026-12-11-three-axis-force/today-files.sha256)。见[实验说明](../../docs/experiments/2026-12-11-three-axis-force/README.md)及[原发布页](https://github.com/SailTechnology/dumbo-octopus/releases/tag/three-axis-force-20261211)中的 `three-axis-force-20261211-wrist-7mm.zip`。 |
| 2026-12-21 | [1.5.0 展腕定深锁航与前进](../../docs/experiments/pool-20261221/README.md)和[1.6.0 定深锁航与协同](../../docs/experiments/pool-20261221/1.6.0/README.md)共四份原始导出。已核对本地文件与仓库版本的 SHA-256。 |

本目录不含 Mac 应用运行环境、设备连接配置、缓存或腕部调试台单次运行日志。归档文件见 [SHA256SUMS](SHA256SUMS)，可在本目录运行 `shasum -a 256 -c SHA256SUMS` 校验。
