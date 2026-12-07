# 可选 19 姿态标定动作提示

这份动作文件帮助任务前采集覆盖更充分的方向，不提供角度真值，也不自动提高已安装参数的精度。已完成离线合成与工具检查，尚未核对主板外观到 IMU 本体轴的机械映射，尚未执行这组实物动作。研究和限制见 [标定动作设计与 ALAC 验证](../../outputs/controller_navigation_20261020/advanced_algorithm_study/标定动作设计与ALAC验证_20261021.md)。

## 离线预览

从工作区根目录运行；这条命令在预览后返回，不连接设备：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --preview-sequence firmware/controller/tools/calibration_sequence_19.json
```

初始比力方向约为 IMU 的 Z+。正角按右手规则绕当前 IMU 本体轴旋转。每次约 1 秒转动，随后固定到下一声；第 3、6、…、54 秒提示，共 18 次换向、19 姿态、60 秒记录。角度是建议，实际方向由采样估计，不作为拟合器的已知观测。

```text
Y+90, Z+90, X+60, X+90, X+90, Y-90,
Z-90, X+60, Z-90, X+90, Y-90, X+90,
Z+90, Y-90, Z+90, X-45, X+90, Y+90
```

## 操作者在场后的采集

先核对 IMU 轴向、可执行的摆放方式和固定条件。已能跟随提示，且设备允许进行任务前标定时才运行下列命令；本轮休息期间没有执行：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --run --joint-intrinsics --sequence-json firmware/controller/tools/calibration_sequence_19.json
```

工具先处理已有冻结记录，再启动 30 秒人工静置校正。若校正后的启动平均比力与计划初始方向相差超过 20°，不开始记录。每次转动后必须真正固定；静态区间是操作者协议，不是程序从“安静”信号证明的零速度。保持当前 ±2 g / ±250°/s 范围并避免敲击；不适合这组动作时可继续使用原默认提示。

新增选项只改变提示，仍使用 [IMU_INTRINSICS.md](IMU_INTRINSICS.md) 中的 `fit_imu_intrinsics.py`，不会自动调用离线 Earth-aware 原型或 ALAC。程序只生成候选，不上传模型；候选需要独立数据和运动验证。

任务前存在静置/换向步骤，与任务内连续运动的条件不同。导航期间没有新增零速更新、速度衰减或死区。当前真实 30 秒 / 10 cm 指标仍未通过验收。

## 已完成的检查

离线预览在不可达地址下成功；默认原协议保持一致。错误命令组合、超角度、NaN、错误方向/时刻、非单位初始方向和缺动作均拒绝。详见 [工具验证 JSON](../../outputs/controller_navigation_20261020/advanced_algorithm_study/calibration_sequence_tool_verification.json)。
