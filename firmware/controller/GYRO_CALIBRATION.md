# 本机陀螺比例与轴间误差标定

现有 NVS 六面参数校准的是加速度计，继续保留。新增工具用于离线估计陀螺 3×3 矩阵，采用多姿态静置重力方向约束和中间转动数据。原理参考 [Tedaldi 等，ICRA 2014](https://doi.org/10.1109/ICRA.2014.6907297)。只输出候选 JSON，不自动应用到设备；不向任务导航加入零速更新。

现进一步增加 [加速度计与陀螺全模型标定](IMU_INTRINSICS.md)，用于处理六面对角模型未包含的轴间误差。可选 `--run --joint-intrinsics` 在同一 60 秒内提供更多姿态提示，并从原始加速度列分步拟合两组三轴矩阵。它没有在用户休息期间执行，也尚未向板子导入新参数。

先用只读探测检查连接，下面命令均在本工作区执行。Python 环境已验证具有 NumPy 和 SciPy：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --probe
```

能够操作主板时，再运行引导采集：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --run
```

程序先保存设备上已有的冻结记录，然后开始 30 秒启动静置。记录阶段前 3 秒继续保持，随后约每 4 秒提示换一次姿态，共 13 次。每次用约 1.5 秒缓慢转动 45–90°，其余约 2.5 秒放稳；姿态覆盖正、反、侧和斜向，避免只绕竖直方向转动。最后一声完成提示前保持不动。整个记录 60 秒，完成后保持设备供电和热点连接，等待导出。

输出文件夹自动创建在 `outputs/controller_navigation_20261020/gyro_matrix_capture_<时间>/`，包括前后状态、提示实际时刻、原始 CSV 和候选拟合结果。物理静置是操作协议，安静的 IMU 数据本身不能证明零速度。现有固件当前 ±250°/s、±2 g，缓慢转动用于避免超限截断。

若导出期间网络中断，恢复后可用 `--export-only` 取回已有冻结记录；该模式不会重新启动采集：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --export-only
```

已有 CSV 也可以单独拟合：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/fit_gyro_calibration.py --input <记录.csv> --output <候选.json>
```

拟合要求至少 12 个静置姿态、10 次有足够激励的转动；单姿态、只绕重力方向转动、缺帧或方向覆盖不足的数据会被拒绝。`numeric_fit_quality_passed` 只表示数值拟合与同次采集中的留出转动检查，不能作为本机物理系数或 30 秒导航精度证明。以后应用矩阵前，还需独立记录的验证和持续运动验收。

2026-10-21 新增只读时基检查 `tools/check_imu_timebase.py --seconds 90 --output <时基诊断.json>`。它只调用 HTTP GET，以样本计数对 ESP32 时间拟合相对采样率，不要求静置，也不更改设备。ESP32 晶振并非经校准的时间基准，FIFO/处理延迟仍影响拟合；结果不直接测量陀螺比例因子或两路相位。

矩阵拟合新增 `--time-scale <实际时间/CSV时间>`，默认为 1，保留原行为。只有测得**同次标定**的时间比例后才传入；不要把另一轮诊断系数直接当成长期参数。JSON 的 `fitted_dt_scale_from_csv` 记录使用的比例，外部静置区间文件仍按原 CSV 秒数解释，拟合结果同时保存两种时间单位。

时间与矩阵必须配套：如果只将运行时的时间比例从 `s_fit` 改成 `s_runtime`，保持其他传感器模型不变，为保持已标定的转角应使用 `M_runtime = M_fit × s_fit / s_runtime`。这不是自动温补，也不能处理时钟变化同时引起的传感器比例变化。本工具只提供明确的离线时间约定，不自动更新 NVS 或运行参数。

0.4.4 的 `time_s/dt_us` 已按任务冻结比例换算到 ESP32 相对时间。直接使用默认 `--time-scale 1`，不要再次乘 `record_timebase_scale`；原始时间保留在最后两列。60 秒记录不再固定为 48000 帧，引导工具改为核对结束状态、时长、实际导出行数和最后时间。

当前已验证模拟参数恢复、退化数据拒绝、真实固件只读探测和旧冻结 CSV 导出。完整引导动作采集尚待实际执行；没有新的陀螺矩阵写入 NVS。固件已升级为 0.4.5，六面参数保持一致，完成被动时基验证，尚未进行该版本正常记录/实物运动验收。结果见 [时基修正上板验证](../../outputs/controller_navigation_20261020/bench_044_timebase/时基修正上板验证_20261021.md)。

0.4.5 在 37 列之后增加原始陀螺三轴列。完整模型拟合读取原始六轴；如果当前完整模型已启用，陀螺专用拟合读取的是该标定坐标系的数据，其矩阵属于增量修正，不应直接当成原始陀螺矩阵导入。完整模型使用对应元数据与专用上传工具。
