# IMU 全模型离线标定

现有六面标定包含三轴零偏与独立比例。新增工具进一步估计轴间误差，并把加速度计与陀螺统一到同一标定坐标系。只生成候选 JSON；0.4.5 起支持可选的完整矩阵计算及 NVS 存储，当前 0.4.8 保持该功能关闭、使用已保存的六面参数。本板新完整矩阵尚未采集或导入。纯惯性连续运动 30 秒、误差 ≤10 cm 尚未验收。

已经完成独立合成标定、独立运动与接口检查，见 [验证报告](../../outputs/controller_navigation_20261020/advanced_algorithm_study/全模型惯性标定验证_20261021.md)。这些检查没有提供本板新的物理参数。

## 引导采集

操作者能够按提示摆放主板时，从工作区根目录运行：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --run --joint-intrinsics
```

先保存设备已有冻结记录，再进行启动静置校准。60 秒采集前 3 秒保持，之后每 3 秒提示换一个方向，共 18 次；每次约 1 秒平稳转动 45–90°，随后放稳到下一声。方向应覆盖正、反、侧、斜面，避免所有姿态集中在同一侧。当前 ±250°/s、±2 g，超限或缺帧会使该轮失效。每声提示都要配合实物操作，程序不会自行证明主板已静止。

目标 19 个静态方向；至少 18 个有效方向、足够转动激励和良好条件数才输出候选。采完保持供电直至 CSV 导出结束；工具生成 `imu_intrinsics_candidate.json`，不会写入 NVS。`--run` 不加新选项时仍为原陀螺专用流程。

本轮研究期间没有启动这个采集命令。

另有 [可选 19 姿态动作提示](CALIBRATION_SEQUENCE.md)，可以先完全离线预览：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_gyro_calibration.py --preview-sequence firmware/controller/tools/calibration_sequence_19.json
```

操作者以后在场时可用 `--run --joint-intrinsics --sequence-json firmware/controller/tools/calibration_sequence_19.json` 采集。IMU 本体轴到机械外观的映射尚未核对，计划角度不作为拟合真值；默认原提示不变。本轮只运行了预览与离线拒绝检查，没有执行实物动作。

[动作设计及 ALAC 作者代码验证](../../outputs/controller_navigation_20261020/advanced_algorithm_study/标定动作设计与ALAC验证_20261021.md) 已完成 24 次有限角度合成拟合及严格配对统计。该 benchmark 使用离线 Earth-aware 原型，导航任务另提供准确地球向量且无新增测量噪声；其数值不能直接转作本采集 CLI 或实机精度。ALAC 在准确姿态参考下有效，本次直接使用原始陀螺或桌面 6D VQF 参考均未取得收益，未替换现有拟合器。

## 已有文件拟合

输入必须包含 `time_s`、`raw_ax_mps2/raw_ay_mps2/raw_az_mps2` 和 `gx_rps/gy_rps/gz_rps`。0.4.3 / 0.4.4 / 0.4.5–0.4.7 按列名读取。0.4.5 起优先使用新增原始陀螺列，避免用已经校正的数据再次拟合原始模型：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/fit_imu_intrinsics.py --input <记录.csv> --output <候选.json>
```

可传入 `--intervals <区间.json>`，内容为操作者协议中的静置区间 `[[开始秒,结束秒],...]`，按原 CSV 的秒数解释。未传入时只在该静置/换向协议内寻找候选区间；不能拿普通运动中“安静”的窗口冒充静止。NaN、明显时间缺口、方向退化或区间重叠会拒绝。

0.4.4 的 `time_s/dt_us` 已换算到任务冻结的 ESP32 相对时间，保持默认 `--time-scale 1`。旧文件只有取得同次有效时基测量时才另设比例；不要将当前比例随意套到历史记录，也不要把新 CSV 再乘一次比例。`--gravity` 默认 9.80665 m/s²，公共比例依赖所选重力。

## 参数含义

工具先以重力模长拟合加速度计，再用校正后的重力方向拟合陀螺：

```text
canonical_accel = Ma @ (raw_accel - raw_accel_bias)
canonical_gyro  = Mg @ (raw_gyro - fresh_raw_gyro_bias)
```

加速度矩阵为正对角上三角，固定重力模长无法识别的公共旋转自由度；陀螺矩阵映射到相同标定坐标系。机器人的机械安装变换、绝对航向及重力的绝对计量没有由这一步识别。陀螺零偏仍需每次任务前在物理静置时更新。

这里的任务前陀螺均值仍包含当前姿态下的地球自转投影，`fit_imu_intrinsics.py` 和 0.4.5 没有把它与传感器偏置独立求解。矩阵拟合通过也不代表这个运动误差项已消除。后续地球补偿需要一致坐标系内的可靠参考，不能直接在该均值上再减一次地球旋转；离线原型与适用边界见 [地球自转研究](../../outputs/controller_navigation_20261020/advanced_algorithm_study/地球自转与初始化耦合验证_20261021.md)。

另有 [地球项一致的离线实验工具](EARTH_CALIBRATION.md)，联合拟合矩阵与固定原始偏置，并融合多姿态参考。它不输出 `runtime_model`，不能用下述上传流程安装；其固定传感器偏置也不能直接替换当前包含地球项的新鲜启动均值。

不能对已做六面修正的数据再次应用上述原始加速度模型。也不能将另一坐标约定、另一时间尺度的矩阵直接混用；关联 ArduPilot 对称矩阵与 `sample+offset` 的符号约定不同。

`numeric_fit_quality_passed` 仅表示本次模长/重力端点拟合与留出检查通过。它没有证明动态温漂、噪声、轴向真值或 30 秒导航误差。实际导入前仍需独立采集的验证和运动验收；工具默认只进行校验；需要按下述方式显式写入。

## 参数校验与写入

引导采集会将完整结束状态与原始 CSV 一起保存，并在候选通过时生成 `runtime_model`。离线使用已有文件时，可附加 `--metadata <after_recording.json>`。设备身份、完整记录的帧数/末尾时间、CSV 累加间隔及时间比例必须一致，且必须使用已经校正的 ESP32 相对时间。缺少元数据仍可输出离线拟合结果，但不会生成可导入对象。

默认只校验模型，不写参数：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/upload_imu_intrinsics.py --input <候选.json>
```

完成独立数据核对后，显式增加 `--apply` 可写入并启用；`--clear` 只清除可选完整模型，恢复使用原有六面参数。这两种操作都会清空当前 RAM 记录及启动对准，下一轮重新人工固定静置校正。记录/校正/导出期间拒绝变更；上传工具会等待实际 NVS 完成，并读取系数核对，不把 HTTP 接收当作写入完成。它不会开始采集、移动舵机或重启设备。

API 为 `POST /api/nav/intrinsics`，动作 validate / install / clear。状态 `navigation.intrinsics` 反映 active / saved / last_error / update_seq；`source_device_id` 绑定本板身份。普通拟合的 numeric_pass 仍不是运动精度证明。

0.4.5 板上已验证已保存六面参数的等价矩阵写入、重启加载、清除及再次重启，最终完整模型关闭。非对角示例矩阵只用于运算自检与不写入校验。详见 [运行支持验证](../../outputs/controller_navigation_20261020/bench_045_intrinsics/全模型运行支持验证_20261021.md)。

## 复现数值检查

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 tmp/controller-nav-20261020/verify_joint_intrinsics.py
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 tmp/controller-nav-20261020/verify_joint_tool_io.py
```

第一项生成合成标定和独立运动，检查已知矩阵恢复、公共旋转自由度以及退化/损坏数据拒绝。第二项使用实际 40 列列名验证原始列、命令行和采集提示计划。均不向设备发命令；它们不是实物精度测试。
