# 地球项一致的离线标定研究工具

这是电脑端的离线候选工具，用于比较现有矩阵标定与显式包含地球项的标定。它不采集、不发设备命令、不生成 `runtime_model`，输出不能由现有上传工具安装。当前主板为 0.4.8；时基及零偏求和修正没有启用地球补偿，完全纯惯性连续运动 30 秒 ≤10 cm 尚未验收。

原因与数值证据见 [矩阵与地球项一致性验证](../../outputs/controller_navigation_20261020/advanced_algorithm_study/地球项一致的矩阵与零偏联合拟合_20261021.md)。仅在后续已有真实多姿态数据时运行，当前没有启动新的实物采集。

## 输入与运行

输入使用 0.4.5 风格 CSV 中的原始加速度、原始陀螺，以及 `time_s/dt_us/raw_time_s/raw_dt_us`。程序检查记录冻结的时基比例和累加时间，直接使用已换算的 `time_s`，不再次乘比例。

必须提供操作协议确认的静置区间 JSON：`[[开始秒,结束秒],...]`，使用 CSV 已校正秒数。至少 18 个稳定、方向充分覆盖三维的姿态；每段至少 0.9 秒。运动中安静的窗口不能自行标为静置。现有 19 姿态引导计划可提供这类输入，但本工具不会调用它。

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/fit_earth_aware_intrinsics.py --input <原始记录.csv> --intervals <静置区间.json> --output <研究候选.json>
```

输入文件与输出路径必须不同；缺少原始陀螺、重复/缺失时间、时基不一致或区间重叠会拒绝。标准 NumPy/SciPy 环境即可运行，不依赖桌面 VQF、PyTorch 或在线服务。

## 输出的含义

先以重力模长求加速度计上三角矩阵 `Ma` 和偏置 `ba`，然后在同一标定坐标系联合估计陀螺矩阵 `Mg` 与固定原始传感器偏置。任务前多姿态陀螺均值用于约束地球旋转的模长和跨姿态运输关系；不输入纬度、北向或真实姿态。

- `accelerometer`：由原始加速度拟合的模长模型。
- `gyroscope`：矩阵、固定原始偏置、留出姿态误差及条件性不确定度。
- `transported_earth_reference`：将训练姿态的地球观测变换到共同惯性坐标后融合，再换算到标定最后一帧的机体系，包含完整转动历史。
- 顶层 `earth_reference_status` 始终保持 `uncertain`：加速度模型误差、相关数据与参考向量协方差尚未完成验证。

`numeric_fit_quality_passed` 只表示当前条件性拟合和留出检查通过，不表示参数已物理标定，也不代表达到位置精度。陀螺留出检查仍以这次加速度模型为条件，不是独立的完整 IMU 运动验证。

还需核对陀螺加速度敏感性 `Gf`。在某些无平移、未知纬度的标定中，它可以等效为另一组相同模长的地球向量，即使内部拟合通过也不唯一证明地理参考。已完成 [反例与运动检验](../../outputs/controller_navigation_20261020/advanced_algorithm_study/温漂与加速度敏感性运动验证_20261021.md)；本板 G 系数尚未取得，地球参考与传感器模型需联合核对。

这里的 `raw_sensor_bias_rps` 是尝试分离地球项后的传感器偏置，含义不同于当前固件的“新鲜静置陀螺均值”。不能将它直接替换当前启动均值；需要配套、坐标一致的地球传播与初始化。最后机体系参考在未记录运动或重启后失效。

## 当前验证范围

已完成理想矩阵/偏置恢复、64 条加入示例噪声的运动通路、16 条多姿态参考融合通路，以及坏数据与留出污染拒绝。较小噪声的转动搬运算例仍约 10.6 cm，较大噪声的连续摆动约 22.3 cm；它们均为合成算例，不能作为本板运动成绩。

真实 40 列结构的 CLI 检查确认读取原始列、保留冻结时基，并确认上传器在读取设备状态之前拒绝该研究报告。程序与结果见 [接口验证](../../outputs/controller_navigation_20261020/advanced_algorithm_study/earth_consistent_cli_verification.json)。

现有矩阵工具及上传流程见 [IMU_INTRINSICS.md](IMU_INTRINSICS.md)。这些研究结果未修改现有 NVS 或主控导航算法。

## 实验性完整联合拟合

新增工具同时优化 Ma、Mg 与固定原始偏置，共 21 参数。它沿用原始 CSV / 冻结时基 / 操作者静置协议，额外检查留出地球一致性和速度闭合；不会触发设备采集，不输出可安装模型。

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/fit_joint_imu_intrinsics.py --input <原始记录.csv> --intervals <静置区间.json> --output <联合研究候选.json>
```

默认联合使用重力模长、重力端点、地球运输及模长约束，不把转动期间的速度强制为零。可选 `--use-velocity-closure` 才把两次任务前真正停稳之间的速度闭合加入拟合；该项在固定种子连续摆动对照中多数变差，保留作消融，不建议作为默认方案。

两种模式都核对独立留出段：原有方向/模长门槛不放宽，重力/地球归一化 RMS <4，速度闭合最大值 <0.003 m/s 且归一化 RMS <4。以上只是工程筛选，不保证参数或导航精度，`earth_reference_status` 仍为 `uncertain`。

已完成 18 组数据、54 次拟合和 104 条合成导航诊断，包含自由平移采集与拒绝模型；较高相关噪声下仍全部拒绝。40 列 CSV、原始列、错误时基、源文件保护及上传拒绝检查已完成，详见 [任务前联合标定研究](../../outputs/controller_navigation_20261020/advanced_algorithm_study/任务前速度闭合联合标定验证_20261021.md)。仅运行离线合成文件，没有开始本板新的标定或运动记录。
