# 水下四象限＋IMU局部相对建图原型

**六灯已知、以池底为米制基准时，不跑本页的归一化建图。** 使用[固定灯图自由移动标定](pool_metric_selfcal.py)和[水池首测手册第 2.1 节](../../../../步态控制总控_20261115/展腕垂向闭环与水池首测_20261121.md)，保留双眼基线和同一 IMU 安装微倾，不要求水下已知位姿。

本工具不需要逐盏精确测量灯的世界坐标，也不需要已知米制灯间距。以首个接受的光学时刻为原点，以当时 IMU 朝向定义坐标轴，两个指定排序灯 ID 的重建距离归一化为 1。它输出局部相对地图候选，不把重投影残差当作物理位置精度。

目前是**固定粗略安装旋转、陀螺相对姿态辅助、局部仿射眼模型的离线原型**，不是全参数视觉惯性自标定。没有使用加速度积分估计位置，没有联合优化陀螺漂移、时间偏移、折射模型和眼—IMU外参；两眼光心按共点近似，所以近距离不能直接依赖其位置结果。眼模型细化有名义初值正则，不能把依赖先验的低残差当成数据已完全辨识。

## 采集

1. 固定灯的位置，给可同时看到的灯使用不同 ID。至少四个有效灯 ID；八灯的位置安排可以沿用，频点必须先通过有效采样率与谐波检查。
2. 两眼、孔径、遮光罩、滤片和防水介质必须与运行时一致。阻容或灌封改变后重新采集。先做遮光/四路增益检查，确认原始电压不削顶，不能用中心平台的 u=v=0 硬拟合方向。
3. 地面站连接主板，开始现有“光学/IMU联合记录”，保存完整 `joint.jsonl`；不需要启动融合或提供已知位置。旧版普通状态快照 CSV 缺少完整 IMU，不能代替。主控必须已有完整 IMU 读流支持。
4. **开始至少静止两秒**，用于陀螺常值零偏估计；安静信号不证明静止，操作者必须真的固定不动。
5. 建议记录 1～3 分钟：缓慢左右、前后、上下移动，改变横滚与俯仰，再改变朝向；中间多次停留一个完整解调窗以上。每次尽量同时看见三个或更多 ID，相邻区域保留共同 ID，末尾回到起点附近再停稳。纯原地转动、只沿一条直线、单轴转动和无共同视野的两组灯都可能失败。
6. 目前解调窗常为 0.75 s，不能快速乱晃。脚本拒绝窗口内相对中心超过 3° 的转动，但尚不能可靠检测窗内平移畸变，慢移/停留仍是必要的采集约束。素材数量不能补回没有视差、混叠、反射或饱和的信息。
7. 正常停止记录，保留 footer。文件来源、设备启动、IMU序号、时基、象限计数、增益/标定状态不能跨会话拼接。记录中不能重新遮光标定或更改灯频。

## 运行

本机可用运行环境 `H:\Runtimes\plane-capture-py312\python.exe`，已核对 NumPy 1.26.4 / SciPy 1.14.1。所有输出使用 H: 的新路径，不覆盖源数据。以下命令在本文件所在目录执行。

```powershell
$py='H:\Runtimes\plane-capture-py312\python.exe'
& $py -X utf8 relative_selfcal.py template --output 'H:\Projects\小飞象章鱼仿生\outputs\relative_selfcal_20261104\capture_config.json'
```

配置中需确认：实际 `frequencies_hz`；每眼 `hardware_eye_index`；粗略眼到 IMU 的旋转 `q_body_eye_wxyz`；粗略 2×3 `tangent_matrix`，即 `[tan_x,tan_y]=matrix@[u,v,1]`。后两项可取 CAD 安装方向和已有方向模型的候选初值，不需要逐灯坐标，但不能对未知安装方向默认单位四元数。模板保留 null，避免悄悄猜错符号或朝向。此版还不能从任意错误初值自动找到真实安装旋转。

```powershell
& $py -X utf8 relative_selfcal.py run 'H:\Projects\小飞象章鱼仿生\outputs\optical_imu_trials\某次记录\joint.jsonl' --config 'H:\Projects\小飞象章鱼仿生\outputs\relative_selfcal_20261104\capture_config.json' --output 'H:\Projects\小飞象章鱼仿生\outputs\relative_selfcal_20261104\real_run_01'
```

运行依次完成原始象限按真实时间戳解调、静止段陀螺零偏估计、高频相对姿态积分、非重叠光学窗口筛选、最多120个关键帧选取、已知相对姿态的 bearing-only SfM 初始化、带粗略眼模型先验的稳健最小二乘优化与整段时间留出检查。

输出 `prepared.json`、`relative_map.json`；失败时输出 `failure.json` 并返回非零。地图包含相对灯位、训练/留出轨迹、方向模型候选、正深度比例及角度残差。只有 `internal_checks_passed` 为真才通过内部一致性门槛；`formal_fusion_ready` 和 `independently_validated` 仍为 false。不会写 NVS、点灯、驱动舵机、改固件或覆盖正式配置。

训练段与留出段按两帧时间块分离。留出位姿仅从一部分已建灯估计，再预测没有参加该位姿求解的另一个灯；这比训练残差更有意义，但依然共用 IMU 和眼模型，不能替代独立真值验收。此原型输出误差是角度内部一致性，不是厘米误差。

```powershell
& $py -X utf8 relative_selfcal.py demo --output 'H:\Projects\小飞象章鱼仿生\outputs\relative_selfcal_20261104\new_demo.json'
$env:TEMP='H:\Temp\Codex\relative-selfcal'
$env:TMP=$env:TEMP
$env:PYTHONDONTWRITEBYTECODE='1'
& $py -X utf8 -m unittest test_relative_selfcal -v
```

## 研究依据

- Yang et al., *Online Self-Calibration for Visual-Inertial Navigation: Models, Analysis, and Degeneracy*: https://arxiv.org/abs/2201.09170 。说明全局位置/航向自由度和运动激励要求；其相机结论不能直接当成本四象限原型的可观测性证明。
- *An Online Self-calibrating Refractive Camera Model with Application to Underwater Odometry*: https://arxiv.org/abs/2310.16658 。说明水下介质应进入模型；本原型的局部仿射拟合不是该论文完整折射模型的实现。
- 项目已有 `fusion_calibrate.py` 及飞机捕获项目 `tools/calibrate_camera.py` 的来源追踪、不覆盖源文件、训练/留出理念已核对；相机棋盘格工具不能直接处理四象限数据。本功能属于现有方法的工程适配，不宣称方法创新。
