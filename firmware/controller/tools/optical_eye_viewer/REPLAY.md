# 联合记录回放与融合对照

`fusion_replay.py` 读取实时融合页下载的 `joint.jsonl`，不连接设备，也不控制灯或舵机。它使用与实时界面相同的 `inertial_fusion.py`，按照文件中实际到达和应用的顺序重放；延迟光学观测交给核心滤波器重放历史，不提前按测量时间排序。

## 录制顺序

1. 在实时页面停止融合，加载已实测的外参、方向标定和初态配置。
2. 开始联合记录。
3. 实物置于配置规定的已知初始位置与姿态，确认后启动融合。
4. 完成运动，停止记录并下载 `joint.jsonl`。

记录版本 2 写入 `filter_initialize`：含实际第一帧 IMU 的 `time_s`、`epoch`、`anchor_sequence` 和已经确认的空间初态。配置文件中的旧时间不能替代这个锚点。正在运行融合时不支持从中途开始记录，以免缺少协方差相关项和延迟观测历史。

## 运行

在本目录执行，Python 需要 NumPy；项目 `start.cmd` 使用的内置 Python 已包含该依赖。

```powershell
python fusion_replay.py 'D:\trial\joint.jsonl' --output 'D:\trial\replay_01' --beacon-id beacon1
```

输出目录应不存在或为空，防止覆盖上一次测试证据。单灯 ID 是配置中的 `beacon1` 等坐标标识，不是按亮度临时选出的灯；省略时选择配置中按名称排序的第一盏灯，并在报告中明确记载。

同一条记录同时输出四个对照：

| 文件 | 使用的观测 |
|---|---|
| `imu_only.csv` | 完整六轴 IMU，含重力、偏置与协方差传播 |
| `imu_single_beacon.csv` | 相同 IMU，加指定的一盏灯；允许多眼观察同一灯 |
| `imu_two_beacons.csv` | 相同 IMU，加指定的两盏灯；存在第三盏灯时仍与全灯对照分开 |
| `imu_all_bearings.csv` | 相同 IMU，加所有已通过标定与质量门控的方向 |

使用 `--eye-ids eye0` 可只比较一眼，使用 `--beacon-ids beacon1 beacon3` 可限定候选灯集合。单灯默认选该集合的第一盏，也可由 `--beacon-id` 指定；两灯组使用单灯选择加集合中另一盏。全灯组使用这个显式集合，而不是悄悄加入其他灯。选择项必须存在于标定配置，不推测未知坐标。少于两盏时，两灯对照标为 `missing`，不会复制单灯结果假装两灯。

CSV 保留来源类型、运行段、epoch、序号、事件行号、实际到达时间、测量时间、XYZ/速度/四元数、位置标准差、可见性模式和接受计数。光学更新行与 IMU 行分别标记，所以同一时刻可能有多行；这是顺序处理的记录，不能当成新增 IMU 样本。

`summary.json` 记录源文件 SHA256、配置哈希、实现源码哈希、每个 epoch 的频率/缺样统计、每个对照的接受和拒绝计数、延迟重放次数、段结束原因及输出文件哈希。若存在实时 `estimate` 事件、配置和观测集合也未改变，还逐次核对全部方向回放是否重现当时状态；此一致性核对不是外部定位精度测量。新的联合几何字段包含观测时差，异步双眼的联合雅可比秩不能当成同时三角化或完整历史可观测性证明。

## 质量摘要和拒绝条件

以下情况仅生成 `status: quality_only` 的质量摘要，不伪造轨迹：缺实测配置、缺实际初始化锚点、配置哈希不符、缺完整六轴/原始传感器时间字段、明显低频快照、缺时基就绪元数据或到达顺序损坏。旧的约 4.6 Hz 状态快照不能补成完整 IMU 积分流。

默认使用当时实际尝试应用的 `bearing_batch`，`eye_frame` 和 `optical_decode` 保留作原始质量统计，不把同一光学信息重复融合。未开始过正式融合的原始记录可以使用下一节的明确后标定路径；工具不会自行猜测初态。若只有 IMU 而没有可靠光学，CSV 会显示纯预测和增长的不确定性。

重启、epoch 更换、缺样、饱和或无效 IMU 都会结束当前段。之后即使又收到数据，也须有新的明确初始化事件才能继续，不自动沿用断线前的位置。每只眼和每盏灯的无效/饱和标志原样保留，某只眼失效不会自动丢掉另一只眼。

## 先采集、后标定的离线融合

采集时还没有方向标定也可以先保存完整联合记录。之后提供实测配置和**独立记录的已知初态锚点**，即可从 `optical_decode` 重新生成方向观测：

```powershell
python fusion_replay.py 'D:\trial\joint.jsonl' --output 'D:\trial\later_calibration_replay' --config 'D:\calibration\measured.json' --anchor 'D:\trial\independent_anchor.json' --eye-ids eye0 --beacon-ids beacon1 beacon2
```

`--config` 和 `--anchor` 必须同时给出。配置可以尚未填写 `initial_state`，该状态由锚点完整提供。锚点文件的结构如下；`null` 表示待填写，模板不能直接运行：

```json
{
  "schema_version": 1,
  "independent": true,
  "source": "夹具定位、尺测姿态或其他独立初态记录的编号",
  "confirmed_initial_pose": true,
  "source_recording_sha256": "该原始joint.jsonl的完整SHA256",
  "anchor_sequence": null,
  "initial_state": {
    "time_s": null,
    "epoch": null,
    "p_m": null,
    "v_mps": null,
    "q_wxyz": null,
    "bg_rps": null,
    "ba_mps2": null,
    "covariance_std": null
  }
}
```

锚点必须匹配该记录内唯一、有效且时基就绪的 IMU 序号、epoch 和精确时间。位置/速度/偏置均为三元素向量，四元数为 `w,x,y,z`，标准差为 15 元素。不能把“手没抖”“IMU安静”当作零初速度；必须独立确认或提供合理的初值和不确定度。后标定来源和初态来源是提供者的声明，软件不能证明实际测量的真实性。

这条路径只使用重新适配的 `optical_decode`；原来的 `bearing_batch`、实时估计和滤波启停事件均不重复使用。采集层的重启、缺样和时基事件仍有效；重启后不会沿用这一个离线锚点。光学 boot ID 必须与 IMU 元数据一致，窗口末端须已由收到的 IMU 时间覆盖。到达顺序保留，未来窗口暂存等待，不先排序成不存在的即时观测。

输出额外保存 `derived_config.json`、`derived_anchor.json`、`adapted_bearings.jsonl`，在摘要中留存原记录、后标定文件、锚点文件与派生结果的哈希，以及适配成功/拒绝计数。该路径不从 `--truth` 轨迹文件拿初态、速度或姿态。

## 独立真值评分

可加 `--truth 'D:\trial\truth.jsonl'`。真值只在四条滤波全部结束后读取，不参与初始化、校正或参数拟合。不能用滤波器自己的输出作为独立真值。

首行示例：

```json
{"type":"truth_header","data":{"independent":true,"frame":"configured_world","units":"m","source":"独立测量设备或标尺记录的名称与编号"}}
```

后续每行：

```json
{"type":"truth","data":{"epoch":"原始联合记录的同一epoch","time_s":123.45,"p_m":[0.1,0.2,0.3],"v_mps":[0.02,0,0],"q_wxyz":[1,0,0,0]}}
```

其中只有 `p_m` 必填。独立测得速度时才填 `v_mps`；没有速度真值则明确标为不可评分，不通过差分或 IMU 自身填造真值。沿/垂直视线分解还需独立姿态 `q_wxyz`，以正确处理眼或 LED 相对 IMU 的杆臂；缺少姿态时，该分解标为 `missing`。参考射线取选择集合的第一只眼和单灯对照的灯，所有算法使用同一参考。

必须先在外部把真值变换到配置的世界坐标系并完成时间对齐。工具不拟合尺度、旋转或时间平移来美化结果，仅在同一 epoch 中对间隔不超过 0.1 秒的真值插值。报告每轴和总位置误差、沿/垂直视线误差、速度误差、每轴名义 95% 区间的实测覆盖比例，以及每段前 30 秒误差。记录不足 30 秒时标为 `partial` 并保留实际时长，不冒充完成了 30 秒验收。密集相关样本的覆盖比例不是独立统计试验。

无需真值也可输出按传感器时间积分的有效光学校正占比、模式持续时间、应用时观测年龄、最长失光段和重新获得光学的时间。这里“失光”定义为曾获得光学校正后转为预测的估计状态，初次尚未见灯不计入遮挡恢复；记录结束仍未恢复的段标记为右截断，未出现该情形的指标标为 `missing`。

要评价重新见光后位置是否恢复到任务容差内，可声明例如 `--recovery-tolerance-m 0.05 --recovery-hold-s 0.2`。此例要求独立位置误差连续 0.2 秒处于 5 cm 内，报告从再次见光到满足稳定判据的时间；数值是测试判据，不是性能承诺。没有独立真值或没有声明误差阈值时，只报告重新见光，不猜测定位已恢复。

## 可运行的合成示例

```powershell
python fusion_replay.py --demo 'D:\trial\synthetic_replay_demo'
python -m unittest discover -s . -p test_fusion_replay.py -v
```

示例生成 100 Hz 完整格式 IMU、200 ms 延迟光学、多眼/单眼/饱和切换以及独立解析静止真值，然后输出四组对照。其 `raw_later_calibration/` 子目录还包含未配置时采集的联合记录、后来提供的标定与独立锚点，以及由原始解调数据重适配的对照结果。所有文件都标记 `synthetic`，这是软件接口和算法回归证据，不能代表当前硬件实测精度。回放任意合成文件还必须显式指定 `--allow-synthetic`；实时启动仍拒绝把合成外参当成实测配置。
