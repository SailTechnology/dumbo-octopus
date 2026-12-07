# 光学方向观测与 IMU 融合接口

本文对应 `fusion_observations.py`、`fusion_config.example.json`。适配器把**每只眼、每个已关联信标的标定方向**交给惯性估计器；不再要求单眼先算出 XYZ。旧名义双灯 XYZ、雷达平滑位置和同一组方向不能同时作为独立观测输入。

实际硬件尚需实测方向模型、眼与 IMU 外参、灯的位置和起始状态。随附 JSON 是 `unconfigured` 模板，未知几何明确为 `null`。运行离线演示使用另一份 `synthetic` 配置，其坐标是人为构造的测试夹具，**不是当前 PCB 或支架的测量结果**。现有板反馈阻容换档后，应记录新的硬件签名并重新核验方向响应。

## 实时入口与完整流程

双击 `start_fusion.cmd`，打开 `http://127.0.0.1:8766/fusion`。该端口可与原8765测试页共存；实际采集能力要以界面丢样/溢出计数与原始记录为准。`start.cmd` 优先使用本机附带NumPy的Python；其他环境按 `requirements-fusion.txt` 安装。完整融合已在Python 3.12.14、NumPy 2.3.5验证；基础光学页面仍只需标准库。

1. 页面只读连接设备，显示完整IMU流速率、时基、丢样和光学质量。未标定时允许记录原始数据，融合XYZ保持空白。
2. 按 [CALIBRATION.md](CALIBRATION.md) 采集独立方向参考并使用 `fusion_calibrate.py`；量尺/夹具确定当前安装对应的外参、灯位和初态。部分方向标定结果不能冒充全部几何已知。
3. 载入 `provenance: measured` 且完整的配置。若要比较算法，先点“开始录制”，再置于已知初态，确认并启动融合。录制由“停止并保存”结束，没有自动倒计时。
4. 初始化使用收到的首个完整IMU样本的实际时间和epoch，保留配置的空间位置、速度、姿态、零偏及协方差，并在记录中写入 `filter_initialize`。不会沿用配置示例的旧时间。
5. 丢光只进入IMU预测；缺IMU样本、断流、重启或时基变化则停止融合，必须再次置于已知初态并明确启动。没有自动零速或自动填造样本。
6. 保存记录后，按 [REPLAY.md](REPLAY.md) 运行 `fusion_replay.py`，同一份数据比较纯IMU、指定单灯和全部方向。独立真值仅用于事后评分。

高频流固件只增加读取接口和缓存；本机融合结果尚未回写主板控制环，也不自动控制灯或舵机。首版对光学窗口内运动采用保守噪声及非重叠窗口策略，并处理延迟更新；没有宣称实现窗口内精确去畸变、全局姿态自动消歧或实物精度验收。

## 固定起始位姿与IMU相对姿态模式

在地面站“安装与场地”中选择“固定起始姿态＋IMU相对姿态”，填写起始位置、深度对应的Z、机头朝向、速度和陀螺零偏；保存工程并重新应用配置。每次启动仍须把实物放回对应初态。设置与原始记录、导出的正式配置一起保存，不会自动启动实物。

`fusion.attitude_mode="imu_relative"` 用已知初始四元数和原始陀螺传播姿态。光学更新仅校正位置、速度、加计零偏，不修改姿态或陀螺零偏。实现将Kalman增益对应的姿态／陀螺零偏行置零，同时保留完整观测雅可比、协方差和交叉项，并按Joseph式更新；姿态不确定度会继续影响位置与创新检验。没有把同一IMU计算出的航向当独立观测再融合，也没有把姿态误差设为零。

初始陀螺零偏采用配置值；界面中的0表示先验值，不代表已完成实测标定。此模式不依赖光学继续估计陀螺零偏，适合接受短时航向漂移的试验。它不等价于持续绝对航向或磁力计。`attitude_mode="joint"` 保留原光学／IMU联合姿态估计；旧配置缺省仍按`joint`解释，新地面站工程与待填写模板默认选`imu_relative`。

同一页可设置以下门限，地面站生成配置时应用到所有启用眼：

| 界面字段 | 配置字段 | 初始调试值 |
|---|---|---|
| 调制总幅度下限 / mV | `optical.eyes.*.gates.minimum_amplitude_v`，保存时除以1000 | 0.4 mV |
| 最小信噪比 | `optical.eyes.*.gates.minimum_amplitude_snr` | 6 |
| 最大方向偏差 / ° | `fusion.max_bearing_residual_rad`，保存时转换弧度 | 20° |

幅度针对该灯ID解调后的四路幅值总和，不是原始ADC直流亮度。该门限不能绕过解调器原有的检出下限。超出方向上限、信号弱或信噪比不足时，该观测不参与更新；其他眼／灯仍可使用，全部拒绝时继续IMU预测。原先按协方差归一化的创新检验仍保留。180°表示不加额外方向角上限，不能用它绕过统计检验。角度门限在观测窗口中心的历史状态上计算，支持延迟回放。

这些是可调的起始参数，不是水下验收值。反射不保证比直达弱，稳定的纯镜像也可能通过门限；不能把门限当成直达光鉴别器。水—灌封胶界面折射则属于正常方向标定模型，不应统称为应拒绝的反射光。改变门限应分别统计误接纳、误拒绝与无观测时长。

## 尚未标定时的手动联合录制

打开 `http://127.0.0.1:8765/` 首页，固定光学眼、移动主板和双灯及IMU，点击“开始录制”。灯光命令确认后显示累计录制时长。亮度可在0～255之间实时调整；点击“停止并保存”结束。该入口保存同次完整六轴IMU和逐通道光学记录，并保留首页名义模型趋势；不会加载虚构外参或自动启动正式ESKF。

联合记录在灯光检查前启动，持续写磁盘，手动停止并恢复灯效后关闭。若其他记录或滤波已运行，入口拒绝抢占。记录所有权绑定本轮绝对文件路径，结束只关闭本次文件。灯光续期和调光使用匹配的命令ID并保持相位；停止恢复继续核对设备和命令所有权。0.6.7主板保留设备端失联租约，不以该租约限制正常录制总时长。

原始光学帧与持续LED状态读取复用当前 Monitor，不新增持续占用主板连接的采集循环；前后诊断、启动与恢复仍有直接短连接确认。重启、缓存丢帧、通道时序断裂或联合记录被停止/替换时保留部分数据并报告失败。光学 `boot_id` 与全板 `board_boot_id` 保留各自含义，不混用。

测试目录 `outputs/optical_eye_trials/<本轮>/summary.json` 的 `joint_record` 关联 `outputs/optical_imu_trials/<本轮>/joint.jsonl` 的真实路径和 SHA-256。联合记录可按下面的回放工具进行质量检查；缺实测标定和独立初态时仅作原始数据质量报告。独立手持CLI不自动触发联合记录。

## 可直接运行的离线入口

在本目录下使用项目 Python（下例 PowerShell）：

```powershell
$py = 'C:/Users/Sail/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'
& $py -m unittest test_fusion_observations -v
& $py fusion_observations.py --validate fusion_config.example.json
& $py fusion_observations.py --demo moving_beacons
& $py fusion_observations.py --demo moving_eyes
```

两个 `--demo` 都输出合成配置与一个多眼观测批次：第一只眼的两个 ID 可用，第二只眼饱和，最终仍有两个可用方向。它验证数据接口和退化处理，**不宣称验证了真实定位精度或完整的运动轨迹**。`--validate` 的 `valid:true` 只表示配置结构正确；同时返回 `formal_ready:false`，意味着模板不能当正式标定配置启动。

创建另一种安装方式的待填写模板：

```powershell
& $py fusion_observations.py --example moving_eyes --output fusion_config.moving_eyes.json
& $py fusion_observations.py --example moving_beacons --output fusion_config.moving_beacons.json
```

这些命令拒绝覆盖现有文件。修改正在使用的配置前先留副本。当前只装一只眼时，删除 `fusion.eyes` 和 `optical.eyes` 中同一只未安装眼的项；不要给未安装的眼填虚假的外参。

## 两种安装方式

坐标约定：`q_A_B_wxyz` 将 B 系向量旋转到 A 系，四元数顺序 w,x,y,z。所有位置和杆臂用米，时间用秒，角度噪声用弧度。眼坐标原点为孔径光心，+x 向右、+y 向上、+z 朝向入射光源。机体 B 系必须与惯性输入约定的轴一致。

| `fusion.mode` | 跟着 IMU 移动的部分 | 每眼外参 | 每个信标位置 |
|---|---|---|---|
| `moving_eyes` | 双眼及 IMU | `p_body_m`、`q_body_eye_wxyz` | 固定世界地图 `position_world_m` |
| `moving_beacons` | 灯板及 IMU | 固定眼架 `p_world_m`、`q_world_eye_wxyz` | 灯中心在 IMU 系的 `position_body_m` |

前者用于机器人自身导航；后者对应目前“固定眼、移动带 IMU 的灯板”台架。两者的光学方程不同，不能只改图上的标签。固定眼架的世界坐标和重力方向也必须对齐。两灯只有间距，没有各灯相对于 IMU 的三维位置，不能算完成外参。

`fusion.noise` 的字段为 `accel_noise_density`、`gyro_noise_density`、`accel_bias_rw`、`gyro_bias_rw`。模板数值是软件调试初值，不是已测出的 ICM 噪声标定。应按实际量纲、采样、温度和静态数据进行估计。`initial_state` 必须显式包含：

```text
time_s, epoch, p_m[3], v_mps[3], q_wxyz[4], bg_rps[3], ba_mps2[3],
covariance_std[15], source
```

标准差顺序为位置、速度、小角度姿态误差、陀螺零偏、加速度零偏，每组 3 个；不得用零标准差表示“绝对知道”。`source` 记录初值来源，例如量尺测定/标定夹具/姿态求解。不能仅靠一帧单灯方向自行填出精确深度和航向。重启后的 epoch 与时间起点改变，旧初始化时间不可直接复用。

## 方向标定模型

`direction_model.kind` 有两种可执行选项：

1. `nominal_air`：使用现有孔径薄孔空气模型。仍进行中心死区、低灵敏度和边缘检查；即使能得到方向，输出也只设 `candidate_valid:true`、`valid:false`、`calibrated:false`。它不能绕过物理标定进入正式融合。
2. `affine_tangent`：在独立验证过的局部范围内，将四象限比例映射为方向：

```text
tan_x = a00*u + a01*v + a02
tan_y = a10*u + a11*v + a12
direction_eye = normalize([tan_x, tan_y, 1])
```

这是一个可拟合、可运行的首版标定模型。它并不保证适合整个大视角，也不会自动校正树脂折射、斜射遮挡或远近距离变化。在独立点误差不合格时应缩小验证域或换用更充分的标定模型，不能把门限放大后当作完成标定。

`affine_tangent` 必须包含以下信息：

- 唯一 `calibration_id`、`gain_generation` 和实际硬件 `gain_signature`。
- `coefficients` 的 2×3 系数；不能奇异。
- `validation`：独立留出集、不同的拟合/验证数据集 ID、至少 5 个验证点、RMS 与最大角度误差、事先指定的验收门限，以及覆盖二维方向的 `coverage_uv_polygon`。
- `valid_domain`：按顺序排列的凸 `uv_polygon`、`dead_zone_center_uv`、`dead_zone_radius_uv`、`max_incidence_deg`。只有在该范围内的观测才能进入融合。

可用 `fit_affine_direction(training, holdout, ...)` 完成拟合和验收。训练至少 6 点且必须覆盖二维方向，留出至少 5 点。每点格式如下，`direction_eye` 必须来自独立角度/位置参照：

```json
{
  "sample_id": "heldout_angle_07",
  "u": -0.21,
  "v": 0.11,
  "direction_eye": [0.15617376, -0.07808688, 0.98463727]
}
```

JSON 输入文件把点数组放入 `training`、`holdout`，并填写 `calibration_id`、`fit_dataset_id`、`validation_dataset_id`、`gain_signature`。可选参数包括 `gain_generation`、`dead_zone_radius_uv`、`max_incidence_deg`、`accepted_rms_error_deg`、`accepted_max_error_deg`。命令：

```powershell
& $py fusion_observations.py --fit direction_calibration_input.json --output eye0_gain0_direction_model.json
```

输出模型替换相应眼的 `direction_model`。拟合工具检查训练几何、训练/留出样本 ID 不重复、留出点位于训练凸包内以及留出误差；输出有效域限制在独立留出点覆盖的凸包内。软件不能证明人工填入的参考方向真的是实测或独立数据。不要把同一个光学模型生成的“真值”当物理标定。只有独立测量确认不存在中心平台时，才可把 `dead_zone_radius_uv` 设为 0，显式关闭死区排除。

标定数据还应覆盖计划使用的环境亮度、距离、斜射角和阻容档位。单一平面上的角度验证不能替代不同距离下的近场验证。完成实际装配/介质变化后，原模型应重新验收。

## ID、解调与每眼质量门控

`optical.decoder.source`：

- `board_led_profile`：使用主板已确认的 LED profile。模板声明 8/13 Hz，用来核对 ID 频率；现场 profile 不符时拒绝关联，不猜测信标身份。
- `configured_beacons`：显式指定外部/扩展信标的 `frequencies_hz`、`window_s` 和 `update_interval_ms`。ID 是频率数组的**一基索引**。可配置 1、2、3 或更多个已分离频点；这不是已经完成硬件带宽和误码验证的承诺。

每眼 `id_mapping` 把解调索引映射到 `fusion.beacons` 的明确 ID，例如 `{"1":"beacon1","2":"beacon2"}`。未知 ID、重复 ID、频率不符都不能按出现顺序猜测身份。不同眼看到不同已知 ID 可以分别提供约束。

适配器保留/检查：整窗削顶、原始帧连续性（由 decoder 报告）、ID 存在、显式遮挡标记、拟合残差、调制幅度、幅度/不确定度、u/v 噪声、四象限映射一致性、边缘信号比例、方向标定域、中心死区、斜射角、局部方向灵敏度以及增益切换状态。

`not_detected` 只表示本 ID 未检出；程序不声称能仅凭这个结果区分遮挡、灯熄灭、超范围和低信噪比。只有外部明确提供 `occluded:true` 才标记 `occluded`。一眼饱和只排除那只眼；一灯消失只排除该灯，另一眼/灯仍能更新。

方向标量 `sigma_rad` 综合 u/v 标准差传播、留出角度 RMS、噪声下限和窗内运动误差下限。u/v 来源于同一组象限幅度，本实现用未知相关性的保守上界，未把两者假设成独立。标定残差和门限也应在真实环境验证；不能把软件的估计协方差当作实测精度。

## 增益档位与时间

现板是手工固定阻容：`gain.mode="fixed_hardware"`、明确的 `generation=0` 及阻容签名，代表**该次记录中硬件不变**。这不是新增了软件可调增益。换阻容后要换签名/代次并重新验收标定，不能继续宣称旧模型有效。

未来可切换硬件使用 `gain.mode="reported"`，调用方必须传入实际 `gain_generation`；未提供时拒绝。按代次在可选 `direction_models` 中配置每档模型，如 `{"1":{完整模型}}`。整窗出现 `gain_mixed:true`、多代次、`range_settling:true` 或没有对应模型都会拒绝。仅给窗末端代次而不检查窗内切换不够，联合采集方必须携带完整区间信息。

`from_decoded` 读取 decoder 的 `window_start_us`、`window_end_us`、`measurement_time_us`，转换为同一主板时基秒。缺失时不使用电脑接收时间冒充观测时间。调用方提供统一 `epoch`，应把设备/启动/记录会话纳入其身份；IMU 必须用已经核对的传感器到主板时间映射。

```python
from fusion_observations import load_config, BearingAdapter

config = load_config("measured_fusion_config.json", require_calibrated=True)
adapter = BearingAdapter(config)
batch = adapter.from_decoded(decoded_eye0, "eye0", epoch=current_epoch)
# 先确认 batch 的时间属于当前会话，再交给核心 push_bearings。
# 另一只眼用自己的解调中心时间单独提交；不要人为复制第一只眼时间。
```

标准批次：

```text
time_s, window_start_s, window_end_s, epoch, eye_id,
observations: [{eye_id, beacon_id, direction_eye[3], sigma_rad,
               valid, saturated, calibrated, gain_generation, reason, ...}]
```

`merge_batches` 只允许同 epoch、同窗口且中心时间一致的多个眼批次。一般交错采样产生不同窗口，应分别提交。相关性门控必须按眼进行；同一眼相邻重叠窗不能当完全独立，第二只眼的独立方向也不能因第一只眼已提交就被误删。

0.75 秒解调窗口的中心时延应由估计器历史回溯和重传播处理。回溯**不能消除窗口内转动造成的混合方向**。配置的 `window_motion_sigma_rad` 只是保守误差下限，并未实现“陀螺仪自动把整个窗口旋转回来”。高速运动仍需更短的有效窗口或带运动模型的解调及其独立验证。

## 验证边界

当前适配器测试覆盖两种拓扑配置、正确方向输出、独立标定拟合/误差拒绝、单灯/单眼保留、饱和、未知/重复 ID、频率关联、增益跨档、时戳与 epoch、角度域和噪声门控。运行 `--require-calibrated` 可验证正式配置所需字段齐全且声明通过验收。它不执行硬件动作，不会自动给主板上灯、刷固件或改变阻容。

软件接口和合成验证不替代实际安装标定、完整高频六轴联合记录、正常室内灯光下的双灯检出率，以及有独立真值的融合位置/姿态误差验证。每次报告都应保留配置版本、硬件签名、时间映射、原始记录与测试条件。
