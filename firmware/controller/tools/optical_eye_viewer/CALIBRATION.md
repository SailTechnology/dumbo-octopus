# 光学方向标定：从采点到融合配置

已知六灯、不能在水下摆夹具时，优先使用[自由移动两趟的米制标定](../../../../步态控制总控_20261115/展腕垂向闭环与水池首测_20261121.md)；不用输入水下采样位置。以下逐点法用于有独立参考时的正式方向拟合与故障复核。自由移动算法生成的候选不能自动代替下述已验收配置。

`fusion_calibrate.py` 是离线工具，只读输入、写新文件，不控制灯、不操作实物、不升级固件。先完成抗饱和阻容选择，再按每只眼、每个固定增益和实际罩体版本标定。更换阻容、灌胶或改变孔径间距后，记录新 `gain_signature` 并重新验收。

**方向模型合格不等于完整融合已标定。** 当前 CLI 只拟合四象限比例 `u,v → 单位光线方向`，输出训练/独立留出残差、有效域及覆盖统计。未知眼外参、灯位、初态保持 `null`；这些字段仍缺失时不能正式启动惯性定位。详见 `FUSION.md` 的两种安装方式与字段约定。

## 一次最小但可复核的采点

1. 固定眼板、孔径和线缆。在孔径光心定义眼系：+x 右、+y 上、+z 指向光源。参考方向必须来自量尺、独立角度夹具或另一套已标定仪器，不能采用本程序显示的角度作为“真值”。目前无支架时可先制作有刻度的纸板平面并固定眼板；手持绕圈记录不能替代离散角度标定。
2. 保持目标测试的室内日光灯开启，确认所有四路全程不削顶。一次只使用一个已知 ID 的光源采方向模型；随后另外复验双灯身份与频率分离。记录灯 ID、频率、固定增益、罩体/介质、灯眼距离、环境照明、原始记录文件名。
3. 训练建议 **3×3 共 9 个位置**：投影角 `theta_x,theta_y` 各取 `-A、0、+A`。起步可选 A=10°；这是采样示例，不保证该装配能覆盖。若有明显中心平台，中心位置只作为诊断保留，不要勉强纳入仿射拟合；改为外圈 8 点加偏离中心的 2～4 点。左右/上下都必须有数据，单条水平扫线不够。
4. 每点先停稳至少一个完整解调窗，再取 **至少 5 个互不重叠完整窗**，排除削顶、无 ID、低信噪和运动窗；用这些窗的 `u,v` 中位数作为一个点，并保留窗间标准差与原始记录。每点的参考方向来自该点实际灯中心位置；不要用命令角度代替未校核的真实角度。0.75 s 窗时每点约需 5 s 以上；界面每 100 ms 刷新产生的重叠窗不算独立 5 次。
5. 完成训练后，**重新放置光源、另录一次独立留出记录**，建议在目标验证域的 8 个边界/轴向位置：`(±B,±B)、(0,±B)、(±B,0)`，B 可先取 8°。不要从训练同一停点时间段拆几帧作为留出。软件至少接受 6 个训练点、5 个留出点；9+8 是便于覆盖二维视场的最低建议，不代表全视场精度保证。
6. 预先指定验收门限，例如 RMS≤2°、最大≤5°仅作首轮工程门限。若不通过，应检查饱和、参考误差、中心平台、遮挡和非线性；不要为了通过结果而增大门限。最终可用域仅为**留出数据的 u/v 凸包内**，且还受中心死区、入射角及质量门控限制。B=8°的留出不能验证 10°或更大的运行范围。
7. 至少在预计最近/常用/最远距离重新检查中心附近及四角，并在日光灯开/关条件下复测。若方向响应随距离显著变化，单一仿射模型不适用整个距离范围，需要缩小使用范围或另做带距离变量的模型。扩大视角应扩采训练与独立留出，不能只改显示刻度或 `max_incidence_deg`。

平面位置法：设光源平面距孔径为 z，标记 `x=z*tan(theta_x)`、`y=z*tan(theta_y)`；例如 z=0.5 m、10°对应约 88 mm。实际记录使用量出的 `[x,y,z]`，参考光线就是其归一化结果。这两个角是 x-z、y-z **投影角**，并非一般欧拉 yaw/pitch；四角总入射角大于单轴的 A。参考位置误差换算为角度不确定度应一并记录，不能把手工量尺当成绝对真值。

## 输入与命令

在本目录运行，Python 只需要标准库：

```powershell
$py = 'C:/Users/Sail/.platformio/penv/Scripts/python.exe'
& $py fusion_calibrate.py template --eye-id eye0 --gain-generation 1 --gain-signature 'Rf=220k;Cf=4.7nF;post=1k+3.3uF;medium_air_v1' --output eye0_gain1_input.json
```

模板中的 `null` 必须填写；空模板不能生成合格结果。填写真实的独立参考来源与 `uncertainty_deg`（参考角度的标准差或更保守估计）、不同的训练/留出数据集 ID。参考不确定度超过预先规定的 RMS 门限会拒绝拟合；安装模型时也会把 `sigma_floor_rad` 提高到至少该参考不确定度，避免把低残差误作高精度。这个下限不是完整误差传播。`provenance` 为 `measured` 只是一项来源声明，工具无法替用户证明独立性和实测真实性。

每点至少包含下列字段。`source_position_eye_m` 可以替换为 `direction_eye:[x,y,z]`，或者 `angles_deg:[theta_x,theta_y]`，三种形式只能选一种。眼/增益可在顶层统一声明；若每点也提供，必须与顶层完全一致。

```json
{
  "sample_id": "holdout_01",
  "recording_id": "independent_holdout_run_20261023",
  "eye_id": "eye0",
  "gain_generation": 1,
  "gain_signature": "Rf=220k;Cf=4.7nF;post=1k+3.3uF;medium_air_v1",
  "u": -0.21,
  "v": 0.11,
  "source_position_eye_m": [0.07, -0.07, 0.5],
  "valid": true,
  "saturated": false
}
```

上面数字仅展示格式，不是当前眼板的标定点。`u,v` 取同一已关联灯 ID 的解调结果，不要用环境光直流比例替代。`recording_id` 相同的训练/留出文件会被拒绝；不同 ID 不保证物理独立，必须真的重新采集。

```powershell
& $py fusion_calibrate.py fit eye0_gain1_input.json --config fusion_config.example.json --output eye0_gain1_calibration.json
```

标定包包含 `direction_model`、输入文件 SHA256、来源、每点角误差、训练/留出 u/v 面积和角度范围。`--config` 可选；指定后将原配置原样保存在 `base_config`，并给出兼容/待完善原因。不会给未知几何编造数值，也不会覆盖原配置。即使拟合成功，`formal_fusion_ready:false` 也提醒这只是方向标定；包内 `installation` 会另行判断已提供配置是否齐全。

## 补齐刚体外参与起始状态

当前 **眼固定、LED 板+IMU移动**，选 `moving_beacons`：

| 必测项目 | 对应配置 | 怎么获得 |
|---|---|---|
| 各眼孔径光心在共同世界系的位置与朝向 | `fusion.eyes.*.p_world_m` / `q_world_eye_wxyz` | 固定夹具量尺/角度标定，记录世界系与重力方向；不能只填 PCB 中心 |
| 每个 LED 发光中心到 IMU 原点的三维杆臂 | `fusion.beacons.*.position_body_m` | 原理图不能提供机械坐标；核对 PCB/CAD 封装坐标、器件高度、IMU 轴方向，再实物检查。仅灯间距不够 |
| 起始 IMU 位置、速度和完整姿态 | `initial_state.p_m/v_mps/q_wxyz` | 用固定起始夹具量出位置，确认静止后才可置初速0；重力可辅助俯仰/横滚，不能单独给出绝对航向 |
| 陀螺/加计偏差与不确定度 | `bg_rps/ba_mps2/covariance_std` | 固定姿态静态高频六轴记录、既有传感器标定和独立姿态参照。勿把加计里的重力误当偏置；各标准差必须>0 |

以后 **眼+IMU移动、固定已知信标**，选 `moving_eyes`：每眼改测在 IMU 系的 `p_body_m/q_body_eye_wxyz`；每灯改测共同世界坐标 `position_world_m`。两种拓扑不能混用。未知的旋转和四元数不要默认填单位阵；只有真正对齐且实测误差可接受时才可这样填。

补齐几何并建立来源记录后，在配置副本中填写实测值、对应 `calibrated` 标记、整体 `calibration_id` 和 `provenance:"measured"`。方向模型仍可先保持名义值；对每只已安装眼安装其已验收标定包：

```powershell
& $py fusion_calibrate.py apply eye0_gain1_calibration.json --config measured_geometry_config.json --output measured_fusion_config.json
& $py fusion_observations.py --validate measured_fusion_config.json --require-calibrated
```

`apply` 拒绝向未配置模板安装、拒绝混入合成来源；它保持其他眼、眼外参、信标位置和初态不变。完成全部已安装眼的方向模型后再做正式校验。只装一只眼时，在两个 `eyes` 字典中一致删除未装眼，不能伪造第二只眼数据。

界面开始融合时会把明确确认的当前起始姿态锚定到首个有效实时 IMU 时刻；旧配置的时间/epoch不能代表本次开机。记录实际初始化事件用于回放。方向标定本身不校正 ADC/IMU 固定延迟、窗内运动、传感器噪声参数或近场非线性；这些仍要通过联合记录和独立运动真值验证。

## 无实物的流程演示

```powershell
& $py fusion_calibrate.py demo --output synthetic_direction_input.json
& $py fusion_calibrate.py fit synthetic_direction_input.json --output synthetic_direction_calibration.json
& $py -m unittest test_fusion_calibrate -v
```

演示输入、结果均保留 `synthetic`，不能通过正式 measured 配置校验。所有命令都拒绝覆盖已有输出，失败时不输出“合格”标定包。演示只证明拟合/门控/文件链可运行，不证明当前实物已标定或已经改善定位精度。
