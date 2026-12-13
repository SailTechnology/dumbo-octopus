# 统一控制 v1（固件 1.0.0-n8r8 / 地面站 1.0.0）

当前状态：离线源码、生产 C 故障注入、回环 HTTP、页面测试及目标编译。没有烧录，没有实机通信、舵机抖动或供电复位验收。

## 执行关系

地面站提交意图，主板 HTTP 层校验并入队。默认同步等候最多约60 ms，完成则直返200及completed回执，未完成则返回202和命令ID。control.async=true 可立即返回排队回执。独立执行任务取出类型化命令，调用统一执行层。PWM 周期任务在另一个核心计算往复/运动；不依赖 HTTP 往返或网页定时器。遥测 GET 与命令结果查询独立进行，地面站可以关闭后重新读取正在运行的任务。

借鉴 [ArduPilot 调度与线程](https://ardupilot.org/dev/docs/learning-ardupilot-threading.html) 和 [MAVLink 命令确认](https://mavlink.io/en/services/command.html) 的分层思路。本实现使用 HTTP/JSON；没有实现 MAVLink 线协议，也不声称已达到飞控实机可靠性。主板使用统一遥测轮询；地面站向浏览器提供本机SSE缓存流。

## 接口与状态

- `GET /api/control`：身份、启动会话、控制版本、当前模式、PWM/锁定状态、队列深度和最近执行回执。
- `POST /api/control`：`operation`、`arguments` 和 `control` 信封。
- `GET /api/control?command_id=<32位小写十六进制>`：查询该命令结果。

0.9.2-n8r8 追加 `motion.pool_frequency`：只在既有手动运动会话上叠加临时拍频，参数为 `session_id`、`parameter_revision`、`sample_ms`（本次启动的融合状态 esp_timer 毫秒）及 `frequency_hz`。与通用控制信封修订号分别校验；不覆盖配置、不写 NVS、不启动 PWM。能力由 `GET /api/motion` 的 `pool_frequency_available` 回读；`pool_frequency_active`、`pool_sample_ms` 和 `pool_target_hz` 校验实际受理的覆盖量。失去新样本满 1 s 或本轮达 60 s 即回到原手动拍频，结束或故障后不自动重新授权；普通运动仍是手动停止。后续 1.1.5-bench2-n8r8 试验构建增加深度计反馈的目标深度捕获和有界共同扑幅 PI-D 修正，`depth_hold_available` 由 `GET /api/motion` 的传感器与会话字段给出，修正限幅为 ±10 μs。深度增益默认全零，地面站首次启动 5 cm 双向校验时可使用临时 `Kp=50 μs/m、Ki=Kd=0`；这只是限幅下的辨向起点，水池确认符号前不能把它当作已校准定深参数。校验通过后再依次执行 40 s 定深、30 cm 上下移动和直线前进两档：1.0 Hz 与 1.5 Hz 各 20 s。详见[明日去腕版池试流程](../../docs/experiments/2026-12-14-pool-trial/README.md)。

信封必须包含 `device_id`、`boot_id`、`expected_revision`、`command_id`。示例仅说明协议，不自动发送：

```json
{
  "operation": "servo.enable",
  "arguments": {"servo": 0, "pulse_us": 1500},
  "control": {
    "device_id": "设备当前ID",
    "boot_id": 17,
    "expected_revision": 42,
    "command_id": "00000000000000000000000000000001"
  }
}
```

执行状态为 `queued → executing → completed/rejected`；被停止取代的是 `cancelled`。`accepted=true` 在 queued 阶段仅代表收到，只有 completed 回执确认本次意图已执行。执行失败可返回结构化 HTTP 409，客户端仍消费回执。结果不存在或回执丢失为 unknown，不能推断动作未发生。主板重启后旧结果在地面站显示 expired，不自动恢复动作。

`completed` 是该条命令的历史结果；当前位置、运行模式、是否停止必须结合新鲜遥测。停止 PWM 不切断舵机电源。

## 去重、停止与保护

主板有 8 个待执行容量、16 个任务结果槽和 16 个执行去重记录。相同 ID、相同摘要在记录存续期间返回原回执；同 ID 不同内容拒绝。非幂等动作在缓存淘汰后仍受递增控制版本约束。servo.set、motion.frequency、sweep.speed、parameters.apply 可传 expected_revision=0；这些操作仍保留设备/启动会话、必要的运动/参数修订校验，但命令ID去重只保证有限缓存窗口。版本号耗尽要求重启，不回绕。启动身份及版本检验、实际执行在舵机递归互斥锁内完成。

STOP 优先领取、取消未执行队列；保护、UART占用、OTA停止会使旧动作版本失效。STOP 可跨旧控制版本，但仍核设备与启动会话。正在执行的事务不会被粗暴中断；无线停止还受当前网络请求与事务时长影响，不是硬件急停。正常操作入口拒绝旧版非停止 POST 绕过统一执行层；兼容 STOP 保留。

地面站普通请求使用持久连接，停止使用独立短连接并取消尚未发送的旧动作。提交回执丢失、损坏 JSON 和无结构服务器错误都按不确定处理；只查结果，不自动重发可能产生动作的 POST。后台对未知结果轮流核实。UI 显示请求成功率，不将它冒充无线丢包率；RSSI 单独显示。

板内往复和普通运动按已设定的手动停止策略运行，断网、网页关闭不改变节拍。五路小幅测试为固定 4 秒、1500±20 μs 正弦一周期，到时自动停止。上电不自动运动。原默认每路 5 A 电流保护、低单节电压停PWM锁定但保留CPU/Wi-Fi、UART/PWM互斥继续有效。

## 单一目录和参数

`config/control_commands.json` 定义全部控制操作（含新增 servo.set）；`tools/generate_controls.py` 生成固件枚举表和地面站 `control_schema.json`。`--check` 可检查生成物一致。`tools/dev.ps1 -Action build` 自动生成并同步到 H 盘英文构建目录。

操作覆盖停止、单路保持/目标、五路输出/目标/小幅测试、往复启动/变速、运动启动/变频/兼容心跳、运动参数应用/保存、IMU安装方向、电流门限/开关/复位、供电模式、PWM频率。

地面站 `/gcs/api/control-catalog` 汇总命令表、现有46项运动参数、舵机内部参数、往复单程时间。舵机内部参数保留原协议独占读写、写前备份及独立读回；当前未将 PTK 原始UART事务和标定/OTA接口改成运动命令。舵机内部未知出厂默认值为 null。parameters.apply 可带 save_nvs=true，在停机时应用并保存，地面站再独立读回；运动参数 RAM 应用与 NVS 持久化仍分别标识。往复时间为 RAM，重启不自动执行。

## 验证与上板边界

生产 C 测试覆盖板内往复、五路小幅周期、队列/去重/停止、保护与UART/OTA互斥。HTTP测试使用生产解码器与实际 cJSON，硬件和socket桩；host SHA256 是指纹替身，真实摘要由目标 mbedTLS 提供，不能将host测试称为密码实现验证。

地面站回环 HTTP 测试覆盖回执丢失、损坏、拒绝、重启、超时核实、停止插队。浏览器测试拦截所有 POST，测试数据和截图中的电流、信号值均为测试夹具。OTA路由、双槽及回滚在源代码/构建配置中保留；主板未上电，因此没有宣称 `/api/ota` 实机可达或已部署。

上板后仍须核同一设备、目标OTA槽、ELF摘要与启动确认，再测 PWM 时序、断网继续/重连观测、停止不复活、真实电流/低压保护及复位原因。此次未批准或执行烧录。

## 1.0 新增接口

`GET /api/hello` 提供轻量身份；`GET /api/telemetry` 使用带format=compact1的固定顺序数组，字段定义见 main/telemetry.c 与地面站 board_session.normalize_compact1。PTK POST /api/ptk/job 提交后通过 GET /api/ptk/job?id=… 查询，回执绑定device_id和boot_id；旧同步路由保留但不具备异步路由的响应性。`GET/POST /api/depth` 见深度接口说明。

失败控制命令不递增全局revision。普通单路手动保持允许由步态/往复/五路自检/PTK请求安全抢占；运动中或保护锁定时保留拒绝与原因。频率和脉宽的快回执不被客户端伪装成完整的新姿态或传感器观测。
