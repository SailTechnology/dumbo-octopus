# 板载往复任务（0.8.4-n8r8）

运动发生器、自稳与姿态计算沿用板内实现；本版把原地面站每步发 PWM 的“限位间往复摆动”迁入 `servo_test` FreeRTOS 任务。50 Hz PWM 每20 ms更新一次目标，200 Hz每5 ms更新一次；LEDC硬件持续输出PWM。任务不依赖HTTP轮询、页面计时器或心跳。地面站负责参数、启动/变速/停止、遥测与记录。

`GET /api/servo-program` 返回 `dumbo_servo_program_v1` 协议、设备/启动/任务标识、revision、执行状态、参数、指令位置及更新间隔统计。同一快照附在 `/api/motion` 的 `servo_program` 中，地面站不增加高频独立轮询。

`POST /api/servo-program` 使用有界JSON。所有操作要求正确的 `device_id`、`boot_id`；启动和变速还要求与回读一致的 `expected_revision`。

- `start`：指定 `servo`（0～4）、`half_period_s`、`parameters`（min_angle、neutral、max_angle、min_pulse_us、max_pulse_us、inversion）。通道参数先由地面站从实机读回备份。主板要求全PWM空闲、采样保护就绪、无OTA/UART/记录/标定互斥。
- `set_speed`：携带当前 `session_id` 和新的 `half_period_s`，保持位置和方向，后续本地周期使用新速度。
- `stop`：停止全部PWM与发生器。旧 `/api/servo` 的stop仍可用，回执现在附带停止后的任务快照。

启动和变速成功时递增revision；任何停止也递增revision，即使已经空闲，以拒绝此前排队的启动。网络超时后不自动重试有副作用的POST，通过后续GET核实。断网持续运行是本任务明确策略；重启、保护触发及OTA后不自动续跑。

板载保护：每路默认5 A立即停PWM并锁定，电池单节≤3.6 V停PWM并锁定但保留CPU/Wi-Fi/OTA，UART/PWM互斥。新增往复任务若本地更新间隔超过100 ms即停止，避免补算引起大跳步。停止PWM不等于切断舵机供电。保留双槽OTA、身份校验、启动自检与回滚。

测试入口：`tools/test_servo_group_offline.py`直接编译生产`servo_test.c`，覆盖五路隔离、无网络运行、端点、变速、50/200 Hz、过期命令、手动/OTA/过流/低压/调度故障及UART互斥。这些是主机故障注入，不是实物堵转或PWM示波器验收。
