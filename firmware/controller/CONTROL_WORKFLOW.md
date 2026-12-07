# 控制与调参工作流 · 0.8.0

## WP4 离线内核与保护更新（2026-11-15）

新增 `wp4_control.h`、角度域发生器及 `config/wp4_modes.json` 数据表，支持四模式和展/收过渡、按拍/半拍提交、连续相位、独立积分配平、腕通道和逐帧记录。通过 `motion_control.h` 暴露可调用 C 接口，目前未接入网页启动或生产舵机模式选择；`hardware_ready=false`，实机标定与有效高度/相对水速观测仍缺失。完整说明见 [WP4 改动说明](../../WP4_固件离线实现_20261115/WP4_改动说明.md)。

同一轮按用户最新要求修改生产保护：每路默认启用 5 A 电流门限；电池模式任意单节有效新采样 ≤3.6 V 停 PWM 并锁定，保留 Wi-Fi/CPU 调试，不深睡；≤3.8 V 提示保留。恢复电压不自动恢复运动，须手动解除故障并显式启动。只改源码并离线验证、构建，未 OTA。原段落中 0.8.0 的旧验证数字仅代表当时记录；本轮统一验证为 70 项 Python 测试，另有 WP4 的 9 组行为检查及 18,003 点角度比较。

## 日常使用

地面站左侧“动作”默认显示六个常用参数。读取主板后修改，一次点击“应用修改”；满意后停机并“保存到主板”，重启保留参数但不自动运动。“行程与方向”设置 PWM 中位、整体偏移、上下限和通道；“控制算法”切换传统 PD、角速度 PID、姿态外环加角速度 PID。“全部参数”提供搜索。参数方案可本机保存、导入、导出。

“舵机”直接读写舵机内部参数，不需要先启动运动。主板 PWM 偏移与舵机内部位置计数是不同设置。写入前备份、写后独立读回沿用 PTK 事务。IMU 安装方向仍在“设置”，独立保存，不放进运动方案。

## 模块边界

- `config/parameters.json`：唯一参数定义，含单位、类型、范围、默认值、分组、生效时机。
- `tools/generate_parameters.py`：生成固件类型、字段元数据、地面站契约与浏览器默认值。构建自动生成，检查模式防止漏同步。
- `include/control_algorithms.h`：纯函数控制接口及 PID 状态；不访问网络、Flash 或硬件。
- `include/motion_generator.h`：独立波形与混控。原双正弦为默认；可选可调行程比例三角波。
- `include/motion_control.h`：姿态变换、时基、控制与发生器组合、输出映射和限幅。
- `main/servo_test.c`：独占硬件和控制状态；参数原子应用不直接发 PWM，下一 tick 生效。
- `main/parameter_codec.c`、`parameter_store.c`：通用编解码及版本化 NVS JSON；新增字段从默认值迁移，未知字段、重复键和坏数据拒绝。
- `地面站/parameter_contract.py`、`parameters.py`：校验与事务服务；设备、boot、参数 revision、草稿 revision 校验，写后独立读取；不自动重发写入。
- `地面站/web/parameters.js`：常用动作、行程方向、控制、全部参数四个平铺视图；编辑期间轮询不覆盖输入。

原 `/api/motion` 保留，新 `/api/parameters` 提供读取、应用 RAM、停止后保存 NVS。运行中仅允许 schema 标为 live 的字段；映射、边界、安装和算法切换停止后处理。NVS 保存失败不能显示已保存。参数应用保留相位、时钟与当前输出，清除旧增益对应的积分状态。

## 算法迭代

在 `control_algorithms.h` 扩展 controller ID 的处理分支，在 schema 中注册选项。新发生器在 `motion_generator.h` 扩展 waveform ID。先跑同一份输入对比，再做实机整定。浏览器实现位于 `control-algorithms.js`，新增算法时必须补 C/JS 一致性场景，不能只修改预演。

一键离线检查（PowerShell，项目根目录）：

```powershell
python firmware/controller/tools/verify_control.py --cc H:/CodexData/HomeData/tmp/octopus-lbm-runtime/llvm-mingw-20261006-ucrt-x86_64/bin/gcc.exe --output H:/Temp/Codex/control-check
```

多方案对比：

```powershell
python firmware/controller/tools/compare_algorithms.py --cc <gcc路径> --input measurements.csv --config A.json --config B.json --output H:/Temp/Codex/control-comparison
```

CSV 列：`time_s,roll_deg,pitch_deg,yaw_deg,roll_rate_dps,pitch_rate_dps,yaw_rate_dps,imu_valid`。必须有递增时间、有限数值、明确有效标记。输出每个方案的逐帧 PWM、修正量、P/I/D、饱和标记、输入摘要和参数快照。`--smoke` 生成合成样本，仅检查流程。

新 PID 支持积分限幅、饱和时停止积分增长并允许回退、测量微分低通、角速度和修正量限幅、状态复位。IMU 无效时新 PID 清状态并将姿态修正置零，动作继续；传统 PD 保留原有失效保持行为。重连不自动恢复运动。

## 验证与边界

0.8.0 离线验证：66 个 Python 测试；12,000 个 C/JS PWM 比对、4,800 个相位/频率比对；生产控制路径参数冲突、停机保存失败、相位连续、无隐式启动故障注入；实际 codec/NVS 包装器的存储错误测试；三种算法同输入回放。固件编译成功，保留 OTA、非当前槽更新与启动确认机制。

这些是软件验证。回放输入不会随控制输出改变，不能用于证明真实闭环稳定性；尚未完成右侧舵机机械故障诊断、带载 PID 整定和水下验证。无深度传感器与舵机角度反馈，未实现定深或位置闭环。当前主板离线，0.8.0 尚未 OTA；地面站可独立使用本机方案和预演。
