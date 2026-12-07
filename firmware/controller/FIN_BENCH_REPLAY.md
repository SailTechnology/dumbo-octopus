# A55 离线封存轨迹回放

2026-12-05：已实现并通过生产 C host 故障注入与 ESP32-S3 N8R8 编译。没有刷写、驱动舵机或通过水中验收。OTA、默认每路 5 A 保护、单节 ≤3.6 V 停 PWM 锁定且保留主控通信、上电不自动动作均保留。

## 岸上上传

POST /api/fin-bench-wave 公共字段为 action, device_id, boot_id, expected_revision, charge_id, wave_sha256。

- begin：另带 dt_ms, count。周期等于当前载波周期 20/10/5 ms；2≤count≤36001。只在 empty/archived、全部输出关闭时分配 PSRAM，不足时拒绝。新 begin 替换旧 RAM 轨迹和 trace，须先回收旧组。
- chunk：另带 offset, rows，每行 S0…S4 五个物理微秒整数，最多 64 行。offset 等于 received；重发、重叠、越界整块拒绝。成功操作更新控制 revision。
- seal：验证全部 uint16 小端、按行排列的原始字节 SHA256，核首末中位、未使用通道固定中位、逐轴 PWM 边界。不裁剪、不外推。上传和封存不驱动 PWM。

GET /api/fin-bench-wave 返回 protocol=fin_bench_wave_v1, device_id, boot_id, charge_id, wave_sha256, dt_ms, count, received, sealed。dt_ms 为当前载波周期。改变周期或安装参数后旧上传不能 ARM。

## 一次启动与本地停止

原 POST /api/fin-bench 的 ARM 增加可选 wave_sha256。有此字段必须匹配同 charge_id 的封存表，不能退回旧发生器。count=dwell_s*1000/dt_ms+1；原 40–180 秒时限保留。回放 config 幅度字段为零，完整安装配置仍须一致。

岸站先持久化 intent 和二进制波形，再提交一次 ARM；回执丢失只回收，不自动重发。一条独立试验使用一次新充电票。水下不使用 Wi-Fi、心跳或电脑 STOP。

首帧时间来自五路中位写入全部成功；后续按首帧时钟取整索引、零阶保持，不插值。servo_task 的回放与原发生器互斥。全部 LEDC 写入成功才记录该帧；跳帧、驱动失败、保护或手动 STOP 停全部 PWM，恢复电压不恢复动作。最后中位帧成功后本地停 PWM，保留光学锚点和停机后零点窗。停 PWM 不等于切断舵机电源。

## 原始时序

GET /api/fin-bench-trace?offset=0&count=64 只在 complete/failed/archived 返回。含 charge/device/boot/wave 身份、available、total、offset、drop_count、first_us、columns、rows。归档不清 RAM；重启丢失 RAM，不从 NVS 摘要补造。旧 NVS v1 记录迁移后仍不续跑。

32 列：frame_index,time_us,s0_us…s4_us,battery_sample_ms,pack_v,cell0_v,cell1_v,battery_valid，随后每路的 sN_sample_ms,sN_bus_v,sN_current_a,sN_valid。无效电气值为 null。电池与各路电流独立采样，保留原采样时刻；重复时间表示复用同一读数，不能当成更高采样率。

PWM 列是驱动成功写入的微秒指令，不是示波器测得的脉冲，也不是实际关节角反馈。多路写入不是硬件同时锁存。实际载波下的输出时序、机械响应、力传感器同步仍需实物验证。

## 离线验证

tools/test_fin_bench_offline.py 使用生产 fin_bench.c、servo_test.c 和外设桩，覆盖 native/replay 完整执行、SHA 不符、内存不足、重复分块、逐帧输出与时间、电气样本时间、分页、手动停、跳帧、LEDC 失败、过流、重启和 NVS 故障。host SHA 适配用 Windows CNG，目标链接现有 mbedTLS。

控制 HTTP、五路舵机、OTA 的生产代码回归通过。目标构建入口 tools/dev.ps1 -Action build；没有执行 upload 或 ota。这些证据不代替实际断网和湿态验收。
