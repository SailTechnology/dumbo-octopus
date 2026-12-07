# 光学眼接线、调试与主板校准

2026-10-23。眼端为 PDA5927 + TLV9064 + ADS122C04，没有 MCU，**眼板不需要烧录，全部采集、校准和保存由主板完成**。`0.6.3-n8r8` 已经 OTA 上板；当前连接一只 0x44，0x45 未连接属于正常装配状态。电脑端提供实时四象限、归一化位置图与诊断。板载两灯 3/7 Hz 已在关环境灯、峰值 8 条件下完成五阶段识别；峰值 2 首轮信号未达门限，结果均已保留。这是双频标签演示，不是数据包解码、角度精度或光学/IMU 导航融合验收。

## 四线接法

断电接线，接好后重新上电。按 PCB 焊盘数字识别；下表不是插头正视图，不能按线色或目测左右推断脚号。

| 主板 H5 | 信号 | ESP32 GPIO / U5 焊盘 | 眼板 H1 | 眼端路径 |
|---|---|---|---|---|
| 1 | SCL | GPIO18 / U5.25 | 1 | R5 33 Ω → ADC U1.14 |
| 2 | SDA | GPIO17 / U5.26 | 2 | R7 33 Ω → ADC U1.13 |
| 3 | GND | 主板地 | 3 | 数字/模拟共地 |
| 4 | 3.3 V | 主板 3V3_OUT | 4 | 数字电源及 2.8 V LDO 输入 |

两眼并联四根线，不另接 DRDY。每块眼板 R1/R4 必须二选一：

| 七位地址 / 软件槽 | 装配 |
|---|---|
| 0x44 / eye=0 | 装 R4=0 Ω，R1 不装 |
| 0x45 / eye=1 | 装 R1=0 Ω，R4 不装 |

R1/R4 同装会短接电源和地，均不装会使地址悬空。同地址两眼并联无法用软件区分。主板 INA3221 保持 0x40/0x41；eye=0/1 只是地址槽，未假定整机左右安装位置。

本次重新哈希核对的眼板源工程为 `E:/lceda-pro/Project/小飞象光学眼.eprj2`，保存时间 2026-10-18 11:21:09，SHA256 `76929464549db9fdb78339458ae218faaa2edacb35863bea54a6d711baedfa52`，与本项目 11:21 版网表一致。该版网络名 AIN1/AIN2 与 ADC 实际通道不完全对应。

```text
感光面朝观察者，PD1 的 1 脚在右下
┌────────┬────────┐
│ C / CH3│ B / CH0│
├────────┼────────┤
│ D / CH2│ A / CH1│ ← PD1.1
└────────┴────────┘
```

软件固定 `A=CH1, B=CH0, C=CH3, D=CH2`。光照增强时输出下降，使用 `dark - voltage`。裸板遮光时输出预计接近 1 V；实际偏置、漏光和焊接状态仍须测量。

## 构建与升级

在 `firmware/controller` 目录运行，脚本自动同步英文构建副本：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action build

# 主板联网、停止记录与舵机测试后，使用当前地址升级
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action ota -Url http://<主板当前IP>
```

OTA 继续检查鉴权、设备身份、非当前应用槽、镜像 SHA256、重启后的 ELF 哈希与启动确认；不改分区或标定 NVS。2026-10-23 在 `172.20.10.11` 核对设备 `ac276ed30abc` 并完成 `0.6.0→0.6.1→0.6.2→0.6.3` 升级，记录位于 `../../outputs/controller_optical_eye_bench_20261023_01/ota_061_result.json`、`ota_062_result.json`、`ota_063_result.json`。最近一次 `ota_0→ota_1`，`boot_confirmed=true`、`rollback_enabled=true`，ELF SHA256 为 `d0e5daddb1024835964c401cd698f18b7ae21b56d4a326adadcf1d05eb860e3e`。IP 可因 DHCP 改变，每次部署仍以实时身份核对为准。

## 网页校准顺序

打开主板当前 IP，找到“光学眼 · I²C 调试与校准”。两眼分别选择地址操作；先停止舵机测试、IMU 标定/记录和 OTA。每次等到成功/失败提示，“指令已排队”不代表完成。

1. **检查原始读数**：四路电压持续变化，每象限采样率大于零，CRC/计数/超时错误不持续增长。遮住/照亮眼板观察对应变化。低于 0.05 V 或高于 2.75 V 被标记为接近电源轨；这只是筛查，不能完全检测模拟前端非线性。
2. **完全遮光采集零点**：包住整个光路，点“①”。跳过 0.3 秒稳定段，再采集约 3 秒，至少 64 个完整帧。保存每象限暗态均值与标准差；均值须在 0.2–2.6 V，标准差 ≤5 mV。重新校零使旧增益和方向失效。
3. **均匀照明校准增益（可选）**：稳定均匀光场照到四象限，点“②”。每路变化须超过 10 mV 和 8 倍暗噪声，增益须在 0.25–4。不能用随意偏置的小光点强行调平。无法保证均匀照明时保留增益 1，直接做方向标定。重做增益使旧方向失效。
4. **已知方向采点**：使用最终眼罩/灌封形态，固定眼板，移动常亮点光源。至少中心、左右、上下五点，推荐再加四角；每点填实测投影角 X/Y，采集约 3 秒。每眼最多 24 点。±60° 是输入保护上限，不代表眼板有效视场。
5. **拟合方向**：使用 `tan(X角)=c0+c1*u+c2*v` 和 `tan(Y角)=d0+d1*u+d2*v`，估计局部缩放、安装翻转/旋转与交叉项。须覆盖两个独立方向；两轴投影角合成残差 RMS ≤2°、最大 ≤4° 才接受。超出采点凸包时方向无效，拟合残差不是独立测试精度。
6. **保存到主板**：点“④”，确认“已保存并回读确认”；重启后按地址自动恢复。用未参与拟合的角度/距离独立验证。重置工作参数只改 RAM，“恢复上次保存”可撤销未保存修改。

光源相对眼参考点的位置为 `(X,Y,Z)`，Z 沿所定义的眼前向；填写 `atan(X/Z)`、`atan(Y/Z)`，第二轴不是球坐标 elevation。保持所有采点的正负方向一致。Z=200 mm、X=±35.3 mm、Y=0 对应 X≈±10°，Y 同理。图上的 u/v 是感光面视图光强差，入射方向符号由真实采点确定。

水下使用应在相同介质、实际封装和代表性目标光谱下重新标定。更换眼板、眼罩、反馈电阻、灌封或地址槽后也应重标；眼端无唯一序列号，主板不能自动识别同地址换板。眼/IMU 外参、双眼基线尚未写入本版，方向不能直接当作整机 XYZ。

## 接口与连续原始记录

| 接口 | 用途 |
|---|---|
| `GET /api/eyes` | 双眼在线/新鲜度、寄存器、原始码、名义电压、扣暗值、方向、校准与错误计数 |
| `POST /api/eyes` | 如 `{"eye":0,"action":"dark"}`；返回排队 ID，从状态 command_id/message 判断执行结果 |
| `GET /api/eyes/frames?after=序号&limit=64` | 512 帧缓存；含 boot_id、oldest/latest_seq、lost，显式报告丢帧 |

action 支持 `dark`、`flat`、`point`（带 x_deg/y_deg）、`fit`、`points_clear`、`save`、`reload`、`reset`、`cancel`、`rescan`。raw_ch/counter_ch/read_us_ch 为 ADC CH0..CH3；voltage_abcd/signal_abcd/gain_abcd 为物理 A..D。扣暗值保留负数供诊断；无效时不输出伪造角度，相关 JSON 字段为 null。

网页可导出状态与参数快照。完整连续原始数据用只读工具采集：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -X utf8 `
  .\tools\capture_optical_eyes.py --url http://<主板当前IP> `
  --seconds 30 --output .\eye_test_01.csv
```

只发 GET，不触发校准/动作；输出 CSV 和 JSON，拒绝覆盖已有文件。重启、缓存溢出、时间逆序和连续无新数据均返回失败并保留部分记录。时间戳为主板读完每通道的时刻，不是曝光中心；四路依次采样，不能当作同步四象限或与 IMU 硬同步。采样率按完整帧实测，不把 ADC 设置值当作每象限速率。

## 电脑位置图与去毛刺

双击 `tools/optical_eye_viewer/start.cmd` 或桌面“光学眼实时监视器”，打开 `http://127.0.0.1:8765/`；选择已接的 0x44。完整操作见 [显示器说明](tools/optical_eye_viewer/README.md)。它只向主板发送 GET，校准按钮中的“遮光采零点 · 3 秒”仅生成当前页面参考，不写主板 NVS。

位置图使用扣暗后的四路光强，`u=(A+B−C−D)/sum`、`v=(B+C−A−D)/sum`，显示最近 8 秒轨迹。它是归一化方向指示，没有距离单位，未做已知角度标定时不能称为角度测量。参考优先级为本页采集、主板有效暗态、匹配本板的本次实测遮光参考；重新打开页面会失去本页参考。

默认“原始位置”；可选“轻度去毛刺”使用 3 点中值与约 40 ms 时间常数的一阶平滑，仅改变位置图，增加一定显示延迟。电压、原始码、CSV 和编码解调仍用原始数据。饱和、弱信号、显著负扣暗信号、采样中断或重启时断开轨迹，不补造中心点。平滑不能恢复被模拟前端削顶的信号。

## 断连、ADC 与复位诊断

`0.6.1` 将共享 I²C 操作预算从 10 ms 提高为 50 ms，保留独立 25 ms ADC 就绪截止时间、CRC/计数校验和约 2 秒单眼重试。ESP-IDF 的单笔调用耗时包含总线等待；增大预算不能单独证明全部历史故障来自总线争用。

| 记录 | 如何解读 |
|---|---|
| `/api/eyes` 的 `i2c_timeouts`、`conversion_timeouts` | 分别统计 I²C 调用超时和 ADC 等待 DRDY 超时 |
| `last_fault_stage/channel/register/error/ms` | 最近故障发生的操作、通道、寄存器、错误及时间；实际 JSON 键均带 `last_fault_` 前缀 |
| `io_calls`、`io_success_over_10ms`、`io_success_max_ms`、`io_slowest_stage/channel` | `0.6.2` 新增；记录成功调用是否已经超过旧 10 ms 预算及最慢环节 |
| `/api/status` 的 `reset_reason_name`、`reset_reason` | 本次启动原因；配合 uptime/眼板 boot_id 区分重新启动与单眼失联 |
| `wifi_disconnects`、`last_wifi_disconnect_reason`、`internal_heap_min_bytes` | 当前启动期间网络断开、最近原因及最低内部剩余堆 |
| 显示器 HTTP 错误/丢帧 | 电脑到主板的传输或缓存问题；不等同于 ADC 出错 |

修复前曾观察到眼板超时/重连增加而 HTTP、IMU 和主控 uptime 正常。`0.6.1` 的一段 120 秒观察收到 5974 帧，眼板超时、CRC、计数错误、离线观测、HTTP 错误和新增缓存丢帧均为零；见 `after_restart_061_120s/summary.json`。另一段原称“遮光”的观察实际包含用户反复遮住/移开，不能当作纯暗态实验。其间一次上电复位已由用户确认是断电重插。现有证据不支持“遮光必然导致 ADC 死机”，也没有排除所有间歇性硬件故障。

`0.6.2` 的 `final_062_120s/trace.jsonl` 实际记录到 43.109 秒、87 次观察即被中断，未完成文件名中的 120 秒。期间成功调用超过 10 ms 的累计次数 46→122，最慢成功调用 66.335 ms、环节为 `write_register`/CH1；两类超时仍为零、单一 boot_id、无离线/过期观测。它说明实际调用确有超出旧预算的耗时，但该墙钟时间还包含任务抢占，不能单凭它把原因完全归为总线锁或 ADC 本体。

`0.6.3` 升级后主板曾短暂离线并自行恢复，用户确认此次没有断电、重插或操作热点。`post_063_reconnected_status.json` 记录 uptime=208385 ms、`reset_reason_name=software_restart`（本次 OTA 软件重启）、`wifi_disconnects=11`、最近原因 201；本地 ESP-IDF 头文件将 201 定义为 `WIFI_REASON_NO_AP_FOUND`。同期 `post_063_reconnected_eyes.json` 中 0x44 已有 11028 帧、在线且新鲜，I²C/转换超时及 CRC 均为零。LED 的 command_id=0、reason=`not_started`，编码试验当时尚未开始。该组证据指向 Wi-Fi 重连期间的失联，不能称为 ADC 死机或编码功能导致重启；热点可见性、射频环境或驱动等具体原因仍未区分。

只读连续观察命令（先启动显示器，输出目录应新建）：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -X utf8 `
  .\tools\optical_eye_viewer\observe_health.py --seconds 120 --output .\eye_health_01
```

## 强光量程与硬件返修候选

实际板上 R8/R10/R12/R16=22 MΩ、C8/C10/C12/C16=150 pF，输出为 R6/R9/R11/R15=1 kΩ 和 C9/C11/C13/C17=3.3 µF；全部上述阻容为 0603。R2=10 kΩ 至地、R3=18 kΩ 至 2.8 V，名义偏置约 1 V。按最低输出保留 50 mV，原板每象限约 43.2 nA 就到量程边界；318 帧遮光均值 A/B/C/D 为 0.7310/0.8482/0.9265/0.9169 V，对应本次增量余量仅约 31–40 nA。

首轮抗饱和候选是四路 **R8/R10/R12/R16→2.2 MΩ**，同时 **C8/C10/C12/C16→1.5 nF C0G/NP0**；电阻 1%，均 0603，输出阻容保留。名义电流上限增加约 10 倍至 432 nA/象限，但弱光电压也降至原来的 1/10。更强光备用 1 MΩ＋3.3 nF 约 22 倍上限。两个原 48.23 Hz 极点串联总 −3 dB 带宽约 31.04 Hz，上述配对维持该名义带宽；只改电容不能消除持续背景造成的饱和。

这些为可焊接候选，尚未返修或验证稳定性。改后需重新采暗态/平场，并测最强和最弱目标。结构遮光孔改变视场与光路，光谱滤片按波长筛选，二者不可混为一谈。详细位号映射、噪声权衡和计算见 [硬件量程报告](../../outputs/optical_angle_capture_review_20261023_200123/hardware_range_options.md)。

## 两灯 3/7 Hz 编码试验（0.6.3）

GPIO21 灯为 ID1=3 Hz，GPIO38 灯为 ID2=7 Hz，使用绿色开关包络。两灯共用状态灯任务，测试为限时低亮度输出；API 为 `GET/POST /api/led-test`，请求例如 `{"mode":"both","peak":2,"lease_ms":30000}`。mode 支持 `off/led1/led2/both/restore`，peak 为 1–32，lease_ms 为 1000–120000。`restore` 恢复普通状态灯；请求被接受仍需检查 `output_command_id==command_id` 才确认输出任务已应用。不要在舵机、IMU 标定/记录、眼板校准或 OTA 正忙时执行。

环境灯关闭、眼板与两个灯相对固定，从低亮度开始。完整 CLI 按 `off→led1→led2→both→off` 采集，退出时用 finally 恢复状态灯：

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -X utf8 `
  .\tools\optical_eye_viewer\bench_led_codes.py --url http://172.20.10.11 `
  --device-id ac276ed30abc --peak 2 --seconds 6 --output .\led_codes_01
```

电脑解调对四个通道分别按各自读取时间戳，联合拟合直流、慢漂移、3 Hz 与 7 Hz 正余弦项；逐 ID 提取四路幅度后再算 u/v。显示器使用最近 4 秒、约每 0.5 秒更新，不是 0.5 秒延迟。窗口至少 80 帧、2.5 秒；出现贴轨、超过 150 ms 的采样间隔、序号缺口或跨重启则拒绝输出有效识别。强度门限为四路幅度和超过 8 mV 且超过 6 倍合成拟合不确定度。方波谐波留在残差中，因此会影响门限。

测试需同时检查“都关不误检、单灯只认对应 ID、同时能认两个 ID”，并保存原始帧。3/7 Hz 是本轮固定频率标签，未传输任意数据包；两个灯间距较小，识别成功也不能证明空间角度分辨率。WS2812 的 800 kbit/s 是数据线速率，不是光学包络或发光 PWM 频率。

**2026-10-23 实板结果：** peak=2 首轮五阶段完成并恢复，但开灯的 ID 均未达门限；不降低门限，随后以 peak=8 重复五阶段，判决全部匹配：都关不检出、仅灯1只检出3 Hz、仅灯2只检出7 Hz、同时检出两者、末尾都关不检出。双灯时 3/7 Hz 四路幅度和为 127.22/79.73 mV，对应门限 27.82/27.80 mV。每轮保存 1332 帧，完整记录无贴轨或缓存丢帧，主控 boot_id 不变、Wi-Fi 计数 11→11、眼板各错误和 LED 传输错误保持零。两轮都确认 `restore` 已实际应用。结果仅覆盖当前光路、关环境灯和约 4 秒判决窗口，未验收长期误检率、环境光范围、角度或水中精度；完整对照见 [两灯实测报告](../../outputs/controller_optical_eye_bench_20261023_01/led_codes_peak8_01/report.md)。复现通过条件可将上例 `--peak 2` 改为 `--peak 8`，并使用新的输出目录。

## 实现与检查

共享 I²C0 生命周期在 `board_i2c.c`，INA 的原速率/配置/采样频率及电压电流修正不变。眼板默认 100 kHz，先适配现有 4.7 kΩ 上拉接线调试，再根据实测波形讨论 400 kHz 提速。

ADC 为增益 1、旁路 PGA、AVDD 参考、2000 SPS turbo **单次转换**。寄存器 1=D4、2=60（计数器+CRC16）、3=00；MUX 依次 81/91/A1/B1。切换后回读 MUX，再 START、检查 DRDY、读取带计数器与 CRC 的结果；每秒复核全部配置。RREG 同样读取 CRC。出错丢弃不完整帧，约 2 秒后单眼重试，不发送 general-call reset。未接眼板不阻止 IMU 或 OTA 启动确认。

电压使用名义 AVDD=2.8 V，未经万用表校正。NVS 独立命名空间 `optical_cal`，每眼独立 key；加载时检查版本、象限映射及数值范围，保存后 commit 并回读。新暗态/增益会作废依赖它们的方向参数。

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -X utf8 `
  .\tools\test_optical.py --output <新的测试输出目录>
```

测试编译实际生产 C 代码，覆盖 CRC/符号/映射、暗态/增益拒绝、方向拟合与保留点、凸包、寄存器/计数/超时/重连、NVS 独立保存与失败、取消及缓存溢出。驱动使用模拟 ADC；网页检查也使用模拟数据，不替代实物 I²C、光学精度或耐压测试。源码备份和检查输出在 `../../outputs/controller_optical_eye_20261022/`。

依据：[TI ADS122C04 数据手册](https://www.ti.com/lit/ds/symlink/ads122c04.pdf) §8.3.12–13、§8.4–8.6；[11:21 版眼板复核](../../硬件设计/检查记录/2026-10-18_光学眼PCB复核_112109/复核结论.md)；[主板接线](hardware/README.md)。本功能是调试和校准实现，不新增光学创新性或水下精度主张。
