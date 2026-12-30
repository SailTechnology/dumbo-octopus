# 小飞象章鱼主控开发

当前旧板候选 [V1 1.8.0-n8r8](docs/r66_wrist_assist.md) 与 [地面站 1.8.0](../../地面站/README.md) 配套。C5 固定展腕需显式选择、上传并验证回读，未启用时维持原任务权限。下文旧池试、部署和硬件记录按各自日期与版本理解。

池试候选 `1.5.0-n8r8`：[操作卡](../../R66_WATER_1220.md)。普通任务 10/11/15 的反馈在 `include/r66_feedback.h`，在线配平在 `include/r66_online.h`，工程辨识在 `include/r66_identification.h`，轨迹与输出包络在 `include/r66_water.h`。只有 `main/servo_test.c` 管理输出。偏差统计和 IMU 去重力在地面站离线复盘。

任务协议 v3：地面站经 `/api/control` 发送 `motion.water_upload`，从 `GET /api/motion` 读取 `water_task_sha256` 与 `water_plan` 并核对包络和参数。显式 `motion.water_launch` 只引用已核对的任务号和当前身份、修订与会话，不允许夹带新参数。任务包不写 NVS，不能改变安装标定、保护或 PWM 载波。非零任务号选用在线控制，旧工程直启不能扩大行程。

任务 10/11/15 的垂向指令坐标为 `r66-effort-v1`；任务 16 使用 `r66-cfd-first-v1` 的裸鳍 CFD 核心和历史台架差量，并在运动中用深度与航向反馈修正等效配平和响应。CFD 数据不含机体和腕膜；展腕、收腕分别使用 8 mm 展腕和拆腕台架先验，不在两者之间插值。选腕态不驱动腕部。首页 10/11/15/16 到时仅提醒，需人工急停。使用 `tools/check_w4_online.py <完整项目根目录> --output <核查文件>` 可在具备原始 CAD 和 FCL 的环境复核 [W4 几何记录](docs/w4_online.json)。`tests/test_water_online.c` 为等幅简化闭环对照，非实机或高保真 CFD。

离线回归：`tools/test_servo_group_offline.py`、`test_control_http_offline.py`、`test_water_log_offline.py`、`test_ota_offline.py`。传入 `--cc` 和独立 `--output`，后三项另传 `--cjson` 指向 cJSON.c。真实编译用 `tools/dev.ps1 -Action build -BoardEnv esp32s3_zero_n8r8`；BIN 的字节 176 至 207 必须与同次 ELF 的 SHA-256 相等。编译不是实机验收。

2026-11-17：`0.8.4-n8r8` 将限位间往复摆动迁入主板周期任务，地面站只发启动、调速和停止，断网不改变节拍。协议、保护和验证范围见 [板载往复任务](SERVO_PROGRAM.md)。部署状态以本次实机回执为准，编译通过不代表已刷写。

2026-10-29 后续：按用户要求补充参数写入、中点小幅变更和自动恢复流程，候选版本 `0.6.12-n8r8` 已完成离线验证与编译准备。因电脑切到校园网且 `SaiPhone` 热点不可见，尚未上传或实际写入。待完成的实板步骤及本轮授权的 8.6 V 空载容差见 [PTK 写入测试说明](PTK_WRITE_BENCH.md)。

2026-10-29：`0.6.11-n8r8` 已通过 Wi-Fi OTA 上板，第五路 PTK 参数读取实测成功。单片机直连使用 **115200、8N1**，连续三次收到相同 38 字节参数块并通过校验；最终默认配置亦已上板确认。8N2 对照出现 25 次帧错误；已补开默认未启用的帧错误中断。AF 读取未通过，本轮未写参数或进行运动测试。见 [PTK 只读测试说明](PTK_READONLY.md)及[完整实测记录](../../outputs/ptk_servo5_bench_20261029/测试结果.md)。

2026-10-23：`0.6.3-n8r8` 已通过 Wi-Fi OTA 上板并完成同一设备、`ota_0→ota_1`、ELF 哈希、启动确认和回滚配置核对；单只光学眼 0x44 已实测采集。`0.6.1` 增加 I²C/ADC 转换超时分类、故障环节、Wi-Fi 断开与复位原因，`0.6.2` 补充成功通信耗时统计。电脑端已有四象限曲线、归一化位置图与可选轻度去毛刺，见 [显示器说明](tools/optical_eye_viewer/README.md)。`0.6.3` 两灯 3/7 Hz 实测在关环境灯、峰值 8 条件下完成“都关/单灯1/单灯2/同时/都关”五阶段识别并恢复状态灯；峰值 2 的首轮未达识别门限，保留为失败对照。两轮无削顶、丢帧或新增通信错误，结果见 [编码实测](../../outputs/controller_optical_eye_bench_20261023_01/led_codes_peak8_01/report.md)。这是双频标签演示，尚不代表数据包通信、角度精度或开环境灯验收。升级后另一次短暂失联记录 Wi-Fi 断开 11 次、最近原因 201，眼板超时仍为零；不能归因 ADC。接线、校准、诊断和测试命令见 [光学眼说明](OPTICAL_EYE.md)。

当前实物为微雪 ESP32-S3-Zero-N8R8：2026-10-20 从 COM9 读取到 ESP32-S3-PICO-1 v0.2、8 MB Flash / 8 MB Octal PSRAM，USB VID:PID 为 303A:1001，序列号为 AC:27:6E:D3:0A:BC。采用 C + ESP-IDF + FreeRTOS，固定 PlatformIO Espressif32 6.13.0 / ESP-IDF 5.5.3。早期设计记录中的普通 FH4R2（4 MB / 2 MB）配置仍保留，但不是本次连接的模块。

惯导功能沿用 `0.5.1-n8r8` 基线：ICM-45686 设置 800 Hz FIFO/INT1 采样、两路 LN 低噪声模式、名义 100 Hz UI 低通及两路片内抗混叠 FIR。主位置使用独立双精度四元数进行陀螺捷联传播和 coning 补偿，VQF 提供因果零偏估计，保留固定零偏捷联、直接倾角约束积分两条对照。每轮记录前人工固定静置，最近 30–31 秒的校准参考持续刷新至开始记录；同一段加速度均值同时确定重力大小和初始倾角，运动期间冻结启动参考。支持六面加速度标定、60 秒记录和 CSV 导出；纯惯性连续运动 30 秒 / 10 cm 尚未通过验收。

0.4.4 起约用 30 秒被动估计传感器相对 ESP32 的时间比例，统一 VQF 周期与三条积分的时间尺度，任务期间冻结。0.4.7 把主控参考改为 FIFO SPI 批量读取完成时刻，并保留原逐帧处理时刻作同点对照；只读接口可导出 121 点滑窗。120 秒 GET 观察中，配对窗口的 RMS 中位数约 104→36 μs，比例估计波动约 2.76→0.82 ppm，实际采样率约 793.5 Hz。窗口重叠，这些值不代表绝对时钟或位置精度；见 [时基采样点修正与上板验证](../../outputs/controller_navigation_20261020/bench_047_fifo_timebase/时基采样点修正与上板验证_20261021.md)。

0.4.8 对 VQF 零偏增量使用补偿求和，保留小于单精度舍入步长的更新。新增三个 float 残差状态，显式设偏置、重置和限幅时清理；滤波模型及默认增益保持不变。62 组主机 C++ 配对算例中，默认参数下相对 double 对照的位置数值差中位数由 0.721 mm 降到 0.00590 mm；这不是实物位置精度。固件已编译、烧录、自检并核对六面参数，未新建惯导记录；见 [零偏补偿求和与上板验证](../../outputs/controller_navigation_20261020/bench_048_compensated_bias/零偏补偿求和与上板验证_20261021.md)。

0.4.5 起支持可选全模型 Ma/Mg 参数，当前关闭并继续使用已有六面参数；等价参数的写入/重启恢复/清除已验证。CSV 为 40 列，前 37 列延续 0.4.4；`time_s/dt_us` 已换算，原始时间及原始陀螺三轴另行保留。离线全模型拟合读取原始六轴，不重复套用现有修正或时基比例。状态接口保存积分起始端点和每帧实际应用的陀螺零偏，便于独立回放。两颗状态灯按用户要求恢复 40% 亮度，按通信和网络状态显示。两颗 INA3221 和电池 ADC 保留原始读取，未应用电源测量修正。五号 S4 已加入显式使能的小行程测试，默认停发 PWM；闭环控制尚未启用。开发阶段直接快速烧录，不自动备份 Flash。

## 开始开发

以后应用更新使用 Wi-Fi OTA：`powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action ota`。该命令编译后自动鉴权上传，并核对重启、固件哈希和启动确认；首次 USB 安装与实际跨槽 OTA 已完成，记录见 `outputs/controller_servo_20261021/ota_roundtrip.json`。完整协议见 [五号舵机与 OTA](SERVO_TEST.md)。

在本目录打开 PowerShell：

```powershell
# 编译
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action build

# 查看工具版本与已安装依赖
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action info

# 插上本次主控后重新枚举端口
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action ports
```

VS Code 打开 `controller.code-workspace`，按 **Ctrl+Shift+B** 编译；其他操作在“终端 → 运行任务”中选择。平台和 C/C++ 扩展已经安装，扩展推荐也随工程保存。

`tools/dev.ps1` 每次运行会把当前源码同步到实体英文目录 `C:\Users\Sail\esp-projects\dumbo-controller-build` 后编译。请始终编辑本项目内的源码，不要修改该构建副本；Windows 编译器会解析目录联接，所以仅创建英文联接仍不能避开中文路径。SDK 和编译器位于已有的 `C:\Users\Sail\.platformio`。默认 N8R8 编译输出在 `C:\Users\Sail\.cache\dumbo-controller\build-ascii\esp32s3_zero_n8r8`，避免 OneDrive 同步大量中间文件。环境变量只在脚本运行期间设置；不修改系统 PATH 或 PowerShell 全局策略。使用普通 FH4R2 板时显式增加 `-BoardEnv esp32s3_zero`。

## 基础程序

- `main/board_i2c.c`、`main/optical_eye.c`、`main/optical_calibration.c`、`main/optical_eye_http.c`：共享 I²C 总线、双 ADS122C04 采集、遮光/增益/方向标定、独立 NVS 参数；提供 `GET/POST /api/eyes`、`GET /api/eyes/frames`，原始记录工具为 `tools/capture_optical_eyes.py`。常亮光源用于标定；电脑显示器另提供 3/7 Hz 双频测试解调，尚未接入导航融合。

- `main/app_main.c`：启动信息、复位原因、Flash / PSRAM 检测、1 Hz 心跳日志。
- `main/board.c`：上电初始将五路舵机 GPIO4–8 拉低、IMU CS 拉高、外接灯珠 GPIO38 拉低；运行中 GPIO38 由状态灯任务接管。
- `main/debug_console.c`、`main/web/index.html`：Wi-Fi STA 自动连接/重连、网页状态、8 KiB 内存日志缓冲；网页每 2 秒刷新，不依赖外部 CDN。
- `main/peripheral_probe.c`：启动时只读检查 ICM-45686 和两颗 INA3221 的身份，各 16 次，结果显示在网页。
- `main/status_led.c`：GPIO21 与 GPIO38 状态灯驱动，普通状态灯为 40% 亮度；定义见 `BRINGUP_STATUS.md`。`0.6.3` 的 `main/status_led_test_http.c` 增加 `GET/POST /api/led-test`，提供限时、低亮度的 3/7 Hz 双灯编码试验与状态灯恢复，测试流程见 `OPTICAL_EYE.md`。
- `main/navigation.cpp`、`include/strapdown.hpp`：TDK 驱动适配、片内 FIR/LPF 配置回读、VQF 姿态、启动零偏、三条积分、时序/错误统计和记录。
- `include/navigation_attitude.hpp`：名义 800 Hz 陀螺传播、400 Hz 倾角/偏置校正，周期使用实测时基；比力先转入陀螺惯性系再平均，欧拉角显示以名义 50 Hz 更新。
- `include/imu_timebase.hpp`：121 点、约 30 秒滑窗拟合传感器相对主控的时间比例，主控参考为 FIFO SPI 批量读取完成时刻；检查残差与比例范围，并提供按时间顺序的只读副本。不需要静置，不是 SI 时间校准。
- `tools/capture_timebase_trace.py`、`tools/observe_timebase_state.py`：仅发送 GET，分别保存时基原始点与全状态观察；不启动惯导记录或物理校准。前者支持旧 schema 1 与当前 schema 2，逐窗重放拟合，检查重叠点一致性，发生重置时保存部分数据并返回失败。
- `include/accel_calibration.hpp`：六个静态方向的对角椭球拟合，估计三轴零偏与比例；参数保存到本板 NVS，重启后加载。
- `include/imu_intrinsics.hpp`、`tools/fit_imu_intrinsics.py`、`tools/upload_imu_intrinsics.py`：校验及计算同一坐标系的 Ma/Mg；离线拟合加速度计完整轴间模型，再将陀螺映射到同一标定坐标系；拟合器仅输出候选，上传工具默认只校验，显式 --apply 才写入。引导采集可选 `--joint-intrinsics`，见 [全模型工具说明](IMU_INTRINSICS.md)。
- `include/startup_alignment.hpp`：按秒合并统计量，保留最近 30–31 秒的启动校准窗口；从同一静态均值生成重力与倾角，含窗口滚动、方差合并及倒置/侧放重力抵消自检。
- `main/power_monitor.c`：五路 INA3221 电流/支路电压、GPIO1/2 ADC 电压及原始值。用户要求暂不修正电压，代码保留未经增益或零点调整的结果。
- `components/tdk_icm45686`、`components/vqf`：固定提交的开源驱动/算法，带许可与来源记录；VQF 的本地补偿求和修改在 `upstream.json` 中登记，原 MIT 许可保留。
- `include/board_config.h`：按实际网表整理的 GPIO、I²C 地址和分压参数。
- `hardware/README.md`：模块焊盘、两端接线，以及实际 PCB 与旧方案的差异。
- `sdkconfig.n8r8.defaults`：240 MHz、8 MB Quad Flash、8 MB Octal PSRAM 80 MHz、USB Serial/JTAG 主控制台，UART 控制台关闭；`GPIO43/44` 留给深度传感器 I²C。PSRAM 缺失时不忽略错误。
- `sdkconfig.defaults`：仅供历史普通版的 4 MB Flash / 2 MB Quad PSRAM 配置。

采样与实验解算独立于网页运行；S4 仅在显式测试指令后使能，不启动闭环控制。VQF 使用硬件 float 运算，IIR 与导航累加保留 double；N8R8 开启 `-O2`，保留断言与 PSRAM 自检。N8R8 使用 `partitions_8mb_ota.csv`，预留 otadata 和两个 3 MiB 应用槽；0.5.0 起加入鉴权 OTA 上传、镜像校验和启动自检回滚；独立维护固件与冷启动救援仍未实现。日常升级和五号舵机测试见 [操作说明](SERVO_TEST.md)。当前布局没有独立 factory 救援分区，灌封前需要调整并完成验证。

## 通过 SaiPhone 调试

电脑和设备连接同一个 SaiPhone 热点，电脑保留手机提供的外网。设备只支持本方案中的 2.4 GHz Wi-Fi；热点不可用时后台每 3 秒尝试重连，启动心跳不等待网络。串口出现 `Wi-Fi ready. Console: http://<IP>/` 后，在浏览器打开该地址。

网页提供通信、电源、惯性姿态、实验积分、处理耗时与日志。完整状态和日志每 2 秒刷新，姿态通过轻量接口快速刷新。接口为 `GET /`、`GET /api/status`、`GET /api/imu`、`GET /api/imu/timebase`、`GET /api/logs`、`POST /api/nav`、`POST /api/nav/intrinsics` 、`GET /api/nav.csv`、`POST /api/servo` 和 `GET/POST /api/ota`。时基接口的三列依次为传感器名义微秒、FIFO SPI 读取完成微秒、逐帧处理微秒；schema 为 2。六面标定成功后写入本板 NVS；日志、陀螺启动校正和实验记录保存在 RAM，断电丢失。导航按钮不驱动舵机；独立的五号舵机按钮仅驱动 S4。需人工保证启动静置、记录初速为零；没有自动零速更新。联调时 Wi-Fi 关闭省电，状态接口使用 TCP_NODELAY；CSV 在核心 0 的独立后台任务中按约 8 KiB 分块发送，并在该连接上暂时启用 TCP 合并。下载期间仍可查询状态，记录受到锁定，不能开始校正、重新记录或重复下载。后续自主运行需重新评估通信功耗与温漂。

只读观察不要求主板静止，可在项目根目录运行：

```powershell
& "$env:USERPROFILE\.codex\tmp\octopus-hover-env\Scripts\python.exe" -X utf8 firmware/controller/tools/capture_timebase_trace.py --url http://172.20.10.11 --seconds 120 --output <新的观察文件.json>
```

0.4.7 本次观察中，约 4 Hz 的时基快照发布耗时为 22–33 μs，HTTP / 导航任务最小剩余栈为 2720 / 3048 B；HTTP 响应使用 12 KiB 堆缓冲。这些是该轮观测值，不是总 CPU 占用或最坏执行时间保证。

热点密码保存在工作区外的本机文件 `C:\Users\Sail\.cache\dumbo-controller\private\wifi_credentials.local.h`。构建脚本自动复制到英文构建副本；源码归档不含此文件。换电脑时按 `include/wifi_credentials.example.h` 重建私有配置；缺失配置时程序保留启动心跳，不尝试连接。编译后的 BIN/ELF 内含连接凭据，应作为本地开发产物保管。当前不支持在线更改热点，蓝牙配网属于下一阶段。

IP 由热点 DHCP 分配，重连后可能改变；`dumbo-controller` 目前只是 DHCP 主机名，没有实现 `.local` 名称发现。手机热点的客户端互访须以实测为准；同一 SSID 本身不构成通信成功证据。完整的无线维护设计和灌封前验收条件见 `WIRELESS_MAINTENANCE.md`。

## 下载与日志

本次主控枚举为 `COM9`；以后下载前仍需重新枚举。脚本拒绝蓝牙端口，esptool 会核对 ESP32-S3 芯片类型。

```powershell
# 快速编译并下载，调试阶段不自动备份 Flash
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action upload -Port COM9

# 查看 115200 日志，Ctrl+C 退出
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action monitor -Port COM9

# 需要时手动完整备份
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\dev.ps1 -Action backup -Port COM9
```

调试阶段默认直接编译、下载和验证，不执行完整 Flash 备份。只有显式执行 `-Action backup` 时才读取整片 Flash，存到 `C:\Users\Sail\.cache\dumbo-controller\flash-backups`。首次只接 USB、断开舵机负载。主板 USB 与电池并供条件见硬件说明。此节仅用于灌封前开发；灌封后的维护不能依靠 USB、BOOT 或有线串口。用户已确认灌封后仍能关断电源再上电。

USB JTAG 调试已配好 OpenOCD + GDB 入口，使用临时硬件断点停在 `app_main`，并将英文构建副本的源路径映射回本项目。仅在明确需要 USB 首次安装或恢复时使用相应任务烧录当前代码，再按 F5；调试配置不执行 `load`。2026-10-20 实测 OpenOCD 报 `LIBUSB_ERROR_NOT_FOUND`：MI_02 当前使用微软 WinUSB，但缺少设备接口 GUID，尚未验证断点。官方修复路径是安装 Espressif WinUSB 支持，当前进程没有管理员权限；串口下载与日志不受影响。参见下方官方 JTAG 文档。

## 后续开发顺序

1. 完成日常 Wi-Fi 网页联通；补齐蓝牙配网、独立无线维护固件、冷启动选择逻辑、OTA 回滚与故障注入测试，再考虑灌封。
2. ICM-45686：连续采样、时间戳和滤波配置已加入；继续六面/温度校准、机体系轴向检查、真实运动轨迹验收。不能把姿态或静置结果当作 60 秒 / 10 cm 位置精度。
3. INA3221 与电池 ADC：连续读取已加入；继续用同一测点与已知负载校准。已用直流供电完成第五路空载小行程，支路 8.256–8.304 V、采样峰值 0.308 A；ADC 与 INA 测点仍需分别校准，暂未应用修正。
4. 舵机：S4 已建立显式使能、脉宽限幅、慢速变化、指令时效和软件电流停发；从单路空载小行程验证，实际输出波形需仪器检查。
5. 姿态控制与仿真策略：对接现有仿真中的状态/动作定义，低层保护独立于策略与网络；仿真性能与实板控制效果分别验收。

可用 `-Action compiledb` 更新代码补全，数据库会自动映射回原始源码路径；`-Action menuconfig` 修改 SDK 设置，生成配置会复制回本目录供查看，需要长期保留的改动应同步回对应的 defaults 文件，N8R8 为 `sdkconfig.n8r8.defaults`；`-Action clean` 清理编译产物。请使用已配好的 VS Code 任务或本脚本构建，PlatformIO 扩展自带的 Build 按钮会直接编译中文目录。

## 官方资料

- [PlatformIO ESP-IDF 工程结构和管理方式](https://docs.platformio.org/en/latest/frameworks/espidf.html)
- [固定的平台版本及其 SDK 依赖](https://github.com/platformio/platform-espressif32/blob/v6.13.0/platform.json)
- [ESP-IDF 5.5.3 配置参考](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-reference/kconfig-reference.html)
- [微雪 ESP32-S3-Zero 说明](https://www.waveshare.com/wiki/ESP32-S3-Zero)
- [ESP-IDF 5.5.3 USB JTAG 驱动说明](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-guides/jtag-debugging/configure-builtin-jtag.html)
- [ESP-IDF 5.5.3 OTA 与回滚](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-reference/system/ota.html)
