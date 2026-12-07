# R8水下光学信标固件

独立ESP-IDF工程，控制R8主板十路AL8860灯头。默认板型为Waveshare ESP32-S3-Zero **FH4R2 / 4 MB**，另有N8R8 / 8 MB配置。固件项目名`dumbo_beacon`，与机器人主控`dumbo_controller`分开。2026-10-29已完成一块N8R8实物的USB首次安装、真实Wi-Fi OTA和USB供电空载控制检查；灯头电流、光学波形、温升、水下与压力验证另计。

## 当前已安装设备

- 稳定设备ID：`ac276ed30be0`，ESP32-S3-PICO-1，Flash/PSRAM均为8 MB；必须选择`esp32s3_zero_n8r8`，不能沿用脚本默认的4 MB板型。
- 本次USB端口`COM14`，本次局域网地址`http://172.20.10.13/`；重插或DHCP重新分配后应重新确认，不能仅凭端口/IP认定设备身份。
- 当前已安装`1.0.1-n8r8`。首次1.0.0实物OTA从`ota_0`切换至`ota_1`；带状态灯的1.0.1再从`ota_1`升级至`ota_0`，均核对同一设备、目标槽、ELF哈希、`image_state=2`和`boot_confirmed=true`。用户已确认板载绿色心跳及H1灯头5秒辨认后熄灭；未人为制造失败启动验证回滚。
- 十路独占辨认、GPIO锁存器两态、租约到期关闭、单路20 Hz/双路8与13 Hz配置、辨认后原相位恢复、运行中拒绝改表及非法命令拦截已在该设备通过。频率和占空比仍是配置值，未用示波器或光电接收器测量。
- 记录：项目`outputs/beacon_bringup_20261029/`；空载检查结束时所有通道均关闭且配置禁用。后续实灯结果以该目录的调试记录为准。

在本目录执行本设备日常无线升级：

```powershell
.\tools\dev.ps1 -Action ota -BoardEnv esp32s3_zero_n8r8 -Url http://172.20.10.13 -DeviceId ac276ed30be0
```

## 功能和操作

- 上电十路功率灯全部关闭，不自动恢复亮灯。网页加载、刷新或填表不点灯。
- 同一个2 kHz GPTimer计算十路方波，用一次GPIO寄存器写入同步更新；按实际微秒间隔积累相位。边沿以500 µs节拍更新，实机抖动尚未测量。
- 每通道1～100 Hz，频率配置分辨率0.001 Hz，亮灯占空比5～50%。配置仅保存在RAM。
- 网页提供单灯20 Hz、双灯8/13 Hz填表，以及十路自定义配置。点击“按表配置并运行”才关闭旧输出、配置和启动。
- 编码运行默认60秒，最多3600秒设备端租约；关闭网页不会自动续时，到期关灯。
- 辨认仅使所选灯头按2 Hz、25%占空比闪烁，最多5秒；到期恢复原运行配置与相位。原来关闭或原运行租约已到期，则恢复关闭。
- 全局关闭、Wi-Fi断线、OTA和正常重启会关闭输出。重新联网不自动续亮。运行中定时中断间隔超过2 ms会锁定关灯，需明确发`off`后才能再启动；只能在中断恢复时执行，不能替代硬件看门狗。

### 板载状态指示灯（1.0.1起）

模块GPIO21的RGB指示灯使用与机器人主板相同的RMT时序和RGB顺序，最高单色亮度40%。它与H1～H10功率输出分开，不承担光学信标编码。

| 显示 | 含义 |
|---|---|
| 蓝色常亮约1.5秒 | 应用启动；此前的ROM/bootloader阶段不作灯光保证 |
| 黄色呼吸 | 等待连接配置好的Wi-Fi |
| 黄色快闪 | 曾经联网，随后断线 |
| 蓝色慢闪 | 已联网，等待启动检查确认 |
| 绿色心跳，每2秒亮约0.3秒 | 联网、启动确认完成，功率输出关闭 |
| 青色闪烁 | 正在辨认灯头或编码运行 |
| 紫色快闪 | OTA正在处理 |
| 红色双闪 | 定时器不健康或发生间隙锁定故障 |

GET `/api/status`的`status_leds`提供驱动状态、发送计数、错误计数和最后发送的RGB值。驱动初始化或发送失败不会阻断OTA恢复；软件发送成功也不能证明灯珠实际发光或实物色序正确。

首次启动从串口日志取得IP和12位`device_id`，浏览器打开`http://实际信标IP/`。页面显示已应用配置和GPIO瞬态，参数表是待运行草稿。

双眼地面站入口为`firmware/controller/tools/optical_eye_viewer/start_station.cmd`。“设备与信标”提供统一双终端连接、5秒辨认、按场地表配置并限时运行和全局关闭，并让接收端使用同一份频率表。信标自身网页也保留独立控制；同时使用多个控制页时，以最新设备回读为准。

## 接线和极性

已逐路核对R8母版网表，并确认当前`E:/lceda-pro/Project/水下光学信标.eprj2`的SHA256与此前地面站检查相同；未修改EDA工程。

| 通道 / 主板口 | GPIO | 模块26P焊盘 |
|---|---:|---:|
| 1 / H1 | 4 | 7 |
| 2 / H2 | 5 | 8 |
| 3 / H3 | 6 | 9 |
| 4 / H4 | 7 | 10 |
| 5 / H5 | 8 | 11 |
| 6 / H6 | 9 | 12 |
| 7 / H7 | 10 | 13 |
| 8 / H8 | 11 | 14 |
| 9 / H9 | 12 | 15 |
| 10 / H10 | 13 | 16 |

主板H1～H10与灯头H12均为**1=+12 V、2=GND、3=CTRL**，1对1、2对2、3对3。按实际PCB标签和引脚号连接，不按观察方向猜左右。GPIO→1 kΩ→AO3400A栅极，栅极100 kΩ上拉3V3；MOS源极接地，漏极接CTRL。**GPIO高→MOS导通→CTRL低→灯灭；GPIO低→MOS截止→灯亮。** 初始化先装载十路高电平，再使能输出。

灯头R21=0.30 Ω，名义导通电流约333 mA；占空比只改变导通时间，不改变峰值。没有电流、电压或温度传感器，`output_on`/`gpio_high_mask`只表示软件和GPIO锁存器状态。CTRL断线可能常亮，软件停灯不等于切断12 V。USB供电跳线遵循R8硬件要求，不能将USB 5 V与底板降压直接并供。

## 编译和维护

在本目录执行，使用现有PlatformIO Core和ESP-IDF 5.5.3：

```powershell
.\tools\dev.ps1 -Action build
.\tools\dev.ps1 -Action build -BoardEnv esp32s3_zero_n8r8
```

源文件只修改本目录。脚本同步至`C:/Users/Sail/esp-projects/dumbo-beacon-build`，产物在`C:/Users/Sail/.cache/dumbo-beacon/build-ascii/对应环境/`，包括`firmware.bin`、`firmware.elf`、`bootloader.bin`和`partitions.bin`。

Wi-Fi/OTA头文件仅保存在`C:/Users/Sail/.cache/dumbo-beacon/private/`及英文构建副本。首次构建若信标尚无Wi-Fi头文件，复制工作区外已有机器人网络配置，并生成独立信标OTA令牌。换网络时改外部`wifi_credentials.local.h`中的`DUMBO_WIFI_SSID`/`DUMBO_WIFI_PASSWORD`，不改机器人原配置。编译镜像包含联网凭据，按设备维护文件管理。

首次USB安装先核对独立信标端口、MAC和Flash容量；脚本要求显式`-Port`和`-DeviceId`，并通过esptool读回MAC与容量。以下COM、IP、MAC为占位符：

```powershell
.\tools\dev.ps1 -Action ports
.\tools\dev.ps1 -Action upload -Port COM实际端口号 -DeviceId 12位实际MAC
.\tools\dev.ps1 -Action monitor -Port COM实际端口号
.\tools\dev.ps1 -Action ota -Url http://实际信标IP -DeviceId 12位实际MAC
```

N8R8需加`-BoardEnv esp32s3_zero_n8r8`。USB首次安装写入bootloader、分区表、初始otadata和应用，先按需要备份原内容；日常OTA只写非当前应用槽，不改NVS、bootloader或分区表。

两板型均保留`/api/ota`、Bearer凭据、设备ID、芯片/项目/板型、长度、SHA256和ESP镜像校验，升级期间锁定关灯。新镜像需定时器健康、HTTP已启动并联网后确认有效，60秒内不通过则尝试回滚。上传工具只有核对**同一设备、目标应用槽、版本、ELF哈希、有效镜像状态和启动确认**后才报告成功。N8R8实机成功OTA已验收；FH4R2实机OTA及故意失败启动的回滚试验尚未进行。

## HTTP接口

GET `/api/status`返回稳定MAC身份、版本、项目、板型和启动状态。GET `/api/beacons`返回`dumbo_beacons_v1`能力、已应用命令ID、十路状态/配置、相位起点、剩余租约及定时故障。GET `/api/ota`返回升级能力和当前槽。

POST `/api/beacons`使用`application/json`，最多4096字节。配置必须先停灯，支持部分通道更新；启用通道频率不可重复。未知字段、重复JSON键/通道、非法类型、越界和尾随内容均拒绝，不会部分应用配置。

```json
{"action":"configure","channels":[{"channel":1,"frequency_hz":8,"duty":0.5,"enabled":true},{"channel":2,"frequency_hz":13,"duty":0.5,"enabled":true}]}
```

```json
{"action":"start","lease_ms":60000}
```

```json
{"action":"identify","channel":1,"lease_ms":5000}
```

```json
{"action":"off"}
```

`off`关闭整机全部通道，兼容旧地面站附带`channel`字段的请求。成功响应包含`accepted:true`、`command_id`及`applied_command_id`，在ISR写入GPIO后返回，随后GET可核对。非法或状态冲突返回400/409；ISR确认超时会取消待执行命令并关灯，返回500。

频率/占空比是已量化的生成参数，不是仪器读数；`phase_start_us`是信标本地时钟，未与接收机或其他ESP32同步。

## 验证与边界

```powershell
python .\tools\verify_hardware.py
python .\tools\run_host_tests.py
node .\tests\test_web.cjs
python -m unittest discover -s .\tests -p test_*.py -v
```

C测试使用已有WSL `ArduPilot-4.6.2`的GCC，编译运行真实控制核心、JSON解析和cJSON，启用AddressSanitizer/UndefinedBehaviorSanitizer。可用`--distro`选择其他已有GCC的WSL。C生成的8/13 Hz波形经示例线性低通/交错采样模型送入现有解调器，验证数值兼容性；模型不作为实物传递函数或精度结论。

另有网页四组控制流程测试、OTA上传器四项校验测试，以及现有地面站16项协议/HTTP回归。日志、波形、解调结果和映射在项目`outputs/beacon_control_20261024/`。链接检查确认定时ISR和控制函数在IRAM、共享状态在内部DRAM，并启用GPTimer缓存关闭期间运行配置。

十路是物理控制容量，尚不能据此认定十频同时可识别；方波谐波、接收带宽、混叠和动态窗口需要逐路实测。先单灯20 Hz，再试8/13 Hz，按实测扩展。2026-10-29的GPIO空载检查与成功OTA不替代实物波形、断网、功率、温升、水下、灌封或压力测试。

实现参照[ESP-IDF GPTimer](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-reference/peripherals/gptimer.html)、[ESP-IDF OTA](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-reference/system/ota.html)和[AL8860原厂数据手册](https://www.diodes.com/datasheet/download/AL8860.pdf)。此项是既有硬件控制实现，不据此提出新的光学定位方法或创新性结论。


## 动捕光回传（N8R8）

光回传模式下板载状态灯青色快闪（断网脱机仍显示），只表示发射模式已启动，不代表接收成功；是否有正在发送的帧和数据是否过期以接口状态为准。

`GET /api/optical-link` 返回当前租约、速率、实际周期、序号、完成包数、数据过期及故障状态。
`POST /api/optical-link` 使用 JSON，所有命令必须携带与 `/api/status` 一致的 `device_id`。例如：

```json
{"action":"start","device_id":"替换为设备ID","channel":1,"bitrate":500,"mode":"test","offline":true,"lease_ms":120000,"expiry_ms":1000}
```

`mode` 为 `test` 或 `live`；支持 25、50、100、125、250、500 bit/s。`offline` 必须显式指定；true 才允许断网继续至租约到期。租约默认 120000 ms，上限 3600000 ms；live 的 `expiry_ms` 为 500–5000，默认 1000。低速包可能比过期时间长，live 数据过期会中止未完成包，需选择合适的过期时间和更新频率。发送周期为 max(200, 88000/bitrate+24) ms。

向 live 模式发送 `{"action":"update","device_id":"设备ID","source_ms16":123,"x_mm":1000,"y_mm":2000}`；接收确认表示更新已排入，实际坐标在包边界切换，`update_pending` 可回读。测量时间是源端 16 位毫秒，不是同步时间。停止使用 `{"action":"stop","device_id":"设备ID"}`；原 `/api/beacons` 的 `off` 也会停止光链路。上电不自动发射，test 包使用 D2 且数值为板上自测数据。此功能未经过硬件或水下验证。
