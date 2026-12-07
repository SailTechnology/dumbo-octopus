# Zero N8R8 压力罐离线测试

2026-11-30，v1.1。按用户最新指定：**Zero 板直接承压，罐内自主记录，出罐后通过原有 Wi-Fi 热点读日志**。USB仅用于首次刷写和救援。
已完成源码、ESP-IDF 编译和日志解析器离线故障测试；尚未刷板、进行实机自检或压力试验。
这是独立试验板镜像，采用自己的分区表，不是章鱼主控 OTA 更新包。不要覆盖正在使用的主控板。

## 先看操作顺序

1. 核实样板确为 **Zero N8R8（8 MB Flash、8 MB Octal PSRAM）**。普通 Zero 的 4 MB / 2 MB 版本不能刷本镜像；固件不匹配可能在启动阶段就失败。
2. 将固件刷到专用样板后，使用**最终试验电源**供电，连接之前使用的2.4 GHz热点。固件编译时引用原控制器的本机私有凭据入口，不在源码或日志里写出密码。热点DHCP客户端名为 `zero-pressure`，地址以当次分配为准，不保证沿用原主板IP。
3. 常压先跑至少15分钟并实际完成一次Wi-Fi导出。保存旧数据后，在网页点“清除旧日志并开始新测试”，或执行下文Wi-Fi `start --erase-logs`。固件重启并开始，工具会检查新的启动ID和running状态。
4. 正式加压前保存 `anchor` 校时锚点与常压基线窗口，随后**一直保持供电**装入压力罐。罐内Wi-Fi断线不影响负载和本地记录；每5秒尝试重新连接。不要在测试开始后断电换电源。
5. 罐外记录上电、开始升压、每个压力平台、开始卸压、回常压和断电的时刻，同时记录压力单位、表压/绝压、液体介质和温度。程序没有压力传感器，不能自动给日志标注 MPa。
6. 回常压后取出，保持供电，等待重新连接原热点。先保存第二个 `anchor`，比较同一启动区间的累计计时偏差，再通过Wi-Fi `dump` 停止并导出日志。
7. 若期间已经断电，重新上电会追加恢复记录，保留原日志并停止负载；仍能Wi-Fi导出，但**前后锚点不能用于全程计时比较**。晶振与两路RC的罐内相对计数仍保留在之前的日志中。
8. **成功保存并检查旧日志前不要再次执行 prepare，不要重新刷写或擦除 Flash。**

USB救援仅在板面/接口清洁干燥后进行，并正确处理外部供电与USB5 V隔离。

## 不加硬件的时钟自检

S3主晶振名义40 MHz，另有片内约136 kHz RC_SLOW与17.5 MHz RC_FAST。每5秒调用冻结IDF版本的 `rtc_clk_cal_internal`，先数1024个RC_SLOW周期内的晶振周期数，再数1024个RC_FAST/256周期内的晶振周期数，另存RTC原始计数和时钟源。**不改RC调谐值、不调整系统时钟、不把晶振校准过的RTC秒数当独立标准。** 两路窗口是先后测量，不是严格同时。

记原始计数为Cs和Cf，则记录三组比例：`晶振/慢RC=Cs/1024`、`晶振/(快RC/256)=Cf/1024`、`快RC/慢RC=256*Cs/Cf`。第三组由前两组导出，不是第三份独立测量。

| 观测现象 | 能支持的判断 |
|---|---|
| 晶振对两路RC的比值同向改变，RC间比例较稳定 | 晶振相对RC发生变化的嫌疑增加；也可能两路RC共同受温度/供电/压力影响 |
| 两路RC彼此比例也明显变动 | RC至少有一路发生相对变化，不能把全部变化归于晶振 |
| 三个比例均稳定 | 没发现相对频率变化；所有时钟同倍率漂移仍不可见 |
| Wi-Fi前后锚点与电脑时间存在累计差 | 可支持本次连续区间相对电脑的平均频率变化；不能重建每个压力平台 |

这些观测适合筛查、定位异常，不是“晶振绝对ppm精度自证”。可分辨阈值取决于常压重复数据、温度/供电变化和压力下RC稳定性，当前没有实测，不承诺10 ppm或100 ppm检出能力。计数分辨率不等于测量准确度。温度传感器也只作辅助记录，当前没有温度补偿模型。

## Wi-Fi 操作（主要入口）

首次刷写后让样板接入原热点，查看其DHCP地址，在浏览器打开该地址即可查看状态、停止、下载或清日志开始。Wi-Fi初始化失败会保留USB救援；页面及实际连通性尚待实机验证。

```powershell
$root = 'H:\Projects\小飞象章鱼仿生\firmware\pressure_test_s3_n8r8'
$py = 'C:\Users\Sail\.platformio\penv\Scripts\python.exe'
$url = 'http://172.20.10.11' # 示例，替换成此次Zero实际地址
$data = 'H:\Projects\小飞象章鱼仿生\实验数据\Zero耐压\样板01'
& $py "$root\tools\wifi_log.py" --url $url status
& $py "$root\tools\wifi_log.py" --url $url start --erase-logs
# 确认已完成重启、running=true；正式入罐前采集
& $py "$root\tools\wifi_log.py" --url $url anchor --out "$data\before.json"
# 全程不断电，同一台电脑不重启；出罐重连后、任何重启或清日志前采集
& $py "$root\tools\wifi_log.py" --url $url anchor --out "$data\after.json"
& $py "$root\tools\wifi_log.py" compare "$data\before.json" "$data\after.json" --out "$data\clock_comparison.json"
& $py "$root\tools\wifi_log.py" --url $url dump --out "$data\log01"
```

每个anchor请求20次，保存全部样本并选择最小往返时间；比较使用电脑单调时钟，不向ESP写入时间。网络往返造成的不确定区间随结果给出，**不包含电脑自身频率误差**。同板、同启动ID、同电脑及其连续启动必须满足。两端网络校时属于补充的外部对照，不冒充完全自证。

若确认出罐人为断电再读取，可给Wi-Fi dump加 `--expected-retrieval-power-cycle`，但不能因此进行跨重启的锚点比较。

对RC数据做相对基线统计，必须用操作记录选定真正的常压稳定窗口，以下120～600秒只是命令示例：

```powershell
& $py "$root\tools\wifi_log.py" ratios "$data\log01\testlog.bin" --baseline-start-s 120 --baseline-end-s 600 --out "$data\clock_ratios.json"
```

`records.csv`含每条原始计数、三组比值；`clock_ratios.json`给基线中位数、MAD和全记录最大/最小相对变化，不擅自将比值变化判为晶振绝对ppm错误。

## 测什么

| 项目 | 本版实现 | 范围 |
|---|---|---|
| 双核 | 240 MHz，双核分别重复固定整数向量与精确可表示的浮点求和，独立错误计数 | 主动让出调度，属于持续负载，不保证 100% CPU 占用 |
| PSRAM | 从 8 MB 中独占分配 6 MiB，80 MHz Octal；整块写完后再整块读回 | 六种模式：全0、全1、AA、55、地址相关伪随机、反码；不是8 MB全容量认证 |
| 内部 SRAM | 独占 64 KiB，同样六种模式 | 不覆盖正在运行的栈、代码和所有内部RAM |
| Flash | 独立 1 MiB scratch 区，每分钟轮换一个4 KiB扇区，擦除校验、写入回读、上次数据延迟回读 | 不擦写程序和NVS；不是整片8 MB全地址测试 |
| 记录 | 独立 4 MiB 日志区，每5秒一条256字节记录，CRC32、写后回读 | 记录累计错误、每轮耗时、测试进度、堆空间、芯片内部温度、设备MAC、固件ELF SHA256 |
| 重启 | 启动原因、独立启动ID；旧日志存在时停止续跑 | 成功进入应用才可写恢复记录；启动前失败没有应用记录 |
| 运行时长 | 默认6小时，到时停止负载并写结束记录 | 到时不切断电源；时长从测试启动算，不从升压算 |

全部记录按追加方式写入，不自动循环覆盖。6小时约4320条周期记录，约1.1 MB；4 MiB约能容纳22.7小时的5秒记录，但本版仍在6小时停止。出现日志写入故障、任务停滞、堆损坏或空间不足时停止测试；运算/存储数据不匹配会累计错误并继续采样。错误计数不因下一轮成功而清零。

Wi-Fi保持连接/重连，会引入相应负载，但未实现RF性能专项验收。没有ADC电压/电流测量、舵机/LED输出或I2C/SPI/UART外设回环。原有控制器固件与OTA代码未修改。

## 首次刷写与USB备用操作

以下在 PowerShell 运行，`COM7` 必须换成本次实际样板的端口。所有输出默认直接放 H:。

```powershell
$root = 'H:\Projects\小飞象章鱼仿生\firmware\pressure_test_s3_n8r8'
$py = 'C:\Users\Sail\.platformio\penv\Scripts\python.exe'
$esptool = 'C:\Users\Sail\.platformio\packages\tool-esptoolpy\esptool.py'
& $py -m serial.tools.list_ports
```

**首次刷写仅针对专用测试板**（会替换该板 bootloader、分区表和应用，不是原主控的 OTA 升级）。按住 BOOT 后连接 USB，使其进入下载模式。先 `flash_id` 核对 Flash 是8 MB；PSRAM8 MB由固件启动时检查，不由 `flash_id` 证明。

```powershell
& $py $esptool --chip esp32s3 --port COM7 flash_id
& $py $esptool --chip esp32s3 --port COM7 --baud 460800 write_flash --flash_mode qio --flash_freq 80m --flash_size 8MB 0x0 "$root\release\bootloader.bin" 0x8000 "$root\release\partitions.bin" 0x10000 "$root\release\firmware.bin"
```

如刷写后仍停留下载模式，松开 BOOT、断电重上电；应用端口可能改变，重新查看端口。上传命令不擦整片，旧日志位置若已有数据则进入保护读取状态，必须在准备新测试时明确清除。

**查看状态与准备新测试**：

```powershell
& $py "$root\tools\read_log.py" status --port COM7
& $py "$root\tools\read_log.py" prepare --port COM7 --erase-logs
```

prepare 会删除旧测试日志，设置“下次上电开始”，不立刻重启。收到确认后拔USB，再用试验电源上电。若要预先验证准备成功，可在拔USB之前再次查询 status（应为 running=0、slots=1）；这时无需再次断电试跑，否则已开始本次测试。

**出罐导出**：下面第二个参数只适用于你确认确实在出罐后主动断电并重新上电读取的情况。它不会豁免 brownout、看门狗、崩溃或错误计数。

```powershell
& $py "$root\tools\read_log.py" dump --port COM7 --out 'H:\Projects\小飞象章鱼仿生\实验数据\Zero耐压\样板01_循环01' --expected-retrieval-power-cycle
```

目录里生成 `testlog.bin`（原始证据）、`records.csv`（逐条数据）、`summary.json`（校验结果）。工具不覆盖已有同名文件；每次导出使用新目录。导出失败保留部分二进制，重新导出到新目录；没有 END 校验成功的部分文件不代表完整试验。

返回码0：已记录区间未检测到错误；2：检测到故障；3：证据不完整。**这些结论都不是耐压等级认证。** 例如不足6小时就断电，会没有正常结束标记，工具保守报告“证据不完整”，但断电前的有效记录仍可分析。

**固件编译**：

```powershell
& "$root\tools\build.ps1"
```

权威源码位于本项目目录；英文构建副本在 `H:\Temp\Codex\esp32-pressure\source`，构建产物在 `H:\Cache\esp32-pressure\build\zero_n8r8`。重新构建后，应核对测试结果再将3个 `.bin` 更新到 `release`，并更新其 SHA256 清单；不要直接编辑构建副本。

## 压完不能启动时

先保存板子的物理状态，不要刷空、格式化或反复清日志。如果 CPU/USB ROM 和 Flash 尚可访问，可按住 BOOT 进入 ROM 下载模式，**只读**日志分区：

```powershell
& $py $esptool --chip esp32s3 --port COM7 --baud 115200 --no-stub read_flash 0x400000 0x400000 'H:\Projects\小飞象章鱼仿生\实验数据\Zero耐压\样板01_raw_partition.bin'
& $py "$root\tools\read_log.py" analyze 'H:\Projects\小飞象章鱼仿生\实验数据\Zero耐压\样板01_raw_partition.bin' --out 'H:\Projects\小飞象章鱼仿生\实验数据\Zero耐压\样板01_恢复解析'
```

先建好目标父目录；如果目标原始文件已存在，换新文件名，避免esptool覆盖旧证据。此路径不依赖应用成功初始化PSRAM，仍依赖芯片ROM、USB、Flash和供电。芯片或Flash硬件彻底损坏时，板载日志可能无法取回。本方案没有罐外冗余日志，无法保证样板毁坏后仍可定位失效压力。

## 怎样做对照才有解释力

- **保持同一供电、介质、封装和负载做常压基线**，再进入压力罐。直接压板测到的是整个Zero样板（芯片、存储、电源器件、晶振、焊接和封装）的综合表现，不是单独硅片的耐压值。
- 若介质为水，未绝缘板直接带电浸水会把漏电/短路与压力效应混在一起。要测直接承压电子板，可采用与试验设备兼容的绝缘介质和可传压封装；具体材料由实际罐体介质、压力和兼容性决定。常压密封刚性盒不能代表板本身直接承压。不要临时自制带气高压容器。
- 供电若无穿舱线，必须解决罐内电源本身的耐压/隔离；普通电池和电源模块不能默认直接承压。优先复用实验室已有的合格供电方案。Zero 5V/3V3都不能接2S电池的8.4 V。
- 压力过程由实验室操作人员按罐体额定值执行。建议实验设计为“常压基线 → 分级升压并稳定停留 → 目标压力停留 → 分级卸压 → 常压复测”；最高压力、升降压速率和停留时间须在知道目标压力、介质、样板供电后确定，程序不控制压力罐。
- 算力耗时与主晶振存在同源关系，仍须与RC比例和外部锚点分开解释。压力时刻与板载秒数对应仅作近似定位，不能得到未经校准的精确失效压力。晶振完全停振时，CPU可能无法写最后故障记录。
- 内部温度只用于看趋势，不等于水/油温，也不替代独立温度记录。样板压完重新启动成功也不代表加压过程中一直正常。
- 先用1块做方法验证；同型号的多块独立样板、重复压力循环、回常压后功能复验才能增加可信度。记录每块样板标识、批次、封装和压力循环次数。

## 资料依据

- [ESP-IDF 5.5.3 S3时钟树](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-reference/peripherals/clk_tree.html)：列出40 MHz晶振及两路内部RC，并明确RC通常更易受环境影响。
- [ESP-IDF 5.5.3 rtc_time.c官方源码](https://github.com/espressif/esp-idf/blob/v5.5.3/components/esp_hw_support/port/esp32s3/rtc_time.c)：硬件计数XTAL周期与RC周期的比值；本版保留原始计数，不用标称晶振频率伪造独立秒基准。

- [Waveshare Zero 官方资料](https://docs.waveshare.com/ESP32-S3-Zero)：同一页面列有普通Zero和N8R8，页面部分说明仍针对4 MB/2 MB版本，因此须以样板型号和实测容量为准；USB为芯片原生接口。
- [Espressif 内部温度传感器说明](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/temp_sensor.html)：内部温度传感器主要反映硅片温度变化，不宜当环境温度计。
- [Kampmann等，Hybrid Pressure-Tolerant Electronics](https://www.researchgate.net/profile/Johannes-Lemburg/publication/232316818_Hybrid_Pressure-Tolerant_Electronics/links/0046351962580d3186000000/Hybrid-Pressure-Tolerant-Electronics.pdf)：压力电子学实验关注振荡器封装、输出波形与加压后结构变化；其样品结果不能推定本Zero板的耐压等级。此项目采用现有验证思路，不主张提出新的耐压检测方法。

尚待补充：实际最高压力（MPa及表压/绝压）、罐内介质、供电方式、样板实物型号、预计总试验时长。当前6小时只是固件默认值，并非试验规程。
