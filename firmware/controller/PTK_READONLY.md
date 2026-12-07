# PTK 第五路只读通讯

后续写入、中点和 PWM 验收准备在 `0.6.12`，使用独立的受限接口；当前因热点不可见尚未上板实测，见 [写入测试说明](PTK_WRITE_BENCH.md)。

## 当前实测结果：0.6.11，2026-10-29

第五路 S4/GPIO8 已用 **115200、8N1** 读取完整 38 字节参数块并校验通过，连续三次回包逐字节一致。`0.6.11-n8r8` 已通过 OTA 上板、核对身份/槽/ELF 哈希并确认启动；默认格式改为已实测的 8N1。详见[实测结果](../../outputs/ptk_servo5_bench_20261029/测试结果.md)。

本次 8N2 对照解出 29 字节且产生 25 次帧错误；显式开启 `UART_INTR_FRAM_ERR` 后才正确记录这些错误。旧固件的零帧错误计数不作为格式正确的证据。`stop_bits` 可显式指定 1 或 2 用于对照；固件与测试工具默认均为 1。请求接口、白名单与只读范围保持不变。

当前这只舵机通过整块协议读取参数；AF `3D` 同会话试读仍只有回显，没有通过 AF 验收。继续调试默认使用 `--action block`。写入、持久化、实际位置反馈和运动控制未在本轮测试。

```powershell
& "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" -X utf8 firmware/controller/tools/test_ptk_servo5_readonly.py --url http://本次确认的IP --action block --output outputs/本次只读结果.json
```

## 历史：0.6.9 离线修正与原测试计划

2026-10-28。目标只限第五路 S4/GPIO8，设备身份 `ac276ed30abc`。本轮主板已断开，完成源码修改、离线回归和编译，**尚未 OTA，也未取得新版实板回包**。

## 已确认的问题与尚未确定的原因

0.6.8 每次 HTTP 读取都安装、删除 UART，结束后恢复 LEDC 停发状态并把信号线拉低，因此整块读取与 AF 读取被分成两个会话。

原厂 v2.1.3 在 `0x14000470A` 组出 `81 00 00 81`，`0x1400047BE` 调用 `Sleep(100)`，再创建 10 ms 的 AF 读取定时器。见[原始反汇编](../../outputs/ptk_protocol_20261028/evidence/binary_2/disassembly.txt)和[协议逆向说明](../../outputs/ptk_protocol_20261028/PTK电脑软件协议逆向说明.md)。该流程是实现依据，**尚不能证明目标舵机必须依赖这一顺序**。

旧实测整块读取共收 33 字节：完整请求回显 4 字节，其后以 `26` 开头的数据 29 字节。按已还原格式应为 38 字节，当前缺 9 字节，无法校验。AF `3D` 实测只有 10 字节请求回显。现有记录不能确定缺失发生在何处，也不能判定是接收软件、线路时序或舵机格式造成的。原始字节没有删除或补齐。

## 软件改动

- `session`：同一次 UART 安装和 GPIO 占用中，发整块请求、持续接收至少 100 ms，再发指定的白名单 AF 请求。中间不清缓存、不恢复 LEDC。
- `scan`：同一会话先发整块请求，再依次读 `38/3D/3F/50/51/52/53/54`。每次只等待一组 AF 响应；上一组无有效响应就停止，避免给下一寄存器错误配包。相比原厂定时发送，本实现要求收到完整回包并观察到 10 ms 接收安静期。
- 按当前请求匹配响应族，分别报告回显、残帧、坏校验、额外数据、重复回包及错误类型。保留合法 `81`。响应必须满足长度、类型、校验、无多余数据和无 UART 错误。
- RX FIFO 中断阈值为 8 字节，接收超时为 3 个符号；窗口结束再次排空驱动缓存，记录 FIFO/驱动剩余字节。API 依据 [ESP-IDF 5.5.3 UART 文档](https://docs.espressif.com/projects/esp-idf/en/v5.5.3/esp32s3/api-reference/peripherals/uart.html)。这是完整性与诊断改进，尚未证明它修复了那 9 字节。
- 每步保留原始 TX/RX、输出释放时间、接收块偏移/长度/观察时间及错误计数。`observed_us` 是任务读到接收块的时刻，相对会话开始计时；它不是逐字节线沿时间。

`GET /api/ptk` 返回 `schema=2`。`POST /api/ptk` 支持 `listen/block/af/session/scan`。组合读取示例：

```json
{"servo":4,"action":"session","reg":61,"window_ms":500}
```

`window_ms` 范围 50–1000，是单次响应窗口上限；组合读取的整块预读固定 100 ms。AF 完整响应且接收安静 10 ms 后可提前结束；窗口到期时最多延长 20 ms 收尾。最长九步扫描约 8.3 秒，客户端超时 15 秒。

组合请求顶层的 `response_valid/response_hex/reason` 描述最后执行的一步；全部步骤在 `steps` 中。`parameters_complete` 只在得到有效 38 字节整块，或同一轮八组 AF 响应均通过时为真。整块成功不等于 AF 成功；一组 AF 成功也不等于全参数读取完成。`accepted` 不能代替响应校验。

## 离线核验

[离线结果](../../outputs/ptk_servo5_software_20261028/offline_verification.json)包含 605 项固件 C 运行路径检查、8 组客户端核验、12 组错误输出拒绝检查及 3 份旧实测记录重放。覆盖同会话、单次清缓存、100 ms 预读、拆包与迟到尾部、合法 `81`、错误响应族、重复响应、AF 超时停止、UART 异常、有限缓存、供电/OTA 中止和引脚恢复。**无板、无舵机 I/O；合成回包不是实际参数。**

编译目标 `esp32s3_zero_n8r8`，版本 `0.6.9-n8r8`。OTA、上电不自动动作、原运动限制及电压/电流换算沿用原实现，相关文件 SHA-256 与修改前备份核对。本轮没有执行完整 Flash 备份、串口烧录、OTA 上传或硬件测试。

可重复执行离线核验：

```powershell
& "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" -X utf8 firmware/controller/tools/verify_ptk_readonly_offline.py --cc "$env:USERPROFILE\.codex\tmp\octopus-lbm-runtime\llvm-mingw-20261006-ucrt-x86_64\bin\clang.exe" --output-dir outputs/ptk_servo5_software_20261028
```

## 下次接板测试

重新确定当前 IP，核对 `/api/status` 与 `/api/ota` 的身份均为 `ac276ed30abc`。通过原有 `tools/dev.ps1 -Action ota` 升级，再核对版本、应用 ELF 哈希、目标槽和启动确认。新固件不会自动发送舵机命令。

在项目根目录执行下列命令，地址替换为本次确认值：

```powershell
$ptkPython = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
$ptkUrl = 'http://本次确认的IP'

# 先验证接口限制，连续抓取三次整块回包。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_readonly.py --url $ptkUrl --action block --repeat 3 --verify-guards --output outputs/ptk_servo5_software_20261028/live_block_repeat.json

# 再在同一会话做 block -> 100 ms -> AF 3D。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_readonly.py --url $ptkUrl --action session --reg 0x3d --output outputs/ptk_servo5_software_20261028/live_session_3d.json

# 仅在 AF 3D 已收到校验有效响应后，手动执行八组扫描。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_readonly.py --url $ptkUrl --action scan --output outputs/ptk_servo5_software_20261028/live_scan.json
```

仍只有回显或残帧时，根据分段数据、FIFO/错误记录继续定位，必要时同步抓信号线波形。写入调参与 PWM 运动属于后续独立验收。本轮没有开放原始命令或写寄存器接口，也没有改动 8.4 V 的 PWM 门限。
