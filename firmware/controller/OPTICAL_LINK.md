# 主控光回传离线记录

本模块通过 `navigation_pool_borrow/release` 独占原导航记录池，保存单眼、单象限原始采样、有效光包、IMU 和深度。必须明确选择眼和象限，不自动扫描。记录在 **PSRAM，断电丢失**，不是 Flash 持久存储；冻结后保持租约，直到明确释放。启动前检查启动镜像确认、OTA、光采样器启动及未暂停、未执行光标定；记录池拒绝现存导航记录及其他租用者。深度沿用现有配置，不自动调整频率。

## 父模块接入

- 在同一个串行 HTTP server 注册 `optical_link_http_register`。`start/stop/release` 必须由这个 handler 串行执行。OTA 入口通过 `optical_link_busy()` 拒绝正在进行或冻结未释放的会话；原导航池租约负责与其他录制互斥。
- 板端周期调用 `optical_link_tick(esp_timer_get_time())`；ADC 工作者在倒计时和记录期间调用 `optical_link_sampling_request`，返回 true 时即领取本代次并进入连续采样。真实切换和寄存器验证成功后以同一 generation 调用 `optical_link_sampler_ready(gen,true,"continuous_ready")`，再用真实原始值、读取完成时间、计数器和标志调用 `optical_link_raw`。必须只有一个 ADC 生产者调用解码器。
- 标志 bit 0 为 counter gap，bit 1 为 timing gap，bit 2 为 near rail。三者均原样记录及计数；任一标志会重置解码器，夹轨样本不参与解码。没有补样。
- 到时、stop 或 abort 后 request 返回 false。曾领取的采样器须恢复标准四象限配置，真实回读验证成功后调用 `optical_link_sampler_ready(gen,false,"standard_restored")`；恢复失败保留租约并重试。还未领取就停止时不需要恢复确认。错误 generation 的回调不影响会话。`optical_link_abort(reason)` 可由采样器或其他保护路径调用。
- 把 `navigation_frame_t` 和可用深度结果送入相应 IMU/depth 接口。IMU 行保持原 `pool_sample.c` 96 字节格式。时间基未就绪时该格式不保存 `fifo_read_us`，`board_us` 不能冒称有效映射；状态中的 `imu_unmapped` 和行 flags 保留该限制。深度缺席不会阻止记录。

## HTTP 协议

`GET /api/optical-link` 返回 `optical_link_v1` 状态、设备/启动/会话身份、配置、各数据条数及溢出数、采样标志、解码器累计计数、实测平均采样率、最后一个有效包及 ADC 恢复状态。`sampler_restored=true` 在从未领取时表示不需要恢复；在已领取时表示已确认恢复。`decoder_inflight=true` 时尚不能导出或释放。开始及结束时间使用板端单调微秒时钟，断 Wi-Fi 或关闭电脑不影响到时冻结；主循环 tick 仍须正常运行。

`POST` 使用 JSON，要求 `action`、`device_id`、`boot_id`、`session_id` 与当前状态一致。未知或重复字段、非有限数、类型错误及越界数值拒绝。`start` 必须提供 `eye`（0/1）和 `channel`（0..3）；可选 `delay_s`（默认 30，0..120）、`duration_s`（默认 60，1..60）、`bitrate`（25/50/100/125/250/500，默认 50）、`equalize`（默认 false）及 `min_amplitude_counts`（默认 64，有限正数）。`stop` 冻结但不释放；`release` 仅在冻结、解码结束且 ADC 确认恢复后释放。`release` 是破坏性操作，固件本身不会校验电脑存档；下方 CLI 会先检查存档。

`GET /api/optical-link?part=raw&device_id=...&boot_id=...&session_id=...&offset=0&limit=512` 可在冻结且解码结束后按行分页，`part` 为 `raw/packets/imu/depth`，limit 为 1..512，offset 必须小于对应行数。返回二进制和 `X-Optical-Link-Page: 1,device,boot,session,part,offset,count`；空表由 status 的 count=0 表示，不请求空页。HTTP 应答及冻结检查依赖同一 server 串行执行 release。

二进制均为小端：raw 为 `<QiBBBB`（16 字节，read_us/raw/eye/channel/counter/flags）；packets 为 `<QQffHHHBBB11s4x`（48 字节，接收起止 us、幅值、头部误差、未同步发送时钟 source_ms16、x/y 毫米、sequence/test/inverted、规范化 wire）；IMU 为 `<QQQII16f`（96 字节，顺序同 `pool_sample.c`）；depth 为 `<QIiiIII`（32 字节）。所有有效包通过 CRC，但并不意味着采样连续或所有包已接收。`source_ms16` 是未同步的发送端时钟，禁止直接用作 IMU 融合时间。测试包明确 `test=1`，不是真实动捕。

60 秒容量：126000×16=2,016,000 字节光数据；(60×848+2)×96=4,884,672 字节 IMU；(60×52+2)×32=99,904 字节深度；共 7,000,576 字节。以 7,327,008 字节池为例剩余空间可放 6,800 条 48 字节包；实际启动按真实返回容量计算并检查。超出各行容量会计数，光容量用尽会冻结；其余表溢出计数，不能视为全量成功。

## 地面站

运行 `python 地面站/optical_link.py --url http://设备地址 status`；省略子命令也只读状态。示例：

```
python 地面站/optical_link.py --url http://设备地址 start --eye 0 --channel 1 --delay-s 30 --duration-s 60
python 地面站/optical_link.py --url http://设备地址 download
python 地面站/optical_link.py --url http://设备地址 release --archive H:\Projects\小飞象章鱼仿生_光回传\outputs\optical_link\具体运行目录
```

先使用 50 bps、关闭 equalize 建立基线，再按实验条件尝试 500 bps 加 `--equalize`；参数可配置不代表对应硬件链路已经验证。start 成功后可退出电脑程序。download 新建 H 盘运行目录，逐页校验设备/启动/会话身份、偏移、条数与字节长度；保存 bin、CSV、metadata 和 `sha256.json`，再次检查本地文件长度与 SHA。CSV 坐标单位 cm，原始 wire 坐标单位 mm。`release --archive` 核对本地元数据身份、四个 bin 长度和 SHA 后才发 release；也可显式 stop。每次下载不会自动 release。SHA 为**本地保存完整性检查**，板端未提供内容哈希，因此不是板到电脑的端到端 SHA 验证。

## 离线验证和边界

主机测试直接编译生产 `optical_link.c` 与真实解码器，使用虚拟板端时钟、内存池和 HTTP 替身；生产 HTTP 输出分页再由真实 Python CLI 下载处理。覆盖启动与身份拒绝、倒计时停止、领取/恢复、60 秒 2100 SPS、50 Hz 深度、合成测试包、分页及存档校验。测试不连接设备；真实 ADC 模式切换、任务调度、ESP-IDF 构建和硬件/水下性能仍需集成验证。
