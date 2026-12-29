# 小飞象章鱼机器人源码

## 1.7.3-grasp3-n8r8 配套版本

[抓取 v3 加密固件与校验说明](docs/experiments/pool-20261229/1.7.3-grasp3/README.md) · [12 月 29 日试验记录](docs/experiments/pool-20261229/README.md)

本分支保存 2026 年 12 月 29 日已刷入整机的 [主控源码](firmware/controller) 和 [8883 地面站](地面站)。主板已确认 OTA 启动，未以此认定水下抓取成功。抓取 v3 默认停滞确认 100 ms，合拢 1200 ms，前段快速包覆，末段减速。确认时间受有效压力帧间隔和下沉速度限制。原任务包中的显式时长仍然生效。

macOS 使用 [启动地面站.command](启动地面站.command)，Windows 使用 [启动V1鳍腕池试.cmd](地面站/启动V1鳍腕池试.cmd)。地面站版本显示 1.7.3，请核对页面显示「主板支持抓取 v3」。上传任务与启动试验是两个独立步骤。

### 电源保护和腕助设置

本地固件 1.7.3-grasp3-n8r8 的五路电流只监测和记录。电源保护上电默认开启，停机后可在舵机调参页更改并应用。关闭后，低压和供电采样异常也只记录，不拦启动、不停机，解除已有低压锁定但不会自行恢复运动。请人工监控堵转和欠压，必要时停止并断电。自动找中仍使用独立的触碰检测。

#16 池底起浮的固定、无级腕助均可设置 1 至 15 整秒启动不应期，地面站默认 1 秒。从鱼鳍起拍开始计时，不含放置时间。S2 在此期间保持展开，鱼鳍继续定深，到期后再按深度和速度判定是否收腕。启动不应期不影响抓取任务及拍间恢复时间。原始协议未传 wrist_delay_s 时沿用旧时序。需保存试验数据时，启动前确认已开启运动日志，回收后先导出再重启。

## V1 自适应网络控制与抓取 v3

旧款 ESP32-S3-Zero N8R8，主控 `1.7.3-grasp3-n8r8` 配地面站 `1.7.3`。打开[启动V1鳍腕池试.cmd](地面站/启动V1鳍腕池试.cmd)，进入[池试控制](http://127.0.0.1:8883/#motion)。#10、#11、#15、#16 统一使用自适应前级和九参数鳍网络。腕部由前级管理，S2 行程指令作为腕态输入。地面站不会向无网络能力的旧板下发池试任务。

- [无级腕助](地面站/examples/water-wrist-variable-16.json)及[固定对照](地面站/examples/water-wrist-16.json)：从池底起浮至水面下 0.20 m。
- [抓取演示](地面站/examples/water-grasp-16.json)：展腕、双鳍主动下推、检测下沉停滞、快速包覆后减速收拢、保持上浮。默认到位不松开，可选自动慢放。压力判据不确认抓牢。
- [控制、验证与版本说明](firmware/controller/docs/r66_wrist_assist.md)：水面归零。本机按 **500 μs 展、2500 μs 收** 发指令。请在 8883 部署版地面站勾选「V1 抓取演示」，展开「接触判定」调整 9 项压力停滞参数，改动后重新上传。旧反向抓取包需重建。**60 秒只提醒，必须手动急停并确认 PWM 已停。**
- [历史版 1.7.3 加密固件包与校验说明](docs/experiments/pool-20261229/1.7.3-candidate/README.md)：固件版本 '1.7.3-n8r8'，对应本分支源码提交 'bc36c75'。未 OTA、未上电、未水池验证。

## 历史版本：1.7.2 无级收腕

该版没有九参数网络。下列旧版应配合其发布时的地面站、启动器和任务包，当前目录示例已更新到 1.7.3。

旧款 ESP32-S3-Zero N8R8 主控 `1.7.2-n8r8` 配地面站 `1.7.2`。用[启动V1鳍腕池试.cmd](地面站/启动V1鳍腕池试.cmd)进入池试控制。勾选「V1 池底起浮 · 鳍腕定深」和「无级收腕」或导入下列新任务。水面归零，目标为水面下 0.20 m。**默认 60 秒仅提醒，须手动急停并确认 PWM 已停。**

每拍开始前调节收腕时长和幅度，保持停留、复展时长不变。旧任务继续使用固定时序。仿真中小幅收腕更频繁，未证实上浮更快；无实机部署或水池验证。

- [已编译的 OTA 应用镜像（加密 7z）](docs/experiments/pool-20261229/1.7.2-candidate/firmware/R66-1.7.2-n8r8-OTA.7z) · [解包、校验和版本信息](docs/experiments/pool-20261229/1.7.2-candidate/README.md)
- [无级任务](地面站/examples/water-wrist-variable-16.json) · [固定对照](地面站/examples/water-wrist-16.json) · [控制说明与离线对照](firmware/controller/docs/r66_wrist_assist.md)

## V1 鳍腕定深 1.7.0（待池试）

旧款 ESP32-S3-Zero N8R8，主控 `1.7.0-n8r8` 配地面站 `1.7.0`。用[启动V1鳍腕池试.cmd](地面站/启动V1鳍腕池试.cmd)打开池试页面。水面归零，选择「V1 池底起浮 · 鳍腕定深」；目标为**水面下 0.20 m**。放置期间无 PWM，到达提醒时长不会自动停止，手动急停后核实输出。

- [已编译的 OTA 应用镜像（加密 7z）](docs/experiments/pool-20261227/1.7.0-candidate/firmware/R66-1.7.0-n8r8-OTA.7z) · [构建信息、解包和校验](docs/experiments/pool-20261227/1.7.0-candidate/README.md)
- [控制说明与仿真边界](firmware/controller/docs/r66_wrist_assist.md) · [池试任务示例](地面站/examples/water-wrist-16.json) · [地面站](地面站/)

## R66 机动控制 1.6.1（待池试）

主控 `1.6.1-n8r8` 配地面站 `1.6.1`。在池试控制中选择展腕、**定深锁航 #15**，勾选「机动优先（试验）」并核对主板回读。先在小角度双向扰动下确认回正方向、最大深差和恢复时间，再用**协同控制 #16** 检查前进位移。#11 和未勾选机动的任务保留原控制路径。遇到持续反向或深度快速偏离应停机，反向锁存只取消偏航和前推，不代替急停。

- 示例任务：[展腕 #15](地面站/examples/water-maneuver-15.json)、[展腕 #16](地面站/examples/water-maneuver-16.json)。示例为 30 g，按实物核对。
- 上板固件：[R66-1.6.1-n8r8-OTA.bin](docs/experiments/pool-20261221/1.6.1-candidate/firmware/R66-1.6.1-n8r8-OTA.bin)，SHA-256 `3eb02241f0afdd5057348b5d3aa26d430f807d078a695e0f85d078a2be1be3b6`。
- [1.6.1 机动候选说明](docs/experiments/pool-20261221/1.6.1-candidate/README.md)
- [1.5.0 池试原始记录](docs/experiments/pool-20261221/README.md)与[1.6.0 双鳍差速、CFD 和指令回放](docs/experiments/pool-20261221/1.6.0-candidate/双鳍差速核对.md)分开保存。候选使用共同拍频、拍内差速与受约束的力分配；裸鳍载荷和旧日志回放不能证明整机转速或航速提升。
- 在仓库根目录核对固件锚点：`python -B firmware/controller/tools/export_r66_maneuver.py docs/experiments/pool-20261221/1.6.0-candidate/firmware-anchors.json --check`。本次本机构建的应用镜像 SHA-256 为 `3dc0ea1651c1f78557df15270da5051db080fd815cf741242ba4b2e322ab8f04`，镜像及凭据不入库。

## 历史池试 1.3.0

主控 `1.3.0-n8r8` 配地面站 `1.3.0`，见[池边操作卡](R66_WATER_1220.md)。旧板需先升级一次；之后每轮从首页发参数，不重编译、不写安装标定。默认展腕定深锁航，放置 20 s、运行 60 s、最高 1.50 Hz。无需先做辨识，深差、升沉、倾角和航向误差用于分析抗扰，不作为常规池试停机条件。

Mac 如有现场改动，请保留原目录，在独立目录检出本分支。不要以覆盖本机源码、清除安装参数或重复下发动作排查故障。源码和离线回归不能证明主板未重启、舵机真实运动或水中纠偏方向正确。

本仓库管理主控固件、独立信标固件、压力测试固件和地面站。恢复提交时间为 2026-12-07；源版本和原位置另行登记，不伪造过去的 Git 提交时间。

- `firmware/controller/`：机器人主控；上电不自动运动，保留 Wi-Fi OTA。
- `firmware/beacon/`：独立 R8 信标；不得烧入主控。
- `firmware/pressure_test_s3_n8r8/`：独立压力测试工程。
- `地面站/`：桌面服务、网页、实时定位及下载工具。
- `history/partial/`：历史局部备份，不能当成可独立构建的完整版本。
- `docs/source-history.json`：每次恢复的来源、文件 SHA256、范围和完整性说明。

主分支保留导入后的 1.1.4 基线；动捕光回传的后续开发在 `codex/mocap-offline` 分支。标签表示保存了对应源码，不表示本轮重新构建或已刷入实物。原始试验数据、CFD、CAD 工程、生成物和含凭据的烧录镜像在本地工程中管理。

联网/OTA 私有头文件不提交。新电脑按各固件说明在工作区外提供凭据，运行 `tools/dev.ps1 -Action build`。研究模型和下载记录不能替代实物验证。

## Mac 调试

当前源码地面站可直接用 Mac 上的 Python 启动（无需运行 Windows 的 `start.ps1`）：

```sh
python3 -X utf8 地面站/app.py --port 8870 --page motion --no-browser
```

浏览器打开 `http://127.0.0.1:8870/#motion`。离线界面检查可额外传入 `--no-discovery`；连接主板时不要加该参数，并允许 macOS 本地网络访问。用户配置写入 `~/Library/Application Support/DumboGroundStation`，与 Windows 配置分开。

固件源代码也在本仓库。N8R8 固件需 PlatformIO / ESP-IDF 依赖及本机私密 `wifi_credentials.local.h`、`ota_credentials.local.h` 才能构建；这两个凭据文件不提交。`tools/dev.ps1` 是 Windows 构建/烧录辅助脚本，Mac 上不要运行它；Mac 构建及上板尚未在本项目中验证。源码编译不等于允许或完成烧录。

[按版本浏览源码](docs/版本索引.md) · [原主控使用说明](firmware/controller/README.md) · [地面站说明](地面站/README.md)

开发约定：主控、信标和地面站同仓管理；新增功能使用 `codex/` 分支。提交只描述本次实际变更，版本标签不移动。实机升级记录保留设备 ID、运行槽及 ELF 哈希，编译通过不等于实机通过。
