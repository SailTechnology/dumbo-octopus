# 小飞象章鱼机器人源码

## R66 池试 1.3.0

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
