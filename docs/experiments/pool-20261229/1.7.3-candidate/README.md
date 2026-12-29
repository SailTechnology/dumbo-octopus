# V1 鳍腕定深 1.7.3 网络抓取候选

这是旧款 ESP32-S3-Zero N8R8 的本地池试候选版本，包含自适应前级、九参数鳍网络、腕部辅助和 GRASP16 抓取演示。未执行 OTA、未上电、未完成水池验证。

## 文件与校验

- 加密固件包：[R66-1.7.3-n8r8-OTA.7z](firmware/R66-1.7.3-n8r8-OTA.7z)
- 解包后的应用镜像名称：dumbo_controller-1.7.3-n8r8.bin
- 固件版本：1.7.3-n8r8
- 镜像大小：1,548,400 bytes
- BIN SHA-256：68761878afe4a9e17594ef6e50dce69d9796dc5e4f5e1aa42937fb06dfc14550
- ELF SHA-256：8aafa9f00ca4d051951b4061aa1ca9f62cfb6afa17b461842155b7c42c44dff1
- 7z SHA-256：3732e9616f68b4690e1e16956e1719124277dc5ae609523bdf9f9c104cb86fd3
- 源码提交：bc36c75ecf1968aeca5030065095d729068c9b01

固件包使用 7z AES 加密，口令不写入仓库。解包后应先核对 BIN SHA-256、版本字段和目标设备，再进行任何 OTA 操作。这个包不是完整 Flash 镜像，不包含 bootloader、分区表或设备标定。

## 控制范围

- #10、#11、#15、#16 使用 r66-pilot9-adaptive-v1。
- 模型为 sq35-nine-v1，输入为目标力、力矩和腕态，输出九参数鳍步态。
- 新建腕助和抓取任务使用 2500 us 全展、500 us 全收。
- 抓取默认到位保持闭合；压力停滞只表示疑似接触，不表示已抓牢。
- 默认运行 60 秒仅提醒，必须人工急停并确认 PWM 已停。

对应说明见 [r66_wrist_assist.md](../../../../firmware/controller/docs/r66_wrist_assist.md)，对应任务包见 [water-grasp-16.json](../../../../地面站/examples/water-grasp-16.json)。
