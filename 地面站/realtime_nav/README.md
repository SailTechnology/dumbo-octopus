# 1.1.4 实时定位

主板提供原始 IMU、双眼 ADC 和压力，地面站的独立进程完成解调与融合。`/gcs/api/navigation` 与“实时定位”页面共用一个会话；切换页面不重复采集。位置、轨迹、高度输出单位为 cm，内部计算单位保持原算法定义。

## 使用

在现有地面站关闭后，运行 `地面站/start.ps1 -Page navigation`。如需替换正在运行的旧版，用 `-Restart`；这会退出旧地面站。连接主板后显式点击开始。新 boot 没有冻结航向时，需勾选实验启动航向选项；其结果仍标记实验候选。改变安装、灯位或水位后，需要核对或更新对应标定，不能仅修改页面布置就复用旧绝对坐标。

Windows 数值进程默认使用 `H:/Runtimes/plane-capture-py312/python.exe`，可通过环境变量 `DUMBO_NAV_PYTHON` 指定另一 Python。依赖版本见 `requirements.txt`。普通地面站启动不自动启动该数值进程。本轮未制作或验证 Mac 运行包。

每次会话保存到项目 `outputs/定位集成_1.1.4_20261204/live_sessions/`，包括原始输入、输出、设备/boot/会话身份和错误日志。显示图超过 6000 点后抽稀，保留首尾、整个会话跨度以及断线语义；日志保留完整输出。

## 模块

- `capture.py`：只读采集，光眼复用 BoardSession；IMU 和压力使用各自连接与板端时钟。
- `worker.py`、`service.py`：进程隔离、有界队列、启停清理、身份校验和超时处理。
- `algorithm/frontend.py`、`demodulation.py`、`angles.py`：0.5 s 光窗、0.25 s 更新，I/Q 协方差公共相位和冻结角度标定；缓存模型网格、插值器与支持域。
- `algorithm/navigation.py`、`kernel.py`：光学/IMU/压力因果融合，有限历史缓存、质量判定与已到达 IMU 的前向传播。
- `algorithm/startup.py`、`startup_worker.py`：独立进程中的未知航向候选求解。
- `algorithm/data/`、`manifest.json`：随代码交付的标定、数值常量及来源 SHA256。生产进程不导入研究目录、不读取历史记录、不执行训练。每次预热和新建会话校验清单。

数值源由原实时实现提取并保留来源指纹；原研究文件不改写。`manifest.json` 的 `files` 描述本包文件，`source_sha256` 仅用于追溯，不是运行依赖。维护算法时须重做原始记录对照并更新包文件清单，不能在启动时自动接受改动后的哈希。保留了历史浮点 CSV 舍入边界，以免重构改变迭代求解输入。

## 输出边界

光学校正为 4 Hz，窗间按已到达 IMU 传播；发布较快不等于新增了光学测量。输入积压超 350 ms、输出超 500 ms 或身份/时序异常时失效；过期坐标清空，显式重新开始后建立新会话。

`TRACKING` 表示当前传感器支持条件满足。`control_eligible` 和 `motion_test_ready` 保持 false；本模块不下发运动指令。模型仍对应已记录的 7 mm 光眼与水池几何，不能套用到不同孔径。软件等价测试不提供新的定位精度或水下闭环资格。
