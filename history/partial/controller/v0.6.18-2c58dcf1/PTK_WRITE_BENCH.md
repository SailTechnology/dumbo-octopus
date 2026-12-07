# 第五路参数写入、中点与运动测试

2026-10-29，候选固件 `0.6.12-n8r8`。**截至本说明生成时，新固件尚未上传，实际参数写入和动作测试尚未开始：电脑已切到校园网，保存的 `SaiPhone` 热点未出现在可见网络中。** 不把离线测试当作实板验收。

此前 `0.6.11` 的第五路整块读取已通过实测。写入前又取得一份原始 38 字节参数块，完整保存在 [original_parameters_before_any_write.json](../../outputs/ptk_servo5_write_20261029/original_parameters_before_any_write.json)，中点仍为 2048。

## 写入流程

新增 `POST /api/ptk-write`，只允许第五路 S4/GPIO8、115200 8N1。`/api/ptk` 继续只读。新接口不接受任意原始发送帧：

- `reapply`：重新写入当前完整参数块，读回两次比较。
- `neutral_cycle`：中点相对原值变化 -8..+8，零除外；读回两次，再自动写回原始块并读回两次确认。
- `gain_cycle`：增益只变化 ±1，读回后自动恢复完整原始块。
- `recover`：仅在本次启动保存了未恢复事务时，使用板内保存的原始块恢复。

每项要求主机先传入完整、校验正确的当前快照；板子重新读取两次，均与快照一致才发送写入。生成写帧时保留其他原始字节，仅改目标字段、写标志 `P[27].bit7` 和校验。写请求 38 字节，原厂写应答为 `80 80 80 80`；回显不算应答。即使没收到应答，也不会假定没有写入，仍执行恢复流程并报告结果。

未恢复时返回 `recovery_pending=true`；测试工具不再继续动作测试。恢复依赖供电和通信可用，突发断电时不能承诺自动写回。工具在任何写入前先将完整快照写到本地文件。

## 本轮保护设置

用户在当前读数约 8.424 V 时明确要求直接进行空载测试。因此仅第五路台架路径统一使用 4.8–8.6 V 的容差；没有修改电压、电流换算。0.60 A 过流限制、采样新鲜度检查、100–1500 ms 指令租期和失联停发保留。PWM 仍是第五路，初次 1500 μs；本轮动作序列仅使用 1480、1500、1520 μs，不扩大行程。

## 接板后的执行顺序

确认电脑与板子在 `SaiPhone` 热点，重新核对地址和设备身份 `ac276ed30abc`。通过 `tools/dev.ps1 -Action ota` 升级，并核对槽、ELF 哈希及启动确认。固件上电不自动发送写入或 PWM。

在项目根目录执行，地址以本次确认为准：

```powershell
$ptkPython = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
$ptkUrl = 'http://172.20.10.11'

# 原参数重写与整块读回。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_write.py --url $ptkUrl --action reapply --apply --output outputs/ptk_servo5_write_20261029/live_reapply.json

# 独立参数改动、读回和恢复。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_write.py --url $ptkUrl --action gain_cycle --delta 1 --apply --output outputs/ptk_servo5_write_20261029/live_gain_cycle.json

# 中点 2048 -> 2056 -> 2048，每次读回两次。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_write.py --url $ptkUrl --action neutral_cycle --delta 8 --apply --output outputs/ptk_servo5_write_20261029/live_neutral_plus.json

# 中点 2048 -> 2040 -> 2048。
& $ptkPython -X utf8 firmware/controller/tools/test_ptk_servo5_write.py --url $ptkUrl --action neutral_cycle --delta -8 --apply --output outputs/ptk_servo5_write_20261029/live_neutral_minus.json

# 只有参数恢复通过才做受限 PWM 及超时停发测试。
& $ptkPython -X utf8 firmware/controller/tools/test_servo5.py --url $ptkUrl --output outputs/ptk_servo5_write_20261029/live_pwm.json
```

省略 `--apply` 只保存当前参数快照及拟执行请求，不发送参数写入。工具不自动运行下一项；任何失败先检查保存结果，尤其是 `restored` 和 `recovery_pending`。结束再读取一次完整参数块，与原始备份比较。

机械中点变化、实际转动与异响需要目视或仪器证据；协议读回的是配置，不是当前轴角度。上板读写通过也不替代舵机真实断电后的持久化验证。

## 离线验证

[结果](../../outputs/ptk_servo5_write_20261029/offline_0612_final/offline_verification.json)包含生产 C 路径 652 项检查、原有 10 组只读客户端核验、14 组错误输出拒绝、6 组写入客户端核验和 3 份旧记录重放。覆盖过期快照拒绝、只允许 S4、小幅参数限制、写帧校验/回显、4 字节应答、写入无应答后恢复、读回不符后恢复、恢复失败标记和恢复请求。

这些使用合成串口响应，不计为实际参数写入或运动测试。
