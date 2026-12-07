# 独立ESP32光学信标的地面站联动接口

独立R8固件现已在[firmware/beacon](../../../beacon/README.md)实现此协议，并提供十路配置、限时编码运行、辨认、关闭和OTA。2026-10-29已完成N8R8设备`ac276ed30be0`的USB首次安装、真实Wi-Fi OTA和GPIO空载检查，本次地址为`http://172.20.10.13/`；灯头实测另行记录。热点SSID/密码与OTA凭据放工作区外，不放进浏览器工程文件。UI登记IP、设备ID、各灯频率与场地坐标。

所有请求HTTP JSON，短连接。客户端不重发POST；5秒辨认有设备端租约，不能依赖浏览器关闭时发送停止。固件应上电默认关闭外部功率灯输出，保持自身OTA/镜像校验/启动确认机制，实际部署前按信标工程约束另做审查。

## 1. 身份：GET /api/status

```json
{"device_id":"实际设备的稳定ID","version":"实际固件版本"}
```

首次手动核对后保存ID，后续与登记值不符会拒绝控制。核对动作本身不会点灯。

## 2. 能力与应用状态：GET /api/beacons

```json
{
  "protocol":"dumbo_beacons_v1",
  "device_id":"与status相同的稳定ID",
  "server_time_us":12345678,
  "applied_command_id":0,
  "active":false,
  "channels":[
    {"channel":1,"frequency_hz":8.0,"enabled":false,"phase_start_us":0}
  ]
}
```

当前客户端要求 `protocol` 和设备ID一致才启用控制按钮。建议响应补充各通道实际输出、故障、租约剩余、支持的频率/强度边界；频率信息需与实际生成波形一致。最多10路是当前R8硬件边界，不是十个频率同时可识别的实测结论。

## 3. 明确执行限时辨认：POST /api/beacons

```json
{"action":"identify","channel":1,"lease_ms":5000}
```

此动作应仅辨认指定通道，保持设备已验证的电流/占空比限制，并在5秒租约到期后恢复原工作状态。响应为：

```json
{"accepted":true,"command_id":42}
```

设备真正应用后，GET返回 `applied_command_id:42`。地面站同时核对身份和应用ID；接收命令不能伪装为输出已生效。应避免只在HTTP任务里设变量就宣称应用完成。

## 4. 关闭输出：POST /api/beacons

```json
{"action":"off","channel":1,"lease_ms":5000}
```

当前页面“关闭信标输出”要求固件关闭全部外部信标通道，`channel`只是兼容固定请求字段。正常编码设置由地面站明确的“按表配置并运行”操作下发；自动搜索、跨板网络对时和OTA不由地面站自动执行。

## 当前工程来源

- 原工程：`E:/lceda-pro/Project/水下光学信标.eprj2`。
- 当前核对用网表：项目 `硬件设计/检查记录/2026-10-22_原理图同步与焊接标注R8/R8_main-sch_netlist.json`。
- ESP32-S3-Zero U2：PWM01～PWM10对应GPIO4～13。R8母版十路栅极、100k上拉、MOS源极接地和漏极到接口3脚已逐路核对：GPIO高灭灯，GPIO低亮灯；实物波形仍待检查。
- 2026-10-24补齐独立固件和离线测试；2026-10-29完成上述设备首次烧录、实物成功OTA和GPIO空载控制检查。既有波形解调测试仍为离线夹具，不代表真实光学接收联动已通过。

## 扩展控制

独立信标网页和地面站均支持频率/占空比配置与限时编码运行，`configure`/`start`请求见固件README。地面站`POST /api/station/beacon/control`支持`identify`、`off`、`run`；`run`只使用已保存场地表，依次执行off→configure→配置回读→start→运行回读，不自动重发POST。任一步失败会阻止继续启动并尝试关闭；全局关闭可取消等待配置的启动操作。

`POST /api/station/connect`接收`board_url`、`beacon_url`、`beacon_device_id`，并行核对主板与信标，返回分别的连接结果；其中一端失败不会隐藏另一端成功。`GET /api/station/beacon`只更新已登记设备状态，不自动绑定未知身份或开启灯光。

网页加载或登记设备不会自动启动编码。R8没有灯电流或温度回读，设备的“已应用”只确认GPIO已写入。接收端不将信标本地phase_start_us直接当作ADC时钟，两端真实光学链路需随后联调。
