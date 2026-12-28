# V1 鳍腕定深 1.7.0 上板候选

[下载加密固件包](firmware/R66-1.7.0-n8r8-OTA.7z) · [对应源码](https://github.com/SailTechnology/dumbo-octopus/tree/95eb1e57455456cd64fae22adb5e3d1c924e46f8) · [池试流程](../../../../firmware/controller/docs/r66_wrist_assist.md)

| 项目 | 内容 |
| --- | --- |
| 目标 | 旧款 ESP32-S3-Zero N8R8，非 V2 或信标 |
| 应用镜像 | `dumbo_controller-1.7.0-n8r8.bin`，1,521,776 字节 |
| 固件版本 / 地面站版本 | `1.7.0-n8r8` / `1.7.0` |
| 镜像内编译时间 | 2026-12-27 01:36:53 |
| 源码提交 | `95eb1e57455456cd64fae22adb5e3d1c924e46f8` |
| 7z SHA-256 | `cfd5a6d2b09d6f7397e9324420271d4c9c6bc3c99b81397e67217b1e8e84a081` |
| BIN SHA-256 | `49f22284369114a66ec9f4d8c7d08d55715fdb8b4f017df2aec1944865923d0b` |
| ELF SHA-256 | `7fe5c487f4ff1b6d6ef304b3edaed07561ff93fde789a63c0360066b9df2cedb` |

该镜像使用本机联网与 OTA 配置，故只提供加密包。口令单独保管，不在仓库内。用 7-Zip 解包后核对 BIN 的 SHA-256；只将解密后的应用镜像用于对应设备的 OTA 流程，不能把 7z 作为固件上传，也不能当作整片 Flash 镜像。其他设备请使用各自的私有配置从源码构建。

此版本已做本机构建和离线验证，未执行实机升级或水池试验。上板前需核对设备、可回退版本、S2 方向、端点和鳍腕扫掠净空。
