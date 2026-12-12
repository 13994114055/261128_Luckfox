# Luckfox 硬件验证记录

> 专题说明（含历史进度）：当前状态与下一步统一见仓库 `docs/handoff_2026-12-10.md`，导航见 `docs/README.md`。旧状态、部署/控制命令不构成本次操作授权。

## 当前事实索引（2026-12-09）

先读`handoff_2026-12-10.md`。当前Pico Mini B RV1103/Buildroot2023.02.6，运行镜像在Flash `ubi0:rootfs`，不是TF；SD刷写属于历史。联合只读采集/快速静止诊断已完成，实飞闭环尚未通过。本日仅复跑主机测试，没有连接飞机，不能把最近CH5/6/7与模式记录当作此刻现场状态。

这份文档记录 Luckfox/RV1103 上位机的硬件事实和可复现实验。它只记录板级验证，不引入旧参考工程的控制逻辑或状态机。

## 记录规则

每次验证都写清楚：

1. 日期和操作者；
2. 板型号、芯片和系统版本；
3. SDK/toolchain 版本；
4. 接线、供电和设备节点；
5. 完整命令；
6. 原始输出或结果文件位置；
7. 判定：通过、失败或仍不确定。

“程序退出码为 0”只能证明命令正常结束，不能证明硬件输出正确。相机验证还必须检查帧计数、帧尺寸、格式和图像内容；串口验证还必须检查收发方向、波特率和协议帧。

## 项目规定硬件基线

本仓库先沿用 `drone` 参考工程已经使用的硬件组合，避免开发初期反复切换目标：

- 板型：Luckfox Pico Mini，RV1103；
- 摄像头：SC3336；
- 板端地址：`172.32.0.93`；
- 板端用户：`root`。

这些是项目规定值。每次真正连接新板时仍要做一次只读核验；核验失败时应先更新文档和脚本，再继续开发。

## 当前硬件信息（更新至 2026-12-08）

| 项目 | 当前记录 |
|---|---|
| SoC | RV1103（规定基线，待板端核验） |
| 板卡型号 | Luckfox Pico Mini B RV1103（已通过 SSH 登录提示和设备树/镜像信息交叉核验） |
| 系统镜像/内核 | 官网下载的分拆 SD 镜像；进入 `root@luckfox`，详细记录见 [board_bringup_sd_rndis.md](board_bringup_sd_rndis.md) |
| 启动介质 | MicroSD；7 个镜像段按 `sd_update.txt` 写入并完成 SHA256 回读 |
| 摄像头型号 | SC3336（规定基线，待板端核验） |
| 摄像头设备节点 | 待确认，先检查 `/dev/video0` |
| 飞控接口 | Luckfox UART4（`/dev/ttyS4`）↔ F722 UART2，115200、8N1；基础 MSP 查询已通过，连续遥测和控制待验证 |
| 飞控固件 | `BTFL` / Betaflight **2026.6.1**，MSP API **1.48**（2026-12-08 板端查询确认） |
| 板端 IP | `172.32.0.93`（USB RNDIS/SSH 已核验） |
| SSH 用户 | `root` |

注意：上表中的硬件和地址是本次板端核验结果；每次接入新板仍需用只读命令核验。它们不是门框任务已经完成的证据。

核验后在实验记录中保存证据，例如 `uname -a`、`cat /proc/device-tree/model`、`v4l2-ctl --all` 或板端启动日志；不要因为基线值写进文档就省略实测。

## SDK 和交叉编译

SDK 的来源、版本和配置见 [sdk.md](sdk.md)。不要把 SDK 本体或 toolchain 提交到本仓库。

主机侧先验证工具链：

```bash
command -v ${CROSS_COMPILE:-arm-rockchip830-linux-uclibcgnueabihf-gcc}
${CROSS_COMPILE:-arm-rockchip830-linux-uclibcgnueabihf-gcc} --version
```

如果工具链前缀不同，以 SDK 实际提供的文件名为准。编译命令必须在实验记录中写出完整的 `CC` 或 `CROSS_COMPILE` 设置。

## 板端只读检查

连接板子后先做只读检查，不停止厂商服务、不改设备树、不刷镜像：

```bash
uname -a
cat /proc/device-tree/model 2>/dev/null || true
cat /etc/os-release 2>/dev/null || true
cat /proc/meminfo | sed -n '1,12p'
ls -l /dev/video* /dev/ttyS* 2>/dev/null || true
mount
df -h
```

把输出保存到本地 `work/` 或实验目录；`work/` 属于本地验证产物，不提交大文件。

## 相机验证顺序

相机验证按以下顺序推进：

```text
设备节点存在
→ V4L2 能读取能力
→ 选定格式和分辨率
→ 成功收到连续帧
→ 检查帧尺寸和像素格式
→ 保存少量样本检查图像内容
→ 长时间运行统计丢帧、错误和内存
```

通用只读查询示例：

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --all
v4l2-ctl -d /dev/video0 --list-formats-ext
```

不要把参考工程中旧摄像头的设备节点、分辨率、帧率或媒体拓扑直接当成当前板子的事实。

## 串口验证顺序

串口验证先确认设备节点和电气连接，再确认波特率，最后才发送协议帧：

```text
设备节点存在
→ TX/RX 接线确认
→ 波特率和校验位确认
→ 回环或只读帧验证
→ 协议解析测试
→ 长时间收发和超时测试
```

涉及飞控时，先使用未上桨、未解锁的只读状态查询。任何改变飞控配置、接管或飞行动作都必须另行记录和确认。

## 应用部署验证

应用部署应遵循：

```text
主机编译
→ 检查文件类型和架构
→ 上传临时路径
→ SHA256 校验
→ 板端手动运行 --help 或自检模式
→ 保存状态和日志
→ 再考虑加入开机服务
```

示例检查：

```bash
file <program>
sha256sum <program>
ssh root@<board-ip> 'uname -a; /tmp/<program> --help'
```

开机服务、停止厂商服务、替换系统文件和刷写镜像都属于独立风险操作，不能由普通部署脚本默认执行。

## MTF-02P 板端最小程序验证（2026-12-08）

| 项目 | 实测结果 |
|---|---|
| 目标板 | Luckfox Pico Mini B / RV1103 |
| 系统连接 | USB RNDIS，板端 `172.32.0.93`，SSH 登录为 `root` |
| 传感器串口 | `/dev/ttyS3`，115200、8N1、无硬件流控；MTF-02P 接 UART3 M1（排针 pin 12/13） |
| 程序 | `apps/mtf02_probe/build/mtf02_probe`，主机交叉编译后上传 `/tmp/` 临时运行 |
| 运行命令 | `stty -F /dev/ttyS3 115200 cs8 -cstopb -parenb raw -echo -ixon -ixoff -crtscts`；`/tmp/mtf02_probe /dev/ttyS3 10` |
| 结果 | `valid_samples=485`，`micolink_frames=486`，`checksum_errors=0`，`malformed_frames=0`，`rx_bytes=13122` |
| 观察 | 测距约 137–617 mm；移动过程中 `flow_x`、`flow_y` 和换算后的角速度随动作变化，质量字段持续有值 |
| 判定 | 通过：板端 ARM 程序能够持续接收并解析 Micolink `0x51` 帧 |

本次只验证 Luckfox 到 MTF-02P 的接收和解析，不验证 UART4/F722、MSP 控制、定点控制、受击检测或飞行安全。完整原始输出由用户在板端终端保留；仓库只记录摘要，避免提交私有实验日志。

## F722 MSP 通信与固件身份验证（2026-12-08）

用户在 Luckfox SSH 终端执行查询并提供输出，主机侧复核各帧长度和 XOR 校验。Luckfox 使用 UART4（`/dev/ttyS4`），F722 端由用户确认连接 UART2 且已开启 MSP；实测波特率为 115200、8N1，无软硬件流控。

| 查询 | MSPv1 请求字节 | 实际结果 |
|---|---|---|
| `MSP_API_VERSION`（1） | `24 4d 3c 00 01 01` | 三次查询收到三帧，共 27 字节；协议版本 0，API 1.48，三帧校验均正确 |
| `MSP_FC_VARIANT`（2） | `24 4d 3c 00 02 02` | 载荷 `42 54 46 4c`，ASCII 为 `BTFL`；校验正确 |
| `MSP_FC_VERSION`（3） | `24 4d 3c 00 03 03` | 载荷长 12 字节，包含版本字符串 `2026.6.1`；校验正确 |

用于复核的完整回复帧如下（API 回复三次相同，此处仅列一次）：

```text
API:     24 4d 3e 03 01 00 01 30 33
VARIANT: 24 4d 3e 04 02 42 54 46 4c 1a
VERSION: 24 4d 3e 0c 03 1a 06 01 08 32 30 32 36 2e 36 2e 31 1b
```

类型与版本两帧合计 28 字节；复核校验字节分别为 `1a`、`1b`，API 回复校验字节为 `33`，均与收到的值一致。API **1.48** 与固件版本 **2026.6.1** 分开记录。此次实测纠正此前硬件 README 将 F722 固件写为 2026.6.2 的记录；参考 G473 工程自身的 2026.6.2 版本不在纠正范围内。

判定：基础 MSP 请求与回复、类型和版本查询通过。连续姿态遥测、控制输出、私有快照/受击事件接口以及飞行均未由本次查询验证；本次也未重新读取构建哈希、MCU 或 IMU 型号。

## 实验记录模板

```text
日期：YYYY-MM-DD
实验人：
硬件/镜像：
SDK/toolchain：
目的：
接线与供电：
命令：
结果文件：
观察：
判定：通过 / 失败 / 不确定
下一步：
```
