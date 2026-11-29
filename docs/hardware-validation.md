# Luckfox 硬件验证记录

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

## 当前硬件信息

| 项目 | 当前记录 |
|---|---|
| SoC | 待确认 |
| 板卡型号 | 待确认 |
| 系统镜像/内核 | 待确认 |
| 启动介质 | 待确认 |
| 摄像头型号 | 待确认 |
| 摄像头设备节点 | 待确认 |
| 飞控接口 | 待确认 |
| 板端 IP | 待确认 |
| SSH 用户 | 待确认 |

确认后把“待确认”替换成带证据的事实，例如 `uname -a`、`cat /proc/device-tree/model`、`v4l2-ctl --all` 或板端启动日志。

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
