# MSP 传输层

这里迁入的是 `libmiromsp` 的源代码，不提交旧平台生成的静态库。分层为：

- `msp_proto`：MSPv1/MSPv2 帧编解码和流式解析；
- `msp_io`：POSIX 串口；
- `msp_client`：请求、应答、超时、重试、RC 发送；
- `msp_tele`：姿态、通道、模式和高度语义读取；
- `msp_snapshot`：私有 F722 状态快照请求。
- `msp_control_output`：把统一的 `ControlIntent` 映射为 AETR 顺序的 `SET_RAW_RC` 通道；三轴接管对应 3 通道/掩码 `0x07`，加入油门对应 4 通道/掩码 `0x0F`。

`msp_snapshot` 使用命令 `0x2F30`，请求携带 32 位 request ID，回复为 36 字节快照，包含飞控时间、姿态年龄、陀螺年龄、姿态和三轴角速度。这个命令不是 Betaflight 标准命令，只有刷入参考工程中的 companion snapshot 补丁后才存在；未打补丁的飞控会请求失败，传感器管理器会回退到普通 `MSP_ATTITUDE`，并保持 `gyro_valid=0`。

`msp_control_output` 不会替飞控写入 `msp_override_channels`。`MspRcCommand.override_mask` 只是给上层配置检查用的期望值；实际掩码仍须在 F722 固件/CLI 中配置并验证。

因此普通姿态回读可以用于监控，但不能冒充定点控制所需的陀螺历史数据。串口、波特率和模式 ID 仍需按 F722 实机确认，不能把旧 G473/INAV 的配置当成新飞控事实。
