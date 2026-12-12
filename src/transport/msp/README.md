# MSP 传输层

> 专题说明（含历史进度）：当前状态与下一步统一见仓库 `docs/handoff_2026-12-10.md`，导航见 `docs/README.md`。旧状态、部署/控制命令不构成本次操作授权。

2026-12-09交接：当前进度/板端配置以`../../../docs/handoff_2026-12-09.md`为入口。保持ANGLE、R/P/T/Y/CH5线序与掩码31；标准102仍仅gyro诊断，不直接提升控制valid。推力→RC目前线性，尚非当前整机实测动力模型；这不否定测距反馈调油门路线，但不能把接口测试当悬停推力标定。近期不改FC配置、不发送控制。

这里迁入的是 `libmiromsp` 的源代码，不提交旧平台生成的静态库。分层为：

- `msp_proto`：MSPv1/MSPv2 帧编解码和流式解析；
- `msp_io`：POSIX 串口；
- `msp_client`：请求、应答、超时、重试、RC 发送；
- `msp_tele`：姿态、通道、模式和高度语义读取；
- `msp_snapshot`：私有 F722 状态快照请求。
- `msp_control_output`：当前AETR1234接口按横滚、俯仰、油门、偏航发送4通道；加入CH5 ARM发送5通道，对应描述掩码0x0F/0x1F。原三通道路径已拒绝，避免遗漏第4槽偏航并误占第3槽油门；部分通道覆盖语义尚未核验。不发送CH6接管、CH7急停值。修改RX map后必须重新验证，不能隐式沿用当前顺序。

`msp_snapshot` 使用命令 `0x2F30`，请求携带 32 位 request ID，回复为 36 字节快照，包含飞控时间、姿态年龄、陀螺年龄、姿态和三轴角速度。这个命令不是 Betaflight 标准命令，只有刷入参考工程中的 companion snapshot 补丁后才存在；未打补丁的飞控会请求失败，传感器管理器会回退到普通 `MSP_ATTITUDE`，并保持 `gyro_valid=0`。

`msp_control_output` 不会替飞控写入 `msp_override_channels_mask`。`MspRcCommand.override_mask` 只是给上层配置检查用的期望值；当前飞控已配置31。发送成功不是应用确认。MSP105读回顺序不能未经转换就当作SET_RAW_RC写入槽位，实测曾发生偏航/油门互换；当前修正仅经主机验证，尚未重新发送实机控制。

因此普通姿态回读可以用于监控，但不能冒充定点控制所需的陀螺历史数据。串口、波特率和模式 ID 仍需按 F722 实机确认，不能把旧 G473/INAV 的配置当成新飞控事实。
# ANGLE 目标倾角接口（2026-12-08）

当前定点适配器使用 `CONTROL_ROLL_PITCH_ANGLE`，发布整机绝对 Euler
roll/pitch 目标 `roll_target_rad` / `pitch_target_rad`（弧度），不是相对当前
姿态的增量，也不是角速度。核心已有 `target_tilt_rad` 被直接转发；旧核心
roll/pitch 角速度内环结果不再作为适配器命令。yaw 仍使用独立角速度字段，
其方向、比例和飞控 rates 曲线契约尚需核准，不代表 yaw 已可闭环。

输出配置必须显式选择同一 `roll_pitch_mode` 并提供两个 `angle_limit_rad`。
该参数表示 RC 两端对应的目标倾角；编码器限幅，零倾角映射中位。
`angle_mapping=MSP_ANGLE_LINEAR_MOCK`（零初始化）仅为原线性mock契约；
`MSP_ANGLE_BF_ACTUAL_EXPO0` 为显式选择的ACTUAL静态模型反算。
模式不匹配、缺失/非有限/非正/达到90度的映射参数或非有限目标
均拒绝编码。测试中的0.5 rad只是mock，不是已核准的飞控设置。
旧零初始化配置仍是RATE模式，不能静默发送新的ANGLE定点意图。

ACTUAL分支必须提供每轴`actual_angle.center_dps/max_dps/rate_clip_dps`，
要求`max >= center > 0`、clip不低于max、expo/deadband为0，
RC端点必须1000/1500/2000；其他情况拒绝，不自动降级到线性。
静态前向模型为`r=C*x+(M-C)*x*abs(x)`，`target/angle_limit=r/M`；
反算使用稳定二次方程根，最终量化为整数RC。70/670和60°仅用于
对应当前已读参数的单元测试，不是隐式飞行默认值。
10°测试得到roll=1688、负10°的pitch=1312；与原线性mock不同。
测试覆盖全1000..2000通道网格反算、单调性、零/微小目标、限幅、
逐轴参数、非法配置和socketpair实际MSP帧，不连接飞控。

这是主机静态模型实现，不是完整实机校准：未取得本机精确构建源码，
RC预处理、轴符号与动态平滑/前馈/earth reference仍需核准；yaw仍沿用
未标定的旧率映射。不能据此部署控制或起飞。控制gyro有效性、推力映射
和失联保护没有因此解决。
