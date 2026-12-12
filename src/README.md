# 可复用平台代码

- `platform/camera/`：SC3336 RAW10 解包和 NV12 转换。
- `platform/camera/v4l2_raw10.*`：V4L2 多平面 RAW10 provider，可直接作为 `SensorManager` 的摄像头回调；帧缓冲由 provider 管理，下一次读取时归还。
- `sensors/mtf02/`：MTF-02P MSPv2 光流/测距解析及串口读取。
- `sensors/flight_state/`：把飞控 MSP 遥测转换成统一姿态接口。
- `sensors/sensor_manager.*`：统一读取 MTF-02P、MSP 姿态和可选摄像头回调，生成带公共时间戳的 `SensorSnapshot`。
- `sensor_manager_health_observation()`：把快照映射为逐来源健康观测；MSP 链路状态由调用方显式传入，不从姿态数据推断。
- `safety/SafetyRuntime`：每个应用周期把快照的逐来源健康和姿态角/角速度判定送入 `SafetySupervisor`/`RecoveryManager`，再覆盖任务输出。
- `FlightApp` 翻倒例外：飞行保护已锁存且姿态新鲜有效时，总倾角>90°持续0.6s锁存CH5解除解锁与低油门。首次主机成功提交停桨命令6s后要求检查硬件和当前姿态，不自动复位/反乌龟/复飞。普通空中错误不再允许停桨，只请求安全接管/降落；真实故障降落控制尚未接通。
- 可选的测距离地判定：使用独立测距时间戳，只对新到达、有效、新鲜且达到安全层质量门限的样本累计时间；连续高于配置距离后锁存为空中，短暂低读数不会自动清除，需由调用方确认地面状态并重置。
- `estimation/`：光流、测距和姿态组合成速度/位置估计。
- `control/`：估计结果转换为控制意图。
- `mission/`：穿门、撞击恢复和定点任务逻辑。
- `transport/msp/`：上位机与 F722 飞控的 MSP 通信库源码。

这些模块提供公共数据采集、协议转换和已验证的定点控制核心适配；不包含旧工程的视觉决策或任务状态机。新的任务逻辑必须通过 `SensorSnapshot` 和 `ControlIntent` 接口接入。
