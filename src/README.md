# 可复用平台代码

- `platform/camera/`：SC3336 RAW10 解包和 NV12 转换。
- `platform/camera/v4l2_raw10.*`：V4L2 多平面 RAW10 provider，可直接作为 `SensorManager` 的摄像头回调；帧缓冲由 provider 管理，下一次读取时归还。
- `sensors/mtf02/`：MTF-02P MSPv2 光流/测距解析及串口读取。
- `sensors/flight_state/`：把飞控 MSP 遥测转换成统一姿态接口。
- `sensors/sensor_manager.*`：统一读取 MTF-02P、MSP 姿态和可选摄像头回调，生成带公共时间戳的 `SensorSnapshot`。
- `estimation/`：光流、测距和姿态组合成速度/位置估计。
- `perception/detect/`、`perception/pose/`：OpenCV 灯条检测与 solvePnP 位姿；检测器接口 `IArmorDetector` 预留给 YOLO。
- `control/`：估计结果转换为控制意图。
- `mission/`：穿门、撞击恢复和定点任务逻辑。
- `transport/msp/`：上位机与 F722 飞控的 MSP 通信库源码。

这些模块提供公共数据采集、协议转换和已验证的定点控制核心适配；不包含旧工程的视觉决策或任务状态机。新的任务逻辑必须通过 `SensorSnapshot` 和 `ControlIntent` 接口接入。
