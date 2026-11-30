# Luckfox SoC 软件架构

## 目标

本仓库负责 RV1103/Luckfox 上位机的软件。当前阶段先验证板级 SDK、相机、通信、部署和进程管理；业务算法和飞行任务在硬件验证完成后另行设计。

## 分层

```text
apps/
  程序入口和生命周期管理

src/platform/
  相机、串口、时钟、线程和 RV1103 平台适配

src/transport/
  板间通信协议的收发和解析

src/sensors/
  传感器输入和统一时间戳样本
  sensor_manager：单一硬件所有者，向所有上层模块发布 SensorSnapshot

src/perception/
  后续视觉算法的输入输出边界

src/control/
  后续控制算法的输入输出边界

src/mission/
  后续任务逻辑的独立模块

src/safety/
  后续看门狗、权限门和故障降级模块
```

上层依赖抽象接口，下层提供实现。例如任务状态机不应直接操作 `/dev/ttyS*`；它只产生 `ControlIntent`，由 `control` 和 `transport` 层负责编码和发送。

## 设计边界

- 视觉模块输出检测结果，不直接写飞控串口。
- 传感器模块输出带时间戳的数据，不直接决定任务状态。
- 控制模块输出统一的控制意图，不依赖具体视觉算法。
- 任务模块通过 `MissionTask` 接口读取 `SensorSnapshot` 并输出 `MissionStepOutput`；任务模块不直接接触硬件或 MSP。
- 应用主循环通过 `FlightRuntime` 固定执行“读取快照 → 任务计算 → 发送控制”的顺序，真实设备和主机 mock 使用同一组回调边界。
- `src/app/flight_app.*` 提供真实组件的绑定实现；它不改变任务逻辑，也不隐式打开设备或修改飞控配置。
- 安全模块可以阻止控制输出，但不能绕过飞控的最终安全机制。
- 每个硬件接口都要有主机侧 mock 或离线测试入口。
- 摄像头、MTF-02P 和 MSP 只能由传感器层打开；导航模块只能读取 `SensorSnapshot`。
- `SensorSnapshot.flight.accel_raw_lsb` 是 `MSP_RAW_IMU` 的原始加速度样本；在确认当前 F722 固件量纲前，业务层只能用 `accel_valid` 保护后做相对变化判断，不能直接当作 m/s²。
- MSP 层在 F722 刷入 companion snapshot 补丁时提供姿态、角速度和陀螺历史；未刷该补丁时回退到普通 `MSP_ATTITUDE`，并明确把 `gyro_valid` 置零。只有快照路径有效时，定点控制器才具备旧工程的完整时序补偿输入。
- 业务层不得在没有设计记录的情况下复制参考工程的状态机、阈值或控制参数。
