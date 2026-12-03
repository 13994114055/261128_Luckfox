# Luckfox SoC 软件架构

## 目标

本仓库负责 RV1103/Luckfox 上位机的软件。公共框架已经建立，当前在它之上开发门框穿越、撞击检测和受击恢复；真实硬件联调仍需单独完成。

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

src/perception/   （待建，尚未创建）
  后续视觉算法的输入输出边界

src/control/
  后续控制算法的输入输出边界

src/mission/
  任务契约、门框速度 profile、撞击检测和恢复状态逻辑

src/safety/
  飞行健康监测、安全监督和故障降级

src/recovery/     （待建，尚未创建）
  规划：姿态恢复、定点、紧急降落、落地/倒置检测和反乌龟能力
```

上层依赖抽象接口，下层提供实现。例如任务状态机不应直接操作 `/dev/ttyS*`；它只产生 `ControlIntent`，由 `control` 和 `transport` 层负责编码和发送。

## 设计边界

- 视觉模块输出检测结果，不直接写飞控串口。
- 传感器模块输出带时间戳的数据，不直接决定任务状态。
- 控制模块输出统一的控制意图，不依赖具体视觉算法。
- 任务模块通过 `MissionTask` 接口读取 `SensorSnapshot` 并输出 `MissionStepOutput`；任务模块不直接接触硬件或 MSP。
- 应用主循环通过 `FlightRuntime` 固定执行“读取快照 → 任务计算 → 发送控制”的顺序，真实设备和主机 mock 使用同一组回调边界。
- 启用 `SafetyRuntime` 后，顺序扩展为“读取快照 → 任务计算 → 逐来源健康和姿态稳定判定 → 安全恢复覆盖 → 发送控制”；`FlightApp` 提供注册入口，但应用必须显式提供门限配置并启用它。
- 安全恢复覆盖通过 `MissionStepOutput` 返回姿态恢复、取消前进、光流重获/上位机串口重开和定点请求；串口重开不切断传感器供电。
  **注意当前实现边界**：恢复字段只是“意图”，尚无控制器把它们翻译成姿态恢复/定点/降落 `ControlIntent`。输出被暂停时，`FlightRuntime` 不发送任务 RC 帧；若通过 `FlightApp` 启用了解锁控制，它会发低油门、AUX3 解锁低位的安全输出；没有启用时则不会由该周期补发安全 RC 帧。两者都不等于受控恢复。`request_landing` 字段已定义但没有置位路径。
- `SafetySupervisor` 当前实际分类到 `NORMAL`、`TASK_WAIT` 或 `ATTITUDE_RECOVERY`；`AIRBORNE_HOLD`、`EMERGENCY` 是已定义但尚无分类路径的等级。`RecoveryManager` 已定义 `EXIT_CORRIDOR`、`LANDING`，但当前没有状态转移路径。
- `FlightApp` 可选地绑定解锁、测距离地和翻倒停桨模块；这些是可复用应用组件，尚未由一个自主飞行程序完成组装。`apps/` 目前没有实际任务主程序。
- `src/app/flight_app.*` 提供真实组件的绑定实现；它不改变任务逻辑，也不隐式打开设备或修改飞控配置。
- 安全模块可以阻止控制输出，但不能绕过飞控的最终安全机制。
- 每个硬件接口都要有主机侧 mock 或离线测试入口。
- 摄像头、MTF-02P 和 MSP 只能由传感器层打开；导航模块只能读取 `SensorSnapshot`。
- `SensorSnapshot.flight.accel_raw_lsb` 是 `MSP_RAW_IMU` 的原始加速度样本；在确认当前 F722 固件量纲前，业务层只能用 `accel_valid` 保护后做相对变化判断，不能直接当作 m/s²。
- MSP 层在 F722 刷入 companion snapshot 补丁时提供姿态、角速度和陀螺历史；未刷该补丁时回退到普通 `MSP_ATTITUDE`，并明确把 `gyro_valid` 置零。只有快照路径有效时，定点控制器才具备旧工程的完整时序补偿输入。
- 业务层不得在没有设计记录的情况下复制参考工程的状态机、阈值或控制参数。

## 当前任务边界

`doorframe_profile` 只生成从静止到门框目标速度的参考速度；`impact_detector` 只根据原始加速度幅值突变报告候选撞击；`attitude_health` 统一判断姿态角和角速度是否稳定；`impact_recovery` 只表达“撞击后停止继续执行轨迹 → 恢复水平 → 速度接近 0 → 进入定点”的状态转换。它们都不直接操作硬件，也不代表已经完成真机验证。

公共层允许所有成员复用摄像头、MTF-02P、MSP 和定点适配器。队友通过交接接口提供门框已确认、启动位置已到达、方向和姿态已准备好的条件；门框模块不负责目标搜索、YOLO 或启动位置计算。门框完成穿越或撞击恢复后，通过结果接口交回队友。视觉目标选择、门框时序、撞击阈值、移动灯跟踪控制律和最终任务策略属于各自应用分支。所有任务共享 `SafetySupervisor` 与 `RecoveryManager`；安全监督可以限制或覆盖任务控制意图。完整规划见 [`system_architecture.md`](system_architecture.md)。

当前门框参数为：法向向上约 15°、旋转直径 550 mm、角速度约 0.8 rad/s、无人机穿门目标速度暂按 2.0 m/s。旋转边缘切向速度约 0.22 m/s，不等同于无人机穿门速度。
