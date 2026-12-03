# 任务接口层

`mission_task` 定义任务模块的公共调度契约。任务只接收 `SensorSnapshot`，填充 `MissionStepOutput`；它不能打开摄像头、MTF-02P 或 MSP，也不能直接发送控制指令。

`flight_runtime` 负责一次循环的固定顺序：读取快照 → 调用任务 → 发送有效控制意图。真实程序把 `read_snapshot` 接到 `SensorManager`，把 `send_control` 接到 MSP 输出适配器；测试程序可以注入 mock。

运行时现在支持可选的 `flight_safety_apply_fn`：顺序变为“读取快照 → 调用任务 → 安全层覆盖任务输出 → 发送控制”。安全回调可以清除或替换任务输出，但不能绕过最后的控制发送边界；未注册安全回调时保持原有行为。

具体视觉导航、两种门框穿越和移动灯跟踪逻辑属于应用层，应在各自功能分支实现 `MissionTask` 回调。公共框架提供任务选择、统一快照、安全监督和恢复接口；安全监督可以覆盖任务输出。

每个任务可以通过 `MissionFallbackPolicy` 声明传感器暂时失效后的恢复窗口和超时动作。`max_wait_us` 只表示允许等待重新获得观测的时间；它不是“永远悬停”的保证。`requires_position_estimate` 用来标记任务是否必须依赖有效位置估计，`allow_forward_commit` 用来限制传感器异常时是否还能完成已经开始的前进段。策略只描述任务语义，具体姿态、油门、退出轨迹和降落动作仍由 `SafetySupervisor`/`RecoveryManager` 执行。

## 门框任务规划

`doorframe_profile` 是一个纯数学模块，用于生成从静止开始、先匀加速再匀速穿门的参考速度。它不读取传感器，也不向飞控发送指令。

`doorframe_transit` 在这个 profile 之上提供门框应用层的最小状态骨架：等待队友发出 `READY_TO_CROSS`，执行加速段，进入不可被普通光流问题打断的提交段，最后报告完成或超时/外部中止。它只输出期望速度和门框法向姿态参考；撞击检测、姿态恢复和定点仍由独立模块负责。

当前模块的参数仍是规划假设，不能替代实测速度。得到真实 `v(t)` 后，再把 `planned_accel_mps2` 和门框前距离替换为标定值。

撞击任务应从 `SensorSnapshot.flight.accel_raw_lsb` 计算相对基线的突变，并同时检查姿态/角速度和视觉条件。这里暂不写死 LSB 到 m/s² 的换算，因为不同 INAV/Betaflight 构建的 `MSP_RAW_IMU` 标定必须先在当前 F722 上实测确认。

`impact_detector` 实现了这条链路中的纯信号判定：三轴原始加速度合成模长，经过启动样本预热、绝对阈值、相对基线阈值和冷却时间后产生一次性事件。它只报告“可能发生撞击”，不负责姿态恢复；后者仍由 `impact_recovery` 处理。

`impact_recovery` 当前是最小状态骨架：`APPROACH → BRAKE → ATTITUDE → POSITION_HOLD`。只有检测到真实撞击后才停止继续执行穿门轨迹；它在 `BRAKE` 和 `ATTITUDE` 阶段停止继续增加前进速度，在 `ATTITUDE` 阶段等待姿态角和角速度连续满足门限，然后允许进入定点。门限、制动时间和稳定周期都是实验参数，尚未由 Lyi F722 实机日志标定。

当前门框开发假设：门框法向相对水平向上 15°，旋转直径 550 mm、角速度约 0.8 rad/s，穿门速度先按 2.0 m/s。这些值只用于接口和离线测试设计。队友通过 `READY_TO_CROSS` 提供目标确认、启动位置、方向和稳定性；门框任务只负责速度曲线、撞击检测和恢复，并通过结果接口交回。真实加速度、准备距离和穿门瞬时速度必须由后续视频/IMU/飞控日志标定。

## 固定任务类型

当前任务类型由起飞前写入：

```c
MISSION_INCLINED_GATE = 1
MISSION_VERTICAL_GATE = 2
MISSION_LIGHT_TRACK = 3
```

两种门框共用穿越执行器，只替换固定目标配置。移动灯跟随使用独立执行器，但同样受 `SafetySupervisor` 和 `RecoveryManager` 监督。

## 健康观测第一步

`include/interfaces/health_observation.h` 定义逐来源的观测状态：摄像头、光流、测距、姿态、角速度、加速度和 MSP 分别记录 `UNKNOWN/FRESH/STALE/INVALID`。没有首个样本记为 `UNKNOWN`；提供者明确报告无效样本记为 `INVALID`；已知有效样本超过该来源配置的最大年龄记为 `STALE`。各来源的最大年龄由调用方配置，目前没有写入飞行阈值。

这一层只描述来源状态和样本年龄，不单独产生控制或恢复动作。原始测量值仍保留在 `SensorSnapshot`。`SensorManager` 提供从快照生成观测的入口；`SafetyRuntime` 进一步在每个应用周期把传感器观测和飞机姿态送进监督管线。

对光流和测距，观测还保留提供者的原始 `quality`。因此“数据新鲜但质量低”和“数据长期没有到达”可以分开处理：前者通常是反光、地面机器人或地形变化造成的测量退化，不应自动触发串口重开；后者才请求重新获取数据并重开上位机串口。质量门限由控制/任务层结合实测确定，本层不写死。

`safety_supervisor.h` 冻结安全等级、证据位和恢复请求的数据契约：`NORMAL`、`TASK_WAIT`、`AIRBORNE_HOLD`、`ATTITUDE_RECOVERY`、`EMERGENCY`。`attitude_health` 提供统一的姿态角/角速度稳定性判定，`SafetySupervisor` 在收到姿态输入和门限时会直接生成 `ATTITUDE_UNSTABLE` 证据；`impact_recovery` 复用同一个判定函数，不再维护第二份姿态逻辑。`SafetyRuntime` 自动从每周期 `SensorSnapshot.flight` 读取姿态、角速度及其有效时间，生成观测、证据和恢复输出。

`FlightApp` 可用 `flight_app_enable_safety()` 注册 `SafetyRuntime`。调用方需提供每来源最大年龄、光流/测距质量门限、姿态稳定门限，并通过 `flight_app_set_msp_health()` 显式更新 MSP 链路观测；它不会从某条姿态数据成功反推整条 MSP 链路健康。门限目前是配置值，尚未由比赛场地和真机日志标定。

当前已确认的穿门规则是：进入穿门提交段后不可被光流问题打断。光流质量低时继续穿门；光流完全断流时也继续穿门，同时请求后台重新获取并重开上位机串口。这个动作不会给 MTF-02P 断电。未进入提交段时，光流断流或质量不足可以令任务进入 `TASK_WAIT`。如果同时发现姿态不稳定，姿态恢复优先级高于上述任务规则。

`RecoveryManager` 是安全监督和具体控制执行之间的状态编排层：它把姿态恢复、光流重新获取和定点恢复串起来，但不直接操作线程、相机或 MSP。穿门提交段中的后台光流重获请求保持 `IDLE` 任务状态；撞击后的姿态恢复完成且光流恢复后，才进入 `POSITION_HOLD`。

当光流完全断流时，`SafetyDecision.request_flow_serial_reopen` 会置位，
`RecoveryOutput` 和 `MissionStepOutput` 只在一次连续断流事件开始时发出一次串口重开请求。应用主循环可以据此调用
`sensor_manager_reopen_flow_serial()`；这个请求不会自动取消已提交的穿门轨迹，也不会把质量过低但仍有数据的光流误判成需要重开串口。

`SafetyPipeline` 只负责把 `SafetySupervisor` 和 `RecoveryManager` 按固定顺序串起来。撞击事件产生的周期只进入 `ATTITUDE`，不能使用同一周期的姿态样本直接跳过恢复；必须在后续周期持续满足稳定条件后再转移。

`recovery_output_apply()` 是统一的输出覆盖边界：它把姿态恢复、取消前进、光流重获/串口重开、定点和降落请求写入 `MissionStepOutput`，并在需要暂停任务或取消前进时清除任务控制意图。它不生成 MSP 帧，也不实现姿态恢复或定点控制律；实际硬件动作仍由控制输出适配器或对应恢复控制器完成。

应用任务若需要手动调用安全框架，应优先使用 `safety_pipeline_apply()`，保证监督、恢复和输出覆盖按固定顺序执行。

`safety_evidence_from_health()` 把 `HealthObservation` 转成安全证据位图：光流数据新鲜但质量低会得到 `FLOW_LOW_QUALITY`，光流长期没有数据会得到 `FLOW_SILENT`；测距质量和测距断流分别使用独立证据位。姿态稳定性由 `attitude_health` 和 `SafetySupervisor` 处理，撞击证据仍由专门检测器提供。
