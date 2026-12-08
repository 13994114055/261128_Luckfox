# 任务接口层

`mission_task` 定义任务模块的公共调度契约。任务只接收 `SensorSnapshot`，填充 `MissionStepOutput`；它不能打开摄像头、MTF-02P 或 MSP，也不能直接发送控制指令。

`flight_runtime` 负责一次循环的固定顺序：读取快照 → 公共上下文 → 常驻观察 → 当前任务 → 公共输出仲裁 → 发送有效意图。真实程序把 `read_snapshot` 接到 `SensorManager`，把 `send_control` 接到 MSP 输出适配器；测试程序可以注入 mock。无任务时可安装观察者运行开机监测。

具体视觉导航、两种门框穿越和移动灯跟踪逻辑属于应用层，应在各自功能分支实现 `MissionTask` 回调。公共框架提供任务选择、统一快照、安全监督和恢复接口；安全监督可以覆盖任务输出。

## 目标监测与搜索（zzp）

- `target_monitor` 常驻维护原目标缺失/恢复证据和事件，不输出控制。
- `search_coordinator` 处理搜索请求、授权、目的转换和交接裁决，不替代安全监督/恢复。
- `target_research.c/.h` 执行 A 首次搜索、B 找回原目标、C 主动寻找可信目标及候选/交接状态机。
- `target_search_service` 提供独立于选中任务的 observer，详细结果写入统一快照；`target_research_mission_task` 适配现有任务接口。

当前只输出公共定点/偏航请求，没有真实 YOLO、身份关联、完整安全恢复或实机控制合成。实际任务选择与控制权应用由公共层负责。策略来源见 [`target_search_strategy.md`](../../docs/target_search_strategy.md)，接入、计时口径与验证边界见 [`target_search_implementation.md`](../../docs/target_search_implementation.md)。

## 单机考核（zzp）

考核模式提供`midterm_assessment.c/.h`，复用目标监测、搜索及交接状态机，并向公共层请求起飞、准备位置、扇区对准、返航和降落。单机60秒考核期限在搜索仲裁前检查；正常返航先到起点上方R，稳定后申请降落。当前是主机流程实现，真实视觉及公共执行接入仍待完成，见[`midterm_assessment_implementation.md`](../../docs/midterm_assessment_implementation.md)。

## 门框任务规划

`doorframe_profile` 是一个纯数学模块，用于生成从静止开始、先匀加速再匀速穿门的参考速度。它不读取传感器，也不向飞控发送指令。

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
