# 任务接口层

> 专题说明（含历史进度）：当前状态与下一步统一见仓库 `docs/handoff_2026-12-10.md`，导航见 `docs/README.md`。旧状态、部署/控制命令不构成本次操作授权。

最新首次入场：TakeoffHoverMission以WAIT_CONTROL开始，显式调用原任务
position_hold_task_wait_for_entry；Z/XY数据均合格才一次性进入原核心和CLIMB。
等待为IDLE/无控制，保留原地面低油门DISARM，不是真正盲区起飞；Safety仅对严格
地面等待避免预期缺flow引发粘滞恢复，受击/姿态/降落仍优先，不清已有恢复。
保护后无控制仍是故障，数据恢复不会清飞行保护/重建起飞点。详见最新交接顶部。

最新应用编排位于`../app/takeoff_hover_mission.*`，保持PositionHoldTask仅负责控制。
start显式目标/容差/稳定与悬停时长/起飞超时/观测间隔及悬停RC；step替代单次app.step，
发送后按相对起飞点高度切回定高、连续稳定计时、保存当前RC并请求固定-70。
故障/超时返回错误但后续仍调安全，不停桨或伪造触地成功；无盲区发射/实际ARM确认/
地面停桨，未接真实运行程序。安全恢复打断稳定计时，不擅自清除恢复状态；完整条件
和下一步见最新交接。下方“无自动到高/正常起降阶段”属于历史，控制器本身仍无阶段。

同日最新起降输出：FlightApp应用层显式begin_takeoff(标定悬停RC)→固定+70，
应用判断到高后finish_takeoff→正常反馈；稳定悬停拍后confirm_hover保存实发RC/
位置目标，request_landing冻结-70。RC的us是历史数值单位，不是延迟。没有默认
悬停1500、自动到高转换或盲区起飞。LANDING仅复用原定点任务的本拍有效控制与
未改稳定位置目标，传输Z改固定RC，不启动旧降落PID；姿态恢复/翻倒停桨优先。
无有效控制仍不重播旧帧/补油门。实际ARM、触地完成等缺口见最新交接；下方“降落
执行器未接通”为旧结论，当前只接通上述有效定点条件，未完成全面故障降落。

最高优先同日更新：普通空中错误不再走低油门/解除解锁，FlightApp保护锁存后只请求
安全接管/降落；无有效控制报错（无输出为-7），不伪造油门或重播。真实降落执行器
未接通，缺输出/FC既有failsafe仍是实飞阻塞。普通输出省略CH5 ARM，板端缓存/接管
语义尚未验证，不等于已释放FC控制。翻倒例外固定总倾角>90°连续0.6s锁桨；首次
成功提交锁桨命令6s后请求硬件/当前姿态检查，不清锁存，不自动反乌龟/复飞。
下方“无输出仍低油门/解除解锁”“manual_stop空中停桨”等为历史，最新交接优先。

同日最新切片：任务回调失败不再跳过安全层。FlightRuntime清空失败任务的控制，
保留事件/请求和故障码，标记FAILED（显式ABORTED保留），再用真实快照调用安全层。
安全层可提供替代控制；成功发送后`runtime.control_sent=1`，仍返回任务错误-3。
FlightApp不再仅因该错误而追加低油门/解除解锁覆盖已发送控制。发送标记每拍清零，
只表示主机发送回调成功，不是FC执行或实际ARM确认；安全回调失败不发送其残留输出。
读快照失败仍无法运行本拍安全，不伪造快照。没有新增恢复控制律/起降编排；若安全
也无输出、发送失败或快照失败，旧低油门/解除解锁出口仍在，仍不得用于实飞。

同日最新：`altitude_controller`提供独立Z准入，任务可每拍把其推力与自身ANGLE/
偏航指令用`altitude_control_compose()`合成一份ControlIntent；不消费光流/gyro。
详见控制器README顶部。任务仍负责起飞基准、参考轨迹、有效期、ARM和故障处置。
该Z入口不自带降落；长期range不可观测/坏姿态/控制时序错误会返回失败，不是
停桨命令。当前FlightApp空中失败处理未修复，不能直接装配实飞。测试中的任务
回调仅证明FlightRuntime mock链路；未新增自动模式切换或正式任务状态机。

2026-12-09当前任务：自主起飞→短暂定点悬停→原地降落，详见`../../docs/handoff_2026-12-09.md`。高度与水平分别控制，可在同一进程组合；爬升参考独立于PositionHoldTask，正常起降阶段尚未实现。任务错误仍执行安全层，但无有效接替输出时FlightApp仍可能发送解除解锁意图，实飞前需解决，不能把现有故障路径当空中安全策略。

`mission_task` 定义任务模块的公共调度契约。任务只接收 `SensorSnapshot`，填充 `MissionStepOutput`；它不能打开摄像头、MTF-02P 或 MSP，也不能直接发送控制指令。

`flight_runtime` 负责一次循环的固定顺序：读取快照 → 调用任务 → 发送有效控制意图。真实程序把 `read_snapshot` 接到 `SensorManager`，把 `send_control` 接到 MSP 输出适配器；测试程序可以注入 mock。

`position_hold_task` 把已有 `position_hold_controller_step()` 包装成标准 `MissionTask`，因此它可以通过同一条 FlightRuntime 路径消费 `SensorSnapshot` 并产生 `ControlIntent`。它只覆盖定点控制环，不包含自主解锁/起飞时序；控制器所需的传感器失效策略和恢复控制律也尚未达到实飞验证标准。主机集成测试证明的是接口连通，不代表已经具备安全的自主飞行或受击救场能力。

当 `FlightApp` 显式绑定该 `PositionHoldTask` 为恢复控制来源后，MissionTask 在安全层处理之前仍会每拍运行；因此其同一个 PositionHoldController 会在恢复期间继续使用原位置锚点更新并输出。若当拍输出无效、没有有效推力、未标记为空中或任务不是该 PositionHoldTask，安全层不会把任务输出伪装成恢复控制。该机制只接通控制路径，不产生撞击事件，也没有独立的倒置恢复或传感器失效控制器。

运行时现在支持可选的 `flight_safety_apply_fn`：顺序变为“读取快照 → 调用任务 → 安全层覆盖任务输出 → 发送控制”。安全回调可以清除或替换任务输出，但不能绕过最后的控制发送边界；未注册安全回调时保持原有行为。

起降扩展应在任务层编排并复用现有控制器，不重写FlightArmController或AirborneDetector。
`position_hold_controller_set_height_target()` 为已运行的控制器设置同一高度坐标系中的
目标，保留水平锚点和积分；只接受0.08..5.8m（沿用既有捕获范围，不是建议飞行范围），
未运行、降落或range_fault时拒绝。调用方负责参考轨迹、解锁确认和授权。
此接口不生成起飞轨迹、不处理地面盲区、不发送ARM；模拟仅证明提高目标会让现有高度
闭环增加推力。正常起降编排及实机输入接线仍待实现。

相对起飞点目标使用新增的显式接口：任务/应用先在控制器进入前调用
`position_hold_controller_set_takeoff_reference()`提供已准入的起飞间隙/已标定等值，
进入后用`position_hold_controller_height_state()`取得相对高度与目标；外部轨迹数值
再通过`position_hold_controller_set_takeoff_height_target()`送入。不把首次进入高度
默认为起飞零点，也不因台阶改变零点。首次控制进入须在原起飞平面上方。
控制器不自行采集基准或安排起飞。内部高度坐标和旧setter保持不变，转换后的目标
仍须落在旧范围；HeightReference自身范围与转换后范围都要满足，不能用轨迹终点
代表已到高。主机mock已验证显式相对参考→PositionHoldTask→FlightRuntime推力路径。

`height_reference.*` 是独立、任务层持有的高度参考生成器。先用
`height_reference_start(reference, start_m, target_m, rate_m_s, now_us)` 显式给出
同坐标系的起点、终点、速度，每拍 `height_reference_step()` 只返回高度数值，
由组合任务决定是否把它送入高度控制器；模块不认识PositionHoldTask、不读传感器、不发送控制。
起点/终点沿用0.08..5.8m接口范围、终点不得低于起点，不预置飞行参数。
可以从当前参考续接；取消保持最后参考，时间倒退取消并返回错误。
参考终点不是飞机到高证据。未来起降组合任务必须显式管理控制失败、降落、
安全覆盖时的取消/授权及实际ARM确认；本模块没有自动替代这些职责。
已撤出先前加在PositionHoldTask里的爬升字段/接口/自动推进；原任务回到只调用控制器，
保留能力声明及恢复绑定。高度与水平反馈分别计算再统一输出，详见控制器目录README。

任务/应用可用`position_hold_controller_set_horizontal_target()`显式选择锚点相对
N/E位置目标（m）或同坐标速度目标（m/s）。速度归零仅刹停；回原点或就地保持需
显式选位置目标，不自动生成轨迹/航向，不重置Z目标/积分。位置仍受旧±3m估计截断，
不是无界导航。调用方负责实际范围、目标有效期及安全覆盖取消。已有受击恢复桥接
不会取消运动目标；接入运动任务前须明确停止/恢复锚点交接，不能称运动输出为定点。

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
