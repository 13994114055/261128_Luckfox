# apps

> 专题说明（含历史进度）：当前状态与下一步统一见仓库 `docs/handoff_2026-12-10.md`，导航见 `docs/README.md`。旧状态、部署/控制命令不构成本次操作授权。

最新正式入口见`first_stage_flight/README.md`：真实驱动/单MSP装配，默认仅采集
不发RC，--control与CH6明确授权后才开始原任务，--takeoff-only供400mm短起降。
已完成主机完整任务验证与ARM交叉编译，必要profile与实机通道关卡仍待完成；
未部署或操作硬件。下方“apps全是探针”是此前状态，不再代表最新实现。

2026-12-09：先读`../docs/handoff_2026-12-10.md`。当前各探针是只读验证入口，不是正式自主起降应用；近期任务为复用现有控制器补正常起降装配，不新增通用诊断工具。下文离地/翻倒参数为已有接口示例，不表示完成实飞标定；ARM通道现为CH5/AUX1，旧AUX3表述不再适用。

板端镜像写入、启动和 USB RNDIS 连接不在应用入口中实现，统一按 [`docs/board_bringup_sd_rndis.md`](../docs/board_bringup_sd_rndis.md) 操作。

放置可执行程序入口。入口负责初始化平台、启动线程和处理退出，不在这里实现具体控制算法。

独立只读诊断程序：`mtf02_probe` 验证 UART3 MTF-02P 数据；`msp_attitude_probe` 通过 UART4 只请求标准 `MSP_ATTITUDE(108)`，用于验证姿态遥测变化。两者都不代表飞行控制已经通过验证。

应用入口应按以下顺序组装：

1. 打开并初始化 MSP、MTF-02P 和摄像头 provider（例如 `v4l2_raw10`）；
2. 创建 `SensorManager`；
3. 选择一个实现了 `MissionTask` 的任务模块；
4. 用 [`flight_app_init`](../src/app/flight_app.h) 绑定任务、传感器和 MSP 输出配置；
5. 用 `flight_app_enable_safety()` 注册安全运行时并提供观测策略，再调用 `flight_app_bind_sensor_flow_serial_reopen()` 绑定光流串口重开操作；
6. 若启用激光离地判定，调用 `flight_app_enable_airborne_detection()` 配置测距门限、连续有效样本数和最大样本间隔；当前门限为 100 mm、确认样本数为 5。MTF-02P 官方资料标注数据频率 50 Hz，名义更新间隔约 20 ms，因此第 1 个到第 5 个样本约跨 80 ms；115200 是 UART 波特率，不代表更新周期。当前约定最大样本间隔为 40 ms：漏掉一帧后保留已累计样本，间隔超过 40 ms 则重置候选状态。
7. 地面装配时先启用`flight_app_enable_arm()`、安全层及CH5/油门输出，再调用`flight_app_enable_inverted_fall(app)`。总倾角>90°持续0.6s固定为唯一上位机空中停桨例外，不接受可调参数；首次成功提交停桨命令6s后要求硬件/当前姿态检查，不自动解锁或复飞。普通空中错误只能请求安全接管/降落，不强制低油门/解除解锁；普通飞行帧省略CH5，板端缓存/遥控优先语义尚未验证，不能直接用于实飞。
8. 自主任务由`first_stage_program_step()`单次调用原`takeoff_hover_mission_step()`并应用恢复串口请求；不要再额外调用一次`flight_app_step()`或追加发送。

`FlightArmInput.mission_throttle_authorized` 默认为关闭；ARM 层在未授权时强制输出配置的最低油门。上层任务只有在自己的显式起飞/飞行阶段满足条件后才应打开该授权。这个字段只提供油门权限门控，不代表仓库已经实现或标定起飞状态机。

第 6 步让安全层发出的 `request_flow_serial_reopen` 真正到达 MTF-02P 串口读取器。该操作只关闭并重新打开 Luckfox 侧的 UART 文件描述符、清空主机侧接收状态；它不切断 MTF-02P 电源，也不保证模块自身故障能够恢复。重开后仍要通过新的有效光流/测距样本确认数据恢复。

`flight_app` 只负责绑定和调度，不负责选择视觉目标、设计任务状态机或修改飞控 CLI 配置。
