# apps

放置可执行程序入口。入口负责初始化平台、启动线程和处理退出，不在这里实现具体控制算法。

应用入口应按以下顺序组装：

1. 打开并初始化 MSP、MTF-02P 和摄像头 provider（例如 `v4l2_raw10`）；
2. 创建 `SensorManager`；
3. 选择一个实现了 `MissionTask` 的任务模块；
4. 用 [`flight_app_init`](../src/app/flight_app.h) 绑定任务、传感器和 MSP 输出配置；
5. 用 `flight_app_enable_safety()` 注册安全运行时并提供观测策略，再调用 `flight_app_bind_sensor_flow_serial_reopen()` 绑定光流串口重开操作；
6. 若启用激光离地判定，调用 `flight_app_enable_airborne_detection()` 配置测距门限、连续有效样本数和最大样本间隔；当前门限为 100 mm、确认样本数为 5。MTF-02P 官方资料标注数据频率 50 Hz，名义更新间隔约 20 ms，因此第 1 个到第 5 个样本约跨 80 ms；115200 是 UART 波特率，不代表更新周期。当前约定最大样本间隔为 40 ms：漏掉一帧后保留已累计样本，间隔超过 40 ms 则重置候选状态。
7. 若启用空中翻倒停桨，需确保 `flight_app_enable_arm()` 已启用且 MSP 输出包含油门/AUX3，再调用 `flight_app_enable_inverted_fall()` 配置总倾角阈值和持续确认时间。当前约定为总倾角超过 120°并持续 0.6 s（`confirm_duration_us = 600000`）后请求停桨；恰好 120°不触发。
8. 在主循环中先调用 `flight_app_step()`，再把 `flight_app_recovery_output()` 返回的恢复结果交给 `flight_app_apply_recovery()`。

第 6 步让安全层发出的 `request_flow_serial_reopen` 真正到达 MTF-02P 串口读取器。该操作只关闭并重新打开 Luckfox 侧的 UART 文件描述符、清空主机侧接收状态；它不切断 MTF-02P 电源，也不保证模块自身故障能够恢复。重开后仍要通过新的有效光流/测距样本确认数据恢复。

`flight_app` 只负责绑定和调度，不负责选择视觉目标、设计任务状态机或修改飞控 CLI 配置。
