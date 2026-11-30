# apps

放置可执行程序入口。入口负责初始化平台、启动线程和处理退出，不在这里实现具体控制算法。

应用入口应按以下顺序组装：

1. 打开并初始化 MSP、MTF-02P 和摄像头 provider（例如 `v4l2_raw10`）；
2. 创建 `SensorManager`；
3. 选择一个实现了 `MissionTask` 的任务模块；
4. 用 [`flight_app_init`](../src/app/flight_app.h) 绑定任务、传感器和 MSP 输出配置；
5. 在主循环中调用 `flight_app_step()`。

`flight_app` 只负责绑定和调度，不负责选择视觉目标、设计任务状态机或修改飞控 CLI 配置。
