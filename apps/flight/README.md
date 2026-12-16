# 飞行应用入口

`main.c`组装中期启动协议与公共运行时。它不实现飞控控制律、设备驱动或安全恢复。

在仓库根目录用 `make -C tests flight_entry` 构建Linux主机入口；`./tests/flight_entry --check` 只检查编译配置，不打开设备。默认返航高度未配置，检查返回2；部署配置位于 `include/app/startup_config.h`。

实机公共集成提供强定义 `flight_platform_bind(FlightPlatform *)`，覆盖默认失败的弱定义。绑定只填写回调/配置，不打开设备；后续独立sample逐步初始化公共依赖并接收外部事件。绑定方读取同一个platform.startup中的运行期boot/process UUID，并统一使用公共单调时钟。

回调必须包括独立公共采样、共享快照、公共上下文、公共观察、最终安全仲裁、唯一发送、公共故障和受控停止；MIDTERM还需原始视觉及搜索适配。公共观察不能内嵌考核observe。就绪条件和许可来源必须是真实公共服务。

接齐并完成硬件验证后，部署入口形式为 `flight_entry --run LOCK_PATH RECORD_PATH`。LOCK_PATH必须是该设备集合所有模式共用的固定绝对路径，不能按场景、进程或轮次变化。记录路径应位于支持原子rename及fsync的持久目录，记录缺失不会自动创建轮次。

主入口先取锁；SIGINT/SIGTERM只请求受控退出。公共层批准退出且线程/设备/存储工作线程停止后才释放锁。默认程序缺少公共绑定，不能自动起飞。

接口和验证详情见 [启动实现说明](../../docs/midterm_startup_implementation.md)。
