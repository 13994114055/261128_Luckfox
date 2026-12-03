# MTF-02P 接入层

这里仅负责 MTF-02P 的 MSPv2 帧解析、CRC 校验、时间戳、测距和光流样本读取。`mtf_link` 提供一个串口后台读取线程。

解析层不决定坐标系、控制器或定点策略。`flow_scale`、安装方向和质量门限应由上层配置传入；不要把旧工程的飞行结论写进任务代码。

`mtf_link_reopen_serial()` 由后台读取线程关闭并重新打开已经配置的 UART 设备，同时清空主机侧解析状态和串口输入缓冲区。它不切断 MTF-02P 电源，也不重启传感器模块、任务、相机或飞控。`SensorManager` 通过 `sensor_manager_reopen_flow_serial()` 暴露这个操作；安全层在光流数据长时间断流时只发出 `RecoveryOutput.request_flow_serial_reopen` 意图，应用主循环再调用 `flight_app_apply_recovery()` 执行。新数据是否恢复仍须由后续有效样本判定，串口重开成功本身不代表传感器已恢复。
