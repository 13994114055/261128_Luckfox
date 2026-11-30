# 定点控制器

这里的 `drone_position_hold_core.c` 和 `drone_vertical_estimator.c` 是从只读参考工程 `drone/onboard/` 复制的已验证控制核心。复制后没有修改控制方程；新工程只通过 `position_hold_adapter.c` 把公共 `SensorSnapshot` 转成旧核心需要的输入，并把输出转换成 `ControlIntent`。

当前适配器已经复用：

- 光流轴向对齐、测距缩放和姿态补偿；
- 光流减陀螺的水平速度估计；
- 水平位置/速度闭环和积分配平；
- 目标姿态、姿态误差和陀螺阻尼；
- 高度估计、测距异常处理和降落锁存。

当前限制：陀螺历史依赖 F722 的 companion snapshot 补丁（MSPv2 `0x2F30`）。补丁存在时，`SensorManager` 会把历史样本填入 `FlightState`，适配器即可使用旧核心的时序补偿；未刷补丁时会回退到普通 `MSP_ATTITUDE`，并让核心安全地走“无历史队列”路径。

这个模块不读取摄像头、不打开串口、不决定任务状态。任务状态机以后只负责选择何时调用它；MSP 输出层负责把 `ControlIntent` 转成具体通道值。
