# 任务接口层

`mission_task` 定义任务模块的公共调度契约。任务只接收 `SensorSnapshot`，填充 `MissionStepOutput`；它不能打开摄像头、MTF-02P 或 MSP，也不能直接发送控制指令。

`flight_runtime` 负责一次循环的固定顺序：读取快照 → 调用任务 → 发送有效控制意图。真实程序把 `read_snapshot` 接到 `SensorManager`，把 `send_control` 接到 MSP 输出适配器；测试程序可以注入 mock。

具体视觉导航、穿门、撞击和返航逻辑属于应用层，应在各自功能分支实现同一个 `MissionTask` 回调，不进入公共框架。

## 门框任务规划

`doorframe_profile` 是一个纯数学模块，用于生成从静止开始、先匀加速再匀速穿门的参考速度。它不读取传感器，也不向飞控发送指令。

当前模块的参数仍是规划假设，不能替代实测速度。得到真实 `v(t)` 后，再把 `planned_accel_mps2` 和门框前距离替换为标定值。
