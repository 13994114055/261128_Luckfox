# 摄像头平台层

这里放摄像头设备的生命周期和像素格式适配，不放目标识别或任务决策。

- `v4l2_raw10.*`：V4L2 多平面 RAW10 provider，使用 MMAP 缓冲并实现 `SensorManager` 所需的 `sensor_camera_read_fn` 回调。
- `raw10.*`：RAW10 解包和 NV12 转换。它是纯内存函数，不打开设备。

`v4l2_raw10_read()` 返回的帧缓冲由 provider 持有，直到下一次读取或关闭 provider 前有效。视觉模块若要长期保存图像，必须在自己的接口层复制数据或完成处理后再触发下一次读取。

当前 provider 只覆盖 V4L2/CIF RAW10。Luckfox 的 scpcom/SDK 取帧应实现同一回调边界，再通过 `sensor_manager_set_camera()` 注册；不应让任务模块直接调用 SDK。
