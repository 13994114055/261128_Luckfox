# 视觉感知

当前后端为用户提供的C语言红色双灯条检测，无YOLO或NPU依赖。

- `red_lamp/vision.c/.h`：提取的单帧NV12检测算法，保留原阈值与可选NEON路径。
- `red_lamp_vision.c/.h`：共享CameraFrame适配、RAW10复用、stride/长度与帧时间检查、结果缓存及来源标记。
- `include/interfaces/vision_observation.h`：纯像素观测契约，区分处理状态、完整灯对、中心点灯对和原始评分。
- `target_vision_adapter.c/.h`：消费显式关联/质量与采集时上下文，将原始观测适配到搜索契约。

由应用绑定`flight_app_set_vision_provider`更新`SensorSnapshot.raw_vision`，再绑定`flight_app_set_target_vision_adapter`更新搜索使用的`SensorSnapshot.vision`。两层在常驻观察及任务之前运行，分别保留结果。视觉不打开相机，不发送控制，不提供未经关联的目标身份或任务就绪判定。缺少真实关联提供者时不伪造可信候选。检测核心使用共享静态工作区，整个进程中必须串行调用。

默认640×480，来源样例单独使用320×240编译。详见[`docs/red_lamp_vision.md`](../../docs/red_lamp_vision.md)。
