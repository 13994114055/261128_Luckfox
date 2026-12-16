# MirocFly 当前系统架构与任务规划

状态：公共架构规划，尚未完成完整实机联调。

## 1. 目标范围

当前系统需要支持三种起飞前确定的任务：

```text
1. 倾斜门框穿越
2. 竖直门框穿越
3. 移动灯视觉跟随（加分任务）
```

两种门框是必须任务。移动灯跟随是可选任务。任务类型可以在起飞前通过 NFC、配置变量、串口或人工开关写入；起飞后由任务调度器选择对应执行器。

所有任务都可能在飞行途中受到不可预测的冲击，因此安全监督和恢复不能属于某一个任务，而必须作为公共能力持续运行。

## 2. 分层架构

```text
任务选择层
  MissionSelector
        ↓
任务执行层
  TransitTask（倾斜门框、竖直门框）
  LightTrackTask（移动灯跟随）
        ↓
统一控制意图
  ControlIntent
        ↓
通用安全监督层
  FlightHealthMonitor
  SafetySupervisor
        ↓ 可覆盖或限制控制意图
恢复执行层
  RecoveryManager
  PositionHold / EmergencyLand
  LandingDetector / InversionDetector
  AntiTurtleController
        ↓
MSP 输出层
        ↓
Lyi F722 / Betaflight
```

公共传感器链路保持不变：

```text
摄像头 + MTF-02P + F722 IMU/姿态/角速度/飞控状态
        ↓
SensorManager
        ↓
SensorSnapshot
        ↓
任务模块和安全监督模块
```

任务模块和安全监督模块都只能读取 `SensorSnapshot`，不能各自打开摄像头、光流设备或 MSP 串口。

## 3. 任务类型

```c
typedef enum {
    MISSION_INCLINED_GATE = 1,
    MISSION_VERTICAL_GATE = 2,
    MISSION_LIGHT_TRACK   = 3
} MissionType;
```

### 3.1 倾斜门框

当前固定参数假设：

- 门框法向相对水平向上约 15°；
- 旋转直径 550 mm，半径 275 mm；
- 角速度约 0.8 rad/s；
- 无人机穿门速度暂按 2.0 m/s。

这些参数属于任务配置和实验假设，尚未完成实机标定。

### 3.2 竖直门框

竖直门框使用同一个 `TransitTask`，只替换目标配置。它的法向为水平方向，也需要考虑门框闭合和实际撞击。

两种门框共用：

```text
READY_TO_TRANSIT
→ ACCELERATE
→ COMMIT
→ CROSSING_COMPLETE 或 IMPACT_DETECTED
→ ATTITUDE_RECOVER
→ BRAKE_TO_ZERO
→ POSITION_HOLD
→ HANDOFF
```

撞击是允许发生的任务事件。只有检测到真实撞击后，才停止继续执行穿门轨迹并进入恢复；撞击前不因为预测门会关闭而主动取消。

### 3.3 移动灯跟随

移动灯任务通过视觉估计灯相对于无人机的误差，持续保持预定相对位置。灯可以在导轨上做不规则运动，例如近似正弦变化速度，因此任务不能只使用一次性目标位置。

```text
TARGET_LOCK
→ RELATIVE_POSITION_TRACK
→ 持续更新视觉误差
→ 目标丢失、任务结束或安全监督接管
```

移动灯跟随不使用门框撞击流程，但必须始终受 `SafetySupervisor` 监督。

## 4. 队友接口边界

队友模块不需要实现门框控制器或安全恢复器，只需要向公共任务接口提供：

```text
target_type
 target_observation
 target_detected
 ready_to_execute
 start_position_reached
```

其中：

- `target_type` 选择 1、2、3；
- 对门框任务，`ready_to_execute` 表示目标确认、启动位置到达、方向和姿态稳定；
- 对移动灯任务，`target_observation` 持续提供灯的视觉位置、置信度和时间戳；
- 具体视觉模型、目标搜索和启动位置计算留在队友模块内部。

任务执行器完成后返回：

```text
TASK_COMPLETE
IMPACT_RECOVERED
TARGET_LOST
TASK_ABORTED
SAFETY_OVERRIDE
```

## 5. 通用安全监督

`SafetySupervisor` 在所有任务期间运行，不依赖任务模块是否报告撞击。它观察：

- 姿态角和角速度是否超限；
- 光流速度和测距是否突然异常；
- 高度是否快速下降；
- 控制指令是否持续饱和；
- 实际姿态响应是否跟不上控制意图；
- 传感器是否失效或时间戳过期。

它需要区分两类事件：

```text
可建模撞击：TransitTask 预期可能发生 → 门框撞击恢复
不可预测受击：SafetySupervisor 发现飞行健康恶化 → 通用恢复
```

不可预测受击未必有清晰的撞击脉冲，因此不能只依赖 `impact_detector`。`impact_detector` 仍用于门框任务的快速事件判断，而 `FlightHealthMonitor` 负责持续判断是否失控或正在坠落。

## 6. 恢复管理

```text
NORMAL_FLIGHT
  └─ HEALTH_DEGRADED
       ├─ 姿态可控 → ATTITUDE_RECOVER
       ├─ 速度异常 → BRAKE / HOLD
       ├─ 高度快速下降 → EMERGENCY_LAND
       └─ 控制失效或落地 → CRASHED_OR_GROUNDED

ATTITUDE_RECOVER
  ├─ 恢复成功 → POSITION_HOLD
  └─ 恢复失败 → EMERGENCY_LAND

CRASHED_OR_GROUNDED
  ├─ 机体正置 → TAKEOFF_CHECK
  ├─ 机体倒置 → ANTI_TURTLE
  ├─ 未确认落地 → WAIT_AND_OBSERVE
  └─ 翻正成功 → TAKEOFF_CHECK

TAKEOFF_CHECK
  ├─ 姿态正常且顶部空间安全 → REARM / TAKEOFF
  └─ 障碍物或状态不明 → SAFE_STOP
```

`RecoveryManager` 负责状态转换和恢复顺序，不负责直接绕过飞控安全机制。

反乌龟能力由 F722/Betaflight 通过发射机通道配置提供。主机侧只需要定义：

- 是否请求反乌龟；
- 请求持续时间和退出条件；
- 翻正后是否重新进入起飞检查。

当前不能把“已配置反乌龟”当成“已完成自主翻正验证”。仍需在拔桨和低风险环境中确认通道映射、触发权限和退出行为。

## 7. `main` 与应用分支的边界

应进入 `main` 的公共内容：

- `MissionSelector` 和固定任务类型枚举；
- `SensorSnapshot` 和 `SensorManager`；
- `FlightHealthMonitor` 接口；
- `SafetySupervisor` 状态骨架；
- `RecoveryManager` 接口；
- 定点、紧急降落、落地检测、倒置检测和反乌龟能力的抽象接口；
- `FlightRuntime` 中任务输出经过安全监督再进入 MSP 的执行顺序。

保留在个人或功能分支的内容：

- YOLO 模型和目标搜索实现；
- 启动位置计算；
- 两种门框的具体速度曲线和撞击阈值；
- 移动灯的视觉跟踪控制律；
- 当前机体专用的恢复阈值；
- F722 实机参数和试飞策略。

公共框架只定义接口、数据结构、优先级和可测试的状态骨架；实测阈值和具体任务策略必须在应用分支验证后再提 Pull Request。

## 8. zzp 目标监测与搜索接入

`target_search.h` 定义公共搜索上下文、视觉关联结果、请求/授权/转换版本、监测事件及交接契约。`SensorSnapshot` 由公共提供者附加这些数据，任务不打开设备。`FlightRuntime` 可在开机无任务、导航和执行器期间执行常驻 observer，并在发送前调用公共最终仲裁。

`target_monitor`、`search_coordinator` 和 `target_research` 按新版策略分别负责事实监测、搜索协议协调及获准后的搜索动作。搜索目的 A/B/C 在同一活动请求中保持，只有明确批准的转换事件改变目的；重新授权不新建请求、不重置总期限。当前动作限定为保持位置/高度和偏航扫描，允许集合与后续扩大预留接口。

这些是 zzp 本地功能及必要的公共接口变更，不代表完整起飞/出库、MissionSelector、SafetySupervisor、RecoveryManager、目标关联或实机控制已经实现。公共接口与运行时变更应与负责人单独审查。详见 [`target_search_implementation.md`](target_search_implementation.md)。

## 9. 启动协议与视觉分层

红灯检测通过共享CameraFrame写入 `SensorSnapshot.raw_vision`；独立关联/质量提供者及采集时航向上下文经target_vision_adapter生成搜索 `vision`。两层分别保存，检测成立不等于身份可信或允许交接。运行时依次执行公共上下文、原始视觉、搜索适配、常驻观察、任务、最终公共仲裁和唯一发送。

StartupSession与ApplicationSupervisor属于应用生命周期及协议层。会话计时独立于传感器读取成败，事件经当前实例许可校验并完成异步防重跑记录后才可派发。OBSERVE不调用考核观察或任务。监督器把运行时错误交给公共fault_step，不替代SafetySupervisor或RecoveryManager。

Linux入口首先取得全运行期设备锁；退出需公共层确认落地解锁且动作结束或独立接管，并等待线程、设备和存储工作线程停止。公共实机提供者尚未接齐时默认绑定拒绝运行。接口和主机验证见[中期启动实现](midterm_startup_implementation.md)。
