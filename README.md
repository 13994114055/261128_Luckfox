# MirocFly Luckfox SoC

这是 MirocFly 新一代上位机的独立 Git 仓库，面向 Luckfox / RV1103 类 SoC。它负责相机采集、视觉输入、任务逻辑和与飞控的通信；飞控负责姿态稳定、电机执行和最终安全。

## 当前状态（2026-12-05）

- 公共框架已经合并到远端 `main`：MSP v1/v2、MTF-02P、摄像头 provider、飞控状态快照、`SensorManager`、任务/运行时接口和旧定点核心适配器都已具备。
- 目标搜索模块已提供常驻目标监测、搜索请求协调与 `target_research` 主机实现，公共上下文、观察和输出仲裁通过回调接入；实际视觉关联、安全恢复和控制合成由对应模块提供。
- 门框任务模块已包含速度 profile、撞击检测器和“刹停 → 恢复水平 → 定点”的恢复状态骨架。
- 项目按主机 mock/离线测试、板端验证和飞行联调逐步验证，尚未完成 Luckfox 与 Lyi F722 的完整联调。各模块的验证范围和结果见相应文档。
- 下位机是 Lyi F722 + Betaflight + AM32 四合一 + 4× DJI Neo1 电机。硬件已能独立稳定飞行约 2 分 40 秒，但上位机对接尚未完成。
- `drone/` 是只读参考工程，只借鉴 SDK、目录和硬件验证方法，不沿用其业务状态机、控制参数或任务逻辑。

任务规划包括倾斜门框穿越、竖直门框穿越和可选的移动灯视觉跟随。目标搜索、视觉识别、启动位置规划、任务执行及安全恢复按模块分工，通过公共接口协作。门框任务当前采用目标速度 **2.0 m/s**、旋转直径 **550 mm**、角速度约 **0.8 rad/s** 作为开发假设，具体参数需经实机标定。

## 软件分层

```text
apps/                         # 可执行程序入口和生命周期管理
include/interfaces/           # SensorSnapshot、ControlIntent 等公共数据结构
include/transport/msp/        # MSP 对外接口
src/platform/camera/          # V4L2/RAW10 provider
src/transport/msp/            # MSP v1/v2 编解码、串口和遥测
src/sensors/                  # MTF-02P、飞控状态和 SensorManager
src/estimation/               # 光流、测距、姿态组合估计（逐步实现）
src/control/                  # ControlIntent 和定点控制适配
src/mission/                  # 任务契约、穿越/跟随任务、撞击检测/恢复骨架
tests/                        # 主机侧单元测试和编译检查
docs/                         # 架构、SDK、硬件验证和任务设计
vendor/                       # SDK/BSP 获取记录，不放 SDK 本体
```

公共数据流固定为：

```text
驱动/通信 → SensorManager → SensorSnapshot
                                      ↓
                               MissionTask
                                      ↓
                               ControlIntent
                                      ↓
                               MSP 输出层 → 飞控
```

任务模块不能直接打开摄像头、读取串口或发送 MSP；所有成员的导航代码都通过同一组公共接口读取摄像头、光流、测距和飞控状态。

## 主机侧验证

在本仓库根目录执行：

```bash
make -C tests clean
make -C tests
./tests/mtf02_test
./tests/raw10_test
./tests/doorframe_profile_test
./tests/impact_detector_test
./tests/impact_recovery_test
./tests/position_hold_adapter_test
./tests/msp2_proto_test
./tests/msp_tele_test
./tests/msp_control_output_test
./tests/mission_task_test
./tests/flight_runtime_test
./tests/target_monitor_test
./tests/target_research_test
./tests/target_search_runtime_test
./tests/midterm_assessment_test
./tests/flight_state_snapshot_test
./tests/sensor_manager_test
make -C tests clean
```

这些测试验证协议、数据转换、接口边界和纯数学任务逻辑，不等同于飞行验证。涉及接电池、改飞控配置、装桨和试飞时，必须另做风险记录。

## SDK、硬件和部署

- SDK/BSP 获取记录：[`docs/sdk.md`](docs/sdk.md) 和 [`vendor/sdk-manifest.json`](vendor/sdk-manifest.json)。
- 板级只读核验：[`docs/hardware-validation.md`](docs/hardware-validation.md)。
- 架构边界：[`docs/architecture.md`](docs/architecture.md)。
- 门框任务设计：[`docs/doorframe_transit_design.md`](docs/doorframe_transit_design.md)。
- 当前目标与规划单一入口：[`docs/doorframe_mission_plan.md`](docs/doorframe_mission_plan.md)。
- 系统架构与公共安全层：[`docs/system_architecture.md`](docs/system_architecture.md)。
- 目标搜索策略与接入：[`docs/target_search_strategy.md`](docs/target_search_strategy.md)、[`docs/target_search_implementation.md`](docs/target_search_implementation.md)。
- 单机考核方案与接入：[`docs/midterm_assessment.md`](docs/midterm_assessment.md)、[`docs/midterm_assessment_implementation.md`](docs/midterm_assessment_implementation.md)。当前提供主机流程与扇区搜索，真实视觉和公共动作执行仍待接入。
- 当前开发约定：[`docs/development.md`](docs/development.md)。

完整 SDK、交叉工具链、板端库、图像、日志和构建产物都不提交到本仓库。应用部署必须先主机编译，再上传临时目录并做板端只读自检。

## 分支协作

| 分支 | 职责 |
|---|---|
| `main` | 公共框架、统一接口和经过验证的共同基线 |
| `zzp` | 目标监测、目标搜索及丢失目标重搜策略 |
| `zzx` | 门框穿越、撞击检测及相关任务恢复 |
| `cxy` | 视觉感知、目标检测后端及基于角点的目标位姿解算 |
| 其他功能分支 | 按团队分工维护对应任务、平台适配或实验功能 |

各功能分支以 `main` 为共同基线独立迭代，通过公共接口协作。开发前检查工作区并执行 `git fetch origin`，将适用的公共更新合入功能分支。

功能通过主机测试和必要硬件验证后，通过 Pull Request 合并到 `main`。涉及公共接口的修改应说明兼容性，并与使用该接口的模块维护者同步。

`zzp`、`zzx`、`cxy` 等长期功能分支由对应维护者管理。`codex/framework-main` 等临时集成分支按团队流程维护，持续开发使用对应功能分支。

父目录中的 `drone/` 是独立的只读 Git 仓库；本仓库不修改、不提交、不上传它的内容。
