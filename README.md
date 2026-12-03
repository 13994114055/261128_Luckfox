# MirocFly Luckfox SoC

这是 MirocFly 新一代上位机的独立 Git 仓库，面向 Luckfox / RV1103 类 SoC。它负责相机采集、视觉输入、任务逻辑和与飞控的通信；飞控负责姿态稳定、电机执行和最终安全。

## 当前状态（2026-12-02）

- 公共框架已经合并到远端 `main`：MSP v1/v2、MTF-02P、摄像头 provider、飞控状态快照、`SensorManager`、任务/运行时接口和旧定点核心适配器都已具备。
- `zzx` 是当前门框应用开发分支，远端最新提交为 `463fac1`；已加入门框速度 profile、**穿门执行器 `doorframe_transit`**、撞击检测器，以及“刹停 → 恢复水平 → 定点”的恢复状态骨架。
- **安全链路已接入应用**：`src/safety/`（健康观测、姿态稳定判定、安全监督、恢复状态机、`SafetyRuntime`）通过 `flight_app_enable_safety()` 挂进每拍主循环；串口重开走 `mtf_link` 的序号式重开，不切断传感器供电。
- **已知缺口**（不要当成已具备）：恢复动作目前只产出标志位、没有翻译成 `ControlIntent`；`request_landing` 没有置位路径，降落状态实际不可达；`ATTITUDE` 恢复态无超时。详见 `AGENTS.md` 的“已知缺口”。
- 主机侧测试全部通过；当前代码仍是主机 mock/离线验证，尚未宣称已在 Luckfox 与 Lyi F722 上完成完整联调。
- 下位机是 Lyi F722 + Betaflight + AM32 四合一 + 4× DJI Neo1 电机。硬件已能独立稳定飞行约 2 分 40 秒，但上位机对接尚未完成。
- `drone/` 是只读参考工程，只借鉴 SDK、目录和硬件验证方法，不沿用其业务状态机、控制参数或任务逻辑。

当前应用小目标是：在公共接口之上完成固定门框穿越任务的速度规划、撞击判定和受击恢复；门框目标速度暂按 **2.0 m/s**，门框旋转直径暂按 **550 mm**、角速度约 **0.8 rad/s**。这些都是开发假设，不是实机标定结论。队友负责目标搜索、YOLO 和启动位置，门框模块通过交接接口接入，不改队友内部逻辑。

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
./tests/mtf_link_test
./tests/raw10_test
./tests/doorframe_profile_test
./tests/impact_detector_test
./tests/impact_recovery_test
./tests/doorframe_transit_test
./tests/attitude_health_test
./tests/safety_runtime_test
./tests/safety_supervisor_test
./tests/recovery_manager_test
./tests/safety_pipeline_test
./tests/health_observation_test
./tests/position_hold_adapter_test
./tests/msp2_proto_test
./tests/msp_tele_test
./tests/msp_control_output_test
./tests/mission_task_test
./tests/flight_runtime_test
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
- 当前开发约定：[`docs/development.md`](docs/development.md)。

完整 SDK、交叉工具链、板端库、图像、日志和构建产物都不提交到本仓库。应用部署必须先主机编译，再上传临时目录并做板端只读自检。

## 分支协作

- `main`：公共、可复现的基线；只通过 Pull Request 合并已测试功能。
- `zzx`：当前门框/撞击应用开发分支。
- `zzp` 和其他队友分支：各自独立开发，互不影响。
- 每天开发前先 `git fetch origin` 并更新自己的分支；功能测试通过后再提交和 push。
- 不要删除 `zzx`，也不要在临时的 `codex/framework-main` 分支上继续开发。

父目录中的 `drone/` 是独立的只读 Git 仓库；本仓库不修改、不提交、不上传它的内容。
