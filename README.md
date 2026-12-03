# MirocFly Luckfox SoC

这是 MirocFly 新一代上位机的独立 Git 仓库，面向 Luckfox / RV1103 类 SoC。它负责相机采集、视觉输入、任务逻辑和与飞控的通信；飞控负责姿态稳定、电机执行和最终安全。

## 当前状态（2026-12-03）

- 公共框架已经合并到远端 `main`：MSP v1/v2、MTF-02P、摄像头 provider、飞控状态快照、`SensorManager`、任务/运行时接口和旧定点核心适配器都已具备。
- `zzx` 是当前门框/安全功能分支；功能基线提交为 `d3b3df5`。已加入门框速度 profile、`doorframe_transit`、撞击检测/恢复骨架，以及通用安全监督。
- `src/safety/` 已提供健康观测、姿态稳定判定、安全分类、恢复编排、解锁、测距离地和翻倒停桨模块；`FlightApp` 提供可选绑定入口。MTF-02P 串口重开由读取线程串行处理，不切断传感器供电。
- 当前离地配置约定为测距严格大于 100 mm、连续 5 个新鲜有效样本，样本间隔超过 40 ms 重置候选；空中总倾角严格超过 120°并持续 0.6 s 才锁存停桨请求。
- **已知缺口**：恢复输出尚未翻译为姿态恢复/定点/降落控制量；降落状态没有可达触发路径；姿态恢复状态没有超时；`apps/` 尚无自主任务主程序。详见 [`docs/handoff_2026-12-03.md`](docs/handoff_2026-12-03.md)。
- 25 个可执行主机测试及编译检查通过；当前仍是主机 mock/离线验证，尚未完成 Luckfox 与 Lyi F722 的完整实机联调。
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
src/mission/                  # 任务契约、门框穿越、撞击检测/恢复骨架
src/safety/                   # 传感器健康、安全分类、解锁与恢复状态
tests/                        # 主机侧单元测试和编译检查
docs/                         # 架构、SDK、硬件验证和任务设计
vendor/                       # SDK/BSP 获取记录，不放 SDK 本体
```

公共数据流固定为：

```text
设备驱动 / MSP → SensorManager → SensorSnapshot
                                  ├→ MissionTask → MissionStepOutput
                                  └→ SafetyRuntime → RecoveryManager
                                       安全覆盖 → MSP 输出 → F722
```

任务模块不能直接打开摄像头、读取串口或发送 MSP；所有成员的导航代码都通过同一组公共接口读取摄像头、光流、测距和飞控状态。

## 主机侧验证

在本仓库根目录执行：

```sh
make -C tests
for test in tests/*_test; do
  [ -x "$test" ] || continue
  "$test" || exit 1
done
```

这些测试验证协议、数据转换、接口边界和纯数学任务逻辑，不等同于飞行验证。涉及接电池、改飞控配置、装桨和试飞时，必须另做风险记录。

## SDK、硬件和部署

- SDK/BSP 获取记录：[`docs/sdk.md`](docs/sdk.md) 和 [`vendor/sdk-manifest.json`](vendor/sdk-manifest.json)。
- 板级只读核验：[`docs/hardware-validation.md`](docs/hardware-validation.md)。
- 架构边界：[`docs/architecture.md`](docs/architecture.md)。
- 新会话交接：[`docs/handoff_2026-12-03.md`](docs/handoff_2026-12-03.md)。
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
