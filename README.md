# MirocFly Luckfox SoC

Luckfox/RV1103 是当前唯一开发中的上位机，负责传感器数据汇总、任务决策、安全仲裁和 MSP 控制意图输出。Lyi F722 / Betaflight 负责姿态稳定、混控和电机执行。

## 当前状态（2026-12-10）

先读 [当前交接](docs/handoff_2026-12-10.md)，全部文档见 [文档索引](docs/README.md)。
历史“最新补充”不再作为启动或开发依据。

当前主线是完整400mm起飞→沿起飞朝向前飞约1m跨台阶且保持原高度参考→终点降落，
自转后置。Z/XY独立控制，任务层决定轨迹。正式入口为 `apps/first_stage_flight`，
默认不发RC；显式控制仍须CH6高→低、CH7低、低油门及新鲜未解锁/稳定IMU准入。

最新FirstStage起飞斜坡已在本地主机实现：实际ARM允许后1000起步，每100ms加50，
封顶1770；成功发送才推进，原1s盲区预算加最短1.6s斜坡预算，总起飞超时不变。
手动ARM与地面DISARM冲突时拒发；不代表支持已解锁接管或已查清CH6停桨全部原因。

新版未上传/启动；旧版曾部署并尝试控制，发过1770，不得写成“从未部署/解锁”。
旧PID2518已在地面确认后结束；当前板端实时状态本轮未核验。UART3/4自使能由用户
此前重新上电确认，运行镜像为Flash Buildroot，不是历史SD/Ubuntu尝试。

12月10日本轮37个现有测试程序全部通过，host-check和ARM构建通过；不证明实飞。
1700及其余profile仍是候选，正常落地是用户接受的盲区/IMU启发式，不是可靠触地证据。
普通空中故障不得解除解锁；翻倒和明确正常降落停桨是限定例外。动态接管与急停、
传感器尺度/时延、真实闭环和完整任务实飞均未完成验证。详见交接中的风险与下一步。

## 数据流与代码分层

```
相机 / MTF-02P / F722 MSP
             ↓
SensorManager → SensorSnapshot
             ├→ MissionTask → MissionStepOutput
             └→ SafetyRuntime → SafetySupervisor → RecoveryManager
                                                  ↓
                                       Recovery ControlIntent
                                                  ↓
                                               MSP → F722
```

- apps/：应用入口与生命周期。
- include/interfaces/：SensorSnapshot、任务输出、控制和恢复接口。
- src/platform/、src/transport/：设备适配和 MSP。
- src/sensors/、src/estimation/：传感器数据与状态快照。
- src/mission/：任务契约、门框穿越、撞击检测/恢复状态。
- src/safety/：健康观测、安全分类、恢复编排、解锁/离地/翻倒检测。
- src/control/：控制意图和定点适配器。
- tests/：主机侧协议、接口和逻辑验证。

任务和安全模块只读 SensorSnapshot，不直接打开相机/串口或发送 MSP。SensorManager 是设备数据的统一入口。

## 从哪里开始读

- 新 Agent 与范围：AGENTS.md。
- 最新交接与下一步：docs/handoff_2026-12-10.md；文档分类：docs/README.md。12月9日及更早交接只作历史证据。
- 受击事件接口提案：docs/impact_event_protocol.md。
- 架构分层：docs/architecture.md。
- 门框目标与接口：docs/doorframe_mission_plan.md。
- 系统目标规划：docs/system_architecture.md；其中规划内容不代表已实现。
- SDK/BSP：docs/sdk.md；硬件只读核验：docs/hardware-validation.md。
- SD 镜像写入与 RNDIS/SSH：docs/board_bringup_sd_rndis.md。
- 测试入口和测试含义：tests/README.md。

不要逐份遍历历史 LicheeRV/G473 文档、drone/ 或上游 SDK 的 README；按具体任务需要查证即可。

## 主机验证

在本仓库根目录：

```sh
make -C tests
for test in tests/*_test; do
  [ -x "$test" ] || continue
  "$test" || exit 1
done
```

主机测试只验证其覆盖的协议、接口、纯逻辑和 mock，不等于板端实时性、Betaflight 接管或飞行验证。对当前未提交代码，先运行对应测试并记录结果。

## 分支与仓库

本目录是独立 Git 仓库，父目录的项目 README/AGENTS 只作总览。main 是公共框架基线，zzx 是当前门框/安全功能分支。不要重置、清理或强推覆盖已有工作；新改动按主题拆分并完成对应验证后再提交。
