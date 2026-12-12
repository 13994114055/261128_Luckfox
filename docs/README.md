# 文档索引与交接规则（2026-12-10）

## 最短阅读路径

1. 根目录 `AGENTS.md`：范围、权限与协作规则。
2. `handoff_2026-12-10.md`：当前代码、用户决定、最后已知板端状态、验证和下一步。
3. `../apps/first_stage_flight/README.md`：正式入口、构建、profile及控制权限。
4. `first_stage_acceptance_2026-12-09.md`：已整理的完整400mm/1m跨台阶验收要求。
5. 按下表查专题；不需要逐篇重读历史或重复诊断。

状态优先级：当前源码/实际核验事实 → 12月10日交接 → 专题说明 → 旧日期记录。
用户最新决定优先于旧方案。测试通过只能证明覆盖范围，历史板端结果不是实时状态。
文档中的命令是说明，不单独构成硬件操作授权；旧启动/飞控修改/刷写命令不可照抄。

## 当前开发与架构

| 文件 | 用途与边界 |
| --- | --- |
| `../README.md` | 项目概要、数据流、验证入口 |
| `development.md` | 开发与提交约定；当前未提交工作必须一并交接 |
| `architecture.md` | 模块、数据及控制边界；进度以当前交接为准 |
| `system_architecture.md` | 系统目标架构，包含未实现规划 |
| `../include/README.md` | 公共接口导航 |
| `../src/README.md` | 源码目录导航 |
| `../src/control/README.md` | 控制目录导航 |
| `../src/control/position_hold/README.md` | Z/XY反馈、估计及组合控制细节；含历史演进 |
| `../src/estimation/README.md` | 估计模块导航 |
| `../src/mission/README.md` | 任务接口与高度/运动目标 |
| `../src/sensors/mtf02/README.md` | Micolink/MSPv2、测距与光流输入 |
| `../src/transport/msp/README.md` | MSP通信与控制输出；105读回RPYT/200发送RPTY不可混用 |
| `../tests/README.md` | 测试入口、覆盖范围与mock限制 |

## 应用、平台与硬件

| 文件 | 用途与边界 |
| --- | --- |
| `../apps/README.md` | 正式应用与探针导航 |
| `../apps/first_stage_flight/README.md` | 当前正式起降应用，不自动授权控制 |
| `../apps/mtf02_probe/README.md` | 已有光流/测距探针，按需复用 |
| `../apps/msp_attitude_probe/README.md` | 已有姿态只读探针 |
| `../apps/msp_gyro_probe/README.md` | 已有gyro诊断；诊断不等于控制准入 |
| `../apps/sensor_manager_probe/README.md` | 已有SensorManager探针 |
| `../apps/sensor_pair_probe/README.md` | 已有联合数据采集探针 |
| `../apps/camera_probe/README.md` | 相机探针，非本轮起降主线 |
| `../src/platform/camera/README.md` | 相机平台说明 |
| `../scripts/README.md` | 脚本导航，不复用旧临时ARM脚本 |
| `sdk.md` | 工具链/BSP边界，不在SDK做当前功能开发 |
| `hardware-validation.md` | 硬件核验方法与历史证据，不代表当前在线检查 |
| `board_bringup_sd_rndis.md` | SD尝试、USB/SSH及UART历史；当前实际运行Flash Buildroot，不需重刷 |
| `msp_control_handoff_audit.md` | 通道/模式/接管审计历史；动态急停与退出契约仍不完整 |

## 验收、后置规划与接口提案

| 文件 | 用途与边界 |
| --- | --- |
| `first_stage_acceptance_2026-12-09.md` | 12月10日整理的当前首飞验收，不是实飞通过报告 |
| `impact_event_protocol.md` | 受击事件提案，0x2F31不是已验证FC命令 |
| `doorframe_mission_plan.md` | 后续门框任务和队友接口规划，非当前首飞任务 |
| `doorframe_transit_design.md` | 门框穿越设计历史，非已完成实机能力 |

队友搜索策略仍是外部文件 `/home/user/Downloads/无人机目标搜索与恢复策略.md`；
本仓库未实现A/B/C搜索状态机、未冻结TargetObservation，不随本次起降交接扩展。

## 历史交接（只查证据）

| 文件 | 查阅目的 |
| --- | --- |
| `handoff_2026-12-10.md` | 当日用户决策、起降实现、部署与失败尝试时间链；多段“最新”已归档 |
| `handoff_2026-12-08.md` | MSP身份、通道配置/静态对照、传感器及板端详细记录 |
| `handoff_2026-12-04.md` | 安全/恢复接口与主机链路背景 |
| `handoff_2026-12-03.md` | 更早公共框架/门框状态机背景 |

## 交接时必须随工作区保留的内容

最新源码、测试和文档有大量未提交/未跟踪文件；不要只传Git提交或只复制docs。
根目录 `AGENTS.md` 当前被Git忽略，也需随本地工作区保留，不能假定拉取会带上。
镜像、SDK、编译产物不当源码提交；`captures/`日志和板端备份不随Git携带，需要
交接真实尝试证据时另行保留。不要把凭据或私有板端日志写入公开文档。
下一次功能修改后更新当前交接及对应专题，不再在所有入口堆叠“最新补充”。
