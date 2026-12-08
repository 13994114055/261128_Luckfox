# 中期考核模式接入

本模块属于zzp搜索策略分支，依据`midterm_assessment.md`实现单机流程；公共起飞、导航、执行、安全恢复及降落由对应成员提供。装甲板与门框沿用同一目标含义，YOLO尚未接入。

## 接口与运行顺序

公共上下文回调填充`SensorSnapshot.assessment`、`search`及`vision`。运行时使用`midterm_assessment_observe`常驻观察，再调用`midterm_assessment_mission_task`，最后经公共`resolve_output`决定实际控制。没有最终仲裁时，运行时拒绝考核输出，不发送控制。

`include/interfaces/midterm_assessment_types.h`定义几何、公共阶段事实、动作请求与反馈。策略输出请求编号、考核编号、飞行epoch、参考编号和固定截止时间；公共层回显相同身份并提供真实完成条件。任务不打开设备、不发送MSP、不自行判断或绕过公共安全恢复。

## 初版动作约定

扇区初版采用公共导航对准左边界，再从左向右扫描。一次授权中固定中心、范围及参考编号；公共层变更授权时递增grant和permit版本。初次范围默认60°，转C扩大默认90°，只有公共层显式批准C范围后才执行；实际目标筛选沿用已有filter接口，由视觉/公共提供者限定考核允许集合。

覆盖按新视觉结果的拍摄时航向，以1°离散格记录；不把累计转角或格间空隙当作可靠视觉覆盖。参考中心或坐标改变后不套用旧格子，既有请求及考核期限保持。扩大后先补右侧新增范围，再向左补扫；请求携带边界，公共控制层须用真实动态与误差约束最终输出。

`vision.source=LIVE`才可作为考核的有效视觉输入。TEST、REPLAY、未声明来源、无新帧、推理未完成/失败不产生新确认事实；缺位会限时等待或暂停，期限继续流逝。主机测试只模拟协议输入，不连接飞控。

60秒从合法开考事件的源时间开始，恢复、重新起飞或新搜索请求不重置。到期在搜索协调/交接前关闭计分任务，收尾使用独立截止时间。正常返航请求目标为`R=(0,0,h_return)`，到达且稳定后才申请降落；落地与解除解锁都确认后才完成。

进入角度只写入几何请求；场景二是否必须严格沿向下62.5°接近，仍由导航/执行模块确认，搜索不生成对应俯仰指令。无机库为当前开发模式，不作为正式考核落库或重复架次证据。

## 公共层接入清单

| 提供方 | 接入内容 |
|---|---|
| 公共任务/安全层 | 合法开考编号及源时间、实际控制者、任务阶段、健康与恢复许可；动作请求的接收、取消和反馈 |
| 导航/里程计 | 固定场景参考编号、位姿/航向有效性、准备位置计算、左边界对准、扇区授权、到R的路线与到达条件 |
| 视觉提供方 | LIVE来源、采集时间、关联epoch、候选身份及质量、拍摄时航向及其参考编号；仅提供当前场景允许的目标或配置已有filter，并由公共层确认`candidate_set_ready` |
| 执行器 | 回显已提交交接的`execution_request_id`、`execution_proposal_id`及epoch，再提供同一次execution的结果、控制权归还、是否完成目标；EXECUTE/COMMIT期间搜索只观察 |
| 降落/公共安全层 | 局部保持与区域可用性、真实触地和解除解锁反馈；公共反乌龟及重新起飞检查 |

公共请求处理器按`assessment_id + request_id + action + epoch + scene_reference`去重和配对，持续轮询不能重启动作或延长期限。`waypoint_valid`仅在RETURN请求成立，值为R；PREPARE携带几何输入，由导航规划准备位置。`heading_valid`仅用于ALIGN。收到`cancelled_action_id`或`scoring_closed`须撤销适用动作和未提交交接；真实执行中的退出始终经过公共层。

扇区授权还应冻结`deadline_us`和`boundary_margin_deg`；修改需要新grant/permit。初版margin由公共提供者显式配置，不用主机测试值作为实机参数。控制适配器同时核对当前请求/lease、保持参考、扇区、实际角速度和最终安全输出；策略的角速度限制不构成实机不越界的保证。

运行时绑定示例（`PublicIntegration`由应用维护，不新增驱动）：

```c
/* public_update和public_resolve均接收同一个PublicIntegration上下文。 */
static int observe_midterm(void *context, SensorSnapshot *s, uint64_t now)
{
    PublicIntegration *integration = context;
    return midterm_assessment_observe(&integration->assessment, s, now);
}

runtime.task = midterm_assessment_mission_task(&integration.assessment);
flight_runtime_set_policy(&runtime, &integration,
                          public_update, observe_midterm, public_resolve);
```

策略不产生raw ControlIntent。公共仲裁器可以限制、覆盖或拒绝请求，安全层接管时本模块不发布普通动作。即使本模块进入FAILED，公共安全监督仍须持续运行；`public_finish_required`表达仍需公共处置，不表示可以停桨。

收尾阶段（RELEASE、RETURN、LAND、SAFE_FINISH）遇到安全接管、健康失效或公共上下文过期时，撤销存储的旧动作并发布取消编号。恢复健康或控制者变为HOLD不自动恢复请求；公共层须在不再接管、事实新鲜且`recovery_complete=true`时提供新的`resume_version`，高于暂停期间见到的版本。重新检查当前条件后分配新动作编号，旧完成反馈不能复用；原阶段及收尾截止时间继续生效，超时切换降级阶段也不解除等待重新授权的要求。

PREPARE／ALIGN的场景、位置、航向或授权条件失效时，立即撤销旧动作，保留阶段与截止时间等待条件恢复。ALIGN冻结完整扇区及permit版本；合法的新grant／permit替换旧请求，旧反馈不能推进状态；同grant未授权修改、版本倒退或仅增加grant而未更新permit时保持撤销。公共层在同轮收到取消编号和新请求时，先处理取消，再核对新请求。

降落目标单独记录，不直接由`hangar_enabled`决定。只有确认正常返航到R并稳定后，才可在启用机库时请求HANGAR；返航不可用、途中参考或路线失效、超时或收到失败反馈时，请求IN_PLACE（局部保持及区域可用）或SAFE_FINISH。实际动作仍由公共层批准；IN_PLACE完成不要求落库证据，也不生成落库或新增架次证明，HANGAR完成仍必须确认`hangar_landed`。

途中候选通过常驻监测结果提供给当前控制者；本版不在导航控制期间自行制动、转头或提交交接。连续视觉确认复用`target_research`，在获准搜索后执行。导航若要根据途中候选调整准备位置，仍由公共任务/导航提供者接入。

开考事件只接收一次。恢复或场内重新起飞保留原60秒截止时间；恢复必须有新公共resume版本，原搜索请求尚存时保留其预算。进程重启后没有完整阶段恢复记录时，不支持在空中重建本模块并再次请求起飞；转公共收尾流程。

应用日志记录每轮`SensorSnapshot`中的事实/请求/归还事件与`MissionStepOutput.assessment`、搜索报告，并在公共仲裁及MSP发送后记录最终意图与发送结果。图像和视频由统一提供者记录并对齐采集时间，不能延长CameraFrame缓冲区生命周期。本模块不另开文件线程或伪造有效冲击验收记录。

## 验证入口与当前边界

```sh
make -C tests midterm_assessment_test target_monitor_test target_research_test target_search_runtime_test
./tests/midterm_assessment_test
./tests/target_monitor_test
./tests/target_research_test
./tests/target_search_runtime_test
```

`midterm_assessment_test`覆盖完整单机流程、无YOLO及TEST/REPLAY拒绝、动作反馈身份、精确到期优先、独立收尾期限、安全暂停/恢复、返航降级、60°→90°授权、跨±180°航向、参考失效、禁止重复同范围、旧lease提议及缺少最终仲裁。

当前未提供真实视觉模型、连续里程计、准备位置规划、起飞/返航/降落控制器、安全监督或穿越控制器。所有新增公共结构需重新编译使用者，旧二进制不能混用；零初始化的原搜索调用保留360°扫描语义，考核模式显式启用受限扇区。

2026-12-07在Windows / GCC 4.9.2上运行新增考核测试（12组行为场景）、原3个搜索测试及8个基础测试，共12个测试程序通过；新增代码使用`-O2 -Wall -Wextra -Werror -pedantic`编译，FlightApp绑定层语法检查通过。基础撞击恢复测试保留该编译器已有的零初始化警告。未运行依赖Linux串口/V4L2的全量测试，未做板端或实飞验证。

2026-12-08补入4组异常分支回归（考核测试合计16组）：收尾重新授权、准备／对准前提撤销、对准授权替换、机库能力与实际降落目标区分。四组在修复前分别断言失败，修复后通过；保留旧反馈、原阶段期限及收尾总期限等边界检查。本次重新以`-O2 -Wall -Wextra -Werror -pedantic`编译并运行考核及原3个搜索测试程序，全部通过。单独排查时运行`midterm_assessment_test <case>`，case可取`cleanup_reauthorization`、`action_prerequisites`、`alignment_grant`、`hangar_fallback`。未做板端或实飞验证。
