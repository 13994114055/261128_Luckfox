# MSP 控制接管与退出核查（2026-12-08）

> 专题说明（含历史进度）：当前状态与下一步统一见仓库 `docs/handoff_2026-12-10.md`，导航见 `docs/README.md`。旧状态、部署/控制命令不构成本次操作授权。

## 当前结论

最新补正（2026-12-09整理既有证据）：docs/handoff_2026-12-08.md已记录后续
用户授权、拆桨/无电池/USB供电的正反对照通过：新C编码器5通道yaw中位/
1600/1400/中位各3次，MSP105逐次跟随，油门1000、CH5=2000、实际未解锁；
CH6关后连续5次yaw1600被忽略。此结果覆盖下方早期“yaw未变/油门885”作为
当前阻塞的说法，不证明全轴/动态切换/电机运行时急停或失联回退。本轮没有
重新执行硬件检查，不能把历史静态对照写成新实飞或急停验证。

最新生效方案为下节CH5 ARM方案；后续CH7 ARM表格和实验记录仅为历史，不能作为当前配置使用。

## 当前生效：CH5 ARM、CH7急停（2026-12-08）

后续只读MSP64确认RX map=[0,1,3,2,4,5,6,7]。上位机原编码写R/P/Y/T，而该AETR配置要求R/P/T/Y，已修正油门第3槽、偏航第4槽。新代码拒绝旧三通道输出，只接受含油门4通道或另含CH5 ARM的5通道；尚未重新发送板端控制。此前临时ARM脚本均使用旧顺序，不能复用。新增socketpair真实编码帧测试和mock回归，不能当作飞控应用验证。

随后已获用户授权发送始终解除解锁的低油门帧做板端对照：当前C编码器生成neutral/正偏航/负偏航三帧；neutral发送3次后正偏航第1次即发现读回未变化（预期yaw1600、实为1500；throttle读回885），立即中止后续变化，finally发3次neutral解除解锁。全程FAILSAFE/MSP OVERRIDE激活、ARM未激活，未关闭急停，未发送ARM请求/起飞。此次**未确认通道实际应用或修正成功**；急停或其他接收处理可能抑制输入，但未取得因果证明。最终CH5/6/7=2000/1000/2000，用户需撤销CH6接管。原始日志captures/fc_aetr_disarmed_readback_2026-12-08.txt，先前“尚未重新发送”是此对照前的历史状态。

用户确认拆桨/无电池/USB供电并授权后完成。先只读确认未解锁，再备份当前配置，修改保存重启；MSP34及重启后CLI get均已核对。

| 槽位 | 模式 | 通道 | 范围 |
| --- | --- | --- | --- |
| 0 | ARM (0) | CH5 / AUX1 | 900–1300 |
| 1 | ANGLE (1)，原样保留 | CH6 / AUX2 | 900–2100 |
| 2 | MSP OVERRIDE (50)，原样保留 | CH6 / AUX2 | 900–1300 |
| 3 | FAILSAFE (27) | CH7 / AUX3 | 1700–2100 |

掩码改为31(0x1F)，仅包含CH1–5，CH6/7不被MSP覆盖。msp_override_failsafe仍OFF，KILL/DROP未改。只读复查后exit退出CLI并恢复MSP。最终CH5/6/7均2000，ARM未激活、FAILSAFE激活、接管未激活。未发RC控制帧或进行电机测试。

上位机接口显式迁移：include_arm_aux1、aux1_armed_us=1000、aux1_disarmed_us=2000、FlightArmOutput.aux1_us；移除旧aux占位字段，仅发5通道，描述掩码0x1F。旧CH7接口调用者需显式迁移，不能使用此前临时七通道控制脚本。主机所有可执行测试及make通过，不证明实机应用。

本次可靠备份：忽略目录captures/fc_before_ch5_arm_2026-12-08.txt；变更记录fc_ch5_arm_change_2026-12-08.txt。需要回退到本次修改前CH7 ARM方案时，经风险确认后恢复：

```text
aux 0 0 2 900 1300 0 0
aux 3 27 0 1700 2100 0 0
set msp_override_channels_mask = 79
save
```

代码也须同步回退；不可只改飞控。尚未解决的前四通道发送/读回顺序差异、ANGLE与角速度语义、CH6授权接线及急停优先级仍阻止实飞。低位ARM默认值风险仍存在，保持CH5/6/7高位直到下一项受控检查。

## 历史审计结论

尚未建立可用于实机控制的退出契约。不得把停止发送、零角速度、低油门、少发通道或本地掩码为零当作已验证的释放方式。最初为只读核查；下列模式变更是在用户另行确认后执行，未发送控制帧。

## 用户确认后的模式变更（2026-12-08）

用户确认无桨、未解锁，并授权模式修改、保存重启及上位机CH7极性修正。通过标准MSP116/119配对取得当前固件模式名称与永久ID：ARM=0、FAILSAFE=27、MSP OVERRIDE=50，不套用INAV参数。模式名称为长帧，临时查询脚本支持长度255标记后的16位长度；本仓库常规MSPv1解析器未在此步扩展。

保存并重启后，标准MSP34读回如下（AUX索引从0开始）：

| 槽位 | 模式 | 通道 | 范围 |
| --- | --- | --- | --- |
| 0 | ARM (0) | CH7 / AUX3 | 900–1300 |
| 1 | ANGLE (1)，保留原值 | CH6 / AUX2 | 900–2100 |
| 2 | MSP OVERRIDE (50) | CH6 / AUX2 | 900–1300 |
| 3 | FAILSAFE (27) | CH5 / AUX1 | 1700–2100 |

旧CH5 ARM和CH8接管绑定已替换，其余槽位未更改。未执行其他set命令；掩码79、msp_override_failsafe=OFF、failsafe_switch_mode=KILL、procedure=DROP的变更前原值已逐项备份，本次未改它们。重启后MSP版本查询有效，当前不留在CLI。

本地忽略目录captures中的 `fc_modes_targeted_before_2026-12-08.txt` 是本次可用回退依据，`fc_modes_change_2026-12-08.txt` 是变更与保存后读回记录。较早 `fc_before_modes_2026-12-08.txt` 的完整dump存在字段粘连/丢失，不可当作完整恢复脚本。回退仅需恢复槽位0/2/3并保存，执行前仍须风险确认：

```text
aux 0 0 0 900 1300 0 0
aux 2 50 3 1700 2100 0 0
aux 3 0 0 900 900 0 0
save
```

上位机FlightArm及MSP输出配置校验现仅接受CH7低位ARM（900..1300）、高位解除解锁（1700..2100）。测试配置使用armed=1000、disarmed=2000，验证解除解锁/翻倒锁存路径发送高位，旧反向配置被拒绝。没有隐式默认运行配置，也未部署或运行控制程序。现有FlightArm仍不读取遥控CH6权限，不能将模式配置等同于任务授权接线完成。

**风险保留**：CH7默认低值可能落在ARM范围；接管关闭后通道来源如何回退仍未验证。ANGLE原条目在CH6全范围有效，与上位机角速度输出语义是否匹配仍需核对。FAILSAFE在持续MSP ARM时是否可靠急停尚未台架验证，不得装桨或据此起飞。

后续只读开关验证：保持CH6/7=2000，CH5从1000拨至2000；MSP105通道值吻合，MSP101模式位按本机实时116/119名称/ID顺序解码，FAILSAFE从未激活变为激活，ARM及MSP OVERRIDE均未激活。当前最终CH5/6/7=2000。无RC控制发送、无解锁；仅证明遥控CH5→FAILSAFE模式对应，不证明接管时急停优先级或电机停转。

CH6同样完成只读双向验证：CH5/7保持2000，CH6=1000时MSP OVERRIDE与FAILSAFE同时激活，ARM未激活；CH6返回2000后MSP OVERRIDE未激活、FAILSAFE仍激活、ARM未激活。最终CH5/6/7均2000。未发送MSP RC，不能从模式位推断真实覆盖或急停优先级。

后续经用户明确授权进行USB无电池受限ARM逻辑测试：实际前置CH5/6/7=2000/1000/2000，FAILSAFE与MSP OVERRIDE激活。共3个高CH7基线、8个低CH7 ARM请求采样，均保持油门1000，所有MSP101采样ARM未激活、FAILSAFE/接管激活。结束在finally发3次CH7=2000解除解锁并读回未解锁；CH6仍接管低位，需用户撤销。未验证RC200应答或有效控制应用，无解除急停的正向解锁对照；USB及其他解锁禁止因素可能造成同样结果。因此仅记录“发送ARM请求期间未观测到解锁”，不证明FAILSAFE唯一因果、持续ARM时已运行电机停桨或空中安全。临时控制脚本未作为启动服务部署。

## 当前配置实读补充（2026-12-08）

后续经Luckfox UART4成功进入CLI，只执行下列只读查询：`version`、`get msp_override`、`feature`、`map`、`serial`、`aux`、`get serialrx_provider`、`get failsafe`、`get rx_min_usec`、`get rx_max_usec`。每条均收到提示符。此补充更新上一段“未进入CLI”的历史状态；未执行set/save、控制发送或退出重启。

- 版本仍为Betaflight2026.6.1 / 51a4b22fa / LYIF722DUAL / API1.48。
- `msp_override_channels_mask = 79`（0x4F），不再是历史备份的0；`msp_override_failsafe = OFF`。
- 启用feature为RX_SERIAL、TELEMETRY、LED_STRIP、OSD、AIRMODE、ANTI_GRAVITY；RX_MSP未启用。`serialrx_provider = CRSF`，`map AETR1234`。
- `serial UART2 1 115200 57600 0 115200`；`serial UART4 64 115200 57600 0 115200`。
- 非空aux记录：`aux 0 0 0 900 1300 0 0`、`aux 1 1 1 900 2100 0 0`、`aux 2 50 3 1700 2100 0 0`。不从旧INAV说明直接推导当前模式ID语义，也不修改这些范围。
- failsafe_delay=15、landing_time=60、throttle=1000、switch_mode=KILL（历史为STAGE1）、throttle_low_delay=100、procedure=DROP、recovery_delay=5、stick_threshold=30；rx_min_usec=885、rx_max_usec=2115。只记录原值，不将其直接解释成MSP退出延时。

CLI明确提示 `type 'exit' to reboot`。为避免未经确认重启，本次关闭Luckfox串口文件描述符，但未向飞控发送exit；**飞控仍留在CLI，正常MSP采集暂不可继续**。下一步先说明风险并请用户确认是否无保存退出/重启；完成后复核标准MSP身份/姿态。当前值仍不足以证明停止发送后退出接管。

后续用户授权exit，已执行无save退出：收到 `leaving CLI mode, unsaved changes lost` 与 `Rebooting`；重启后标准MSP3、108有效应答，当前已恢复MSP、不再留在CLI。未修改上述配置。用户明确期望由遥控器开关紧急停桨，该能力尚未核实或验证，不能把此期望视为已有安全保障。

## 本地证据

- `src/transport/msp/msp_control_output.c`：只转换通道值并调用 `msp_client_send_rc()`；后者发送 `MSP_SET_RAW_RC`。`MspRcCommand.override_mask` 未序列化，也不设置飞控配置。发送函数成功只表示写入完成，不代表飞控接受或应用。
- `src/mission/flight_runtime.c`：任务失败时直接返回，不调用 `send_control`。新增任务测试证明gyro无效时拒绝发送，以及成功后gyro失效不重发旧意图；没有证明飞控如何处理之前的意图。
- 历史备份（只读）`/home/user/code/26822_RM/26917_MirocFly/Low_MCU/Lyi_F722/backup/bf_2026.6.1_LYIF722DUAL/dump.txt`：记录 `feature -RX_MSP`、`map AETR1234`、`set msp_override_channels_mask = 0`、`set msp_override_failsafe = OFF`、`set failsafe_procedure = DROP`。这些是历史文本，不是当前配置读取，也未在本轮解释其精确运行语义。
- 同目录 `version.txt` 记录构建哈希 `51a4b22fa`；此前MSP身份查询短哈希为 `51a4b22`。版本吻合不能证明配置未变化，尚无对应源码行为核验。
- 飞控旧README的“INAV CLI aux配置”章节使用 `msp_override_channels = 7`，并非当前Betaflight配置证据；不能将该章节的模式ID、参数名或行为套用到当前固件。本轮不修改仓库外文件。

## 控制启用前必须补齐

1. 获取当前只读配置，核对实际接收机来源、通道映射、接管使能模式、掩码、失联相关设置；不要直接套用历史值。
2. 对应实际构建核实：最后一帧何时失效、由哪个时钟/事件判断、有效接收机与RXLOSS分别如何处理、AUX状态是否保留，以及是否存在明确释放机制。未核实前不填写超时数字。
3. 明确主机任务错误、UART故障、进程退出分别由谁负责退出接管，以及应用/释放的确认方式。主机停止发送本身不是这个契约。
4. 在独立风险审查和用户确认后，再设计无桨台架验证；须覆盖有/无有效遥控接收机，记录通道/接管状态变化及回退。电池、配置修改或控制发送须另行确认，当前只读授权不覆盖这些操作。

当前继续保持诊断路径和 `FlightState.gyro_valid=0`。本记录是接口缺口核查，不是已实现的看门狗、失联保护或飞行安全结论。
