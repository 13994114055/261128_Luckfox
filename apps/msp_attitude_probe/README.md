# MSP 姿态板端最小诊断程序

该程序只通过 Luckfox UART4 周期请求标准 `MSP_ATTITUDE`（命令 108），输出 roll、pitch、yaw，并统计有效回复、校验错误和超时。roll/pitch 输出单位为 0.1° 解码后的度，yaw/heading 原始字段单位为整度。

程序不会发送 RC、ARM、校准或私有 MSP 命令，也不会修改飞控配置。它会拒绝打开不是字符设备的路径，避免把不存在的 `/dev/ttyS4` 当成普通文件。

## 编译验证

在仓库根目录执行：

```sh
make -C apps/msp_attitude_probe host-check
make -C apps/msp_attitude_probe print-config
make -C apps/msp_attitude_probe
file apps/msp_attitude_probe/build/msp_attitude_probe
```

最后生成的目标应为 ARM 32-bit EABI5 ELF。构建依赖仓库根目录下的 `luckfox-pico` SDK。

## 板端运行边界

运行前保持无桨、未解锁，确认 `/dev/ttyS4` 是字符设备、F722 已退出 CLI，并确保没有其他进程同时读取 UART4。该查询不产生控制输出，但错误接线、串口争用或误判测试边界仍可能干扰现有通信；出现异常立即按 `Ctrl-C`，程序不写持久配置，无需配置回退。

获得用户确认后，才上传到 `/tmp` 并运行短时采集：

```sh
test -c /dev/ttyS4
/tmp/msp_attitude_probe /dev/ttyS4 10 100
```

依次记录静止、手动轻微倾斜、回正三段。成功判据是 `valid_responses` 持续增加、`checksum_errors=0`、超时数量合理，roll/pitch 随相应倾斜明显变化并在回正后接近初值。静止值允许小幅波动。该结果只验证标准姿态遥测，不证明角速度、高速冲击检测、控制输出或飞行恢复。
