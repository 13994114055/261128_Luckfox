# 主机侧测试

测试不需要连接 Luckfox 板，验证硬件接入层的协议和数据转换：

```sh
make -C tests
./tests/mtf02_test
./tests/mtf_link_test
./tests/raw10_test
./tests/doorframe_profile_test
./tests/doorframe_transit_test
./tests/impact_detector_test
./tests/impact_recovery_test
./tests/attitude_health_test
./tests/safety_runtime_test
./tests/flight_app_inverted_fall_test
./tests/airborne_detector_test
./tests/safety_supervisor_test
./tests/recovery_manager_test
./tests/safety_pipeline_test
./tests/position_hold_adapter_test
./tests/msp2_proto_test
./tests/msp_tele_test
./tests/flight_state_snapshot_test
./tests/sensor_manager_test
./tests/msp_control_output_test
./tests/mission_task_test
./tests/flight_runtime_test
./tests/health_observation_test
make -C tests clean
```

`make` 还会编译检查传输层、飞行状态层和传感器管理器，确保公共接口的依赖没有被悄悄破坏。
其中 `camera_provider_compile_test` 只做主机侧编译检查，不宣称当前主机存在可用的 `/dev/video*` 硬件。
`mtf_link_test` 使用伪终端压力测试串口重开和后台接收线程同步，不需要连接 MTF-02P；它不测试传感器断电复位。
`airborne_detector_test` 和 `flight_app_inverted_fall_test` 使用 mock 测距、姿态和 MSP 输出，验证重复读取同一缓存包、短暂距离跳变和低质量读数不会确认离地；连续 5 个独立的新测距样本超过门限才置位，飞过机器人导致的短暂低读数不会清除空中状态；随后持续翻倒会锁存 AUX3/油门停桨。

测试程序是临时构建产物，不提交到 Git。

截至 2026-12-02，以上公共接口和门框应用层纯函数测试均已通过；这只证明主机侧逻辑和编译边界正确，不证明飞控接管、相机实时帧或撞击恢复已经通过飞行验证。
