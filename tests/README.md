# 主机侧测试

测试不需要连接 Luckfox 板，验证硬件接入层的协议和数据转换：

```sh
make -C tests
./tests/mtf02_test
./tests/raw10_test
./tests/doorframe_profile_test
./tests/impact_detector_test
./tests/impact_recovery_test
./tests/position_hold_adapter_test
./tests/msp2_proto_test
./tests/flight_state_snapshot_test
./tests/sensor_manager_test
./tests/msp_control_output_test
./tests/mission_task_test
./tests/flight_runtime_test
./tests/target_monitor_test
./tests/target_research_test
./tests/target_search_runtime_test
./tests/midterm_assessment_test
make -C tests clean
```

`make` 还会编译检查传输层、飞行状态层和传感器管理器，确保公共接口的依赖没有被悄悄破坏。
其中 `camera_provider_compile_test` 只做主机侧编译检查，不宣称当前主机存在可用的 `/dev/video*` 硬件。

测试程序是临时构建产物，不提交到 Git。

`midterm_assessment_test`使用带源时间和显式来源的合成观测验证单机考核状态机、扇区扩大、反馈配对、计时与返航降落交接，不加载YOLO，不连接真实传感器或飞控。

截至 2026-12-01，以上公共接口和门框应用层纯函数测试均已通过；这只证明主机侧逻辑和编译边界正确，不证明飞控接管、相机实时帧或撞击恢复已经通过飞行验证。
