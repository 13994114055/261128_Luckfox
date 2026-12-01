# 主机侧测试

测试不需要连接 Luckfox 板，验证硬件接入层的协议和数据转换：

```sh
make -C tests
./tests/mtf02_test
./tests/raw10_test
./tests/position_hold_adapter_test
./tests/msp2_proto_test
./tests/flight_state_snapshot_test
./tests/sensor_manager_test
./tests/msp_control_output_test
./tests/mission_task_test
./tests/flight_runtime_test
make -C tests clean
```

`make` 还会编译检查传输层、飞行状态层和传感器管理器，确保公共接口的依赖没有被悄悄破坏。

C++ 的检测与标定工具用 CMake 构建（见 `src/perception/README.md`），不进 `make` 测试：`armor_detect_cli` 和 `calibrate_camera`。
其中 `camera_provider_compile_test` 只做主机侧编译检查，不宣称当前主机存在可用的 `/dev/video*` 硬件。

测试程序是临时构建产物，不提交到 Git。
