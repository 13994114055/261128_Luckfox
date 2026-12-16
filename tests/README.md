# 主机侧测试

测试不需要连接 Luckfox 板，验证硬件接入层的协议和数据转换：

```sh
make -C tests
sh tests/run_host_tests.sh
make -C tests clean
```

`make` 还会编译检查传输层、飞行状态层和传感器管理器，确保公共接口的依赖没有被悄悄破坏。
其中 `camera_provider_compile_test` 只做主机侧编译检查，不宣称当前主机存在可用的 `/dev/video*` 硬件。

测试程序是临时构建产物，不提交到 Git。

`run_host_tests.sh`运行全部25个mock/文件/离线视觉测试程序及8个历史图像回放，不访问真实摄像头或串口。`startup_file_store_test`在隔离临时目录验证Linux内核锁、UUID、实际异步原子写盘与防重置。启动协议、监督器和视觉适配分别有独立测试；严格构建和接入说明见[启动实现记录](../docs/midterm_startup_implementation.md)。默认`flight_entry --check`报告返航高度未配置，返回2，属于预期的部署缺项。

`midterm_assessment_test`使用带源时间和显式来源的合成观测验证单机考核状态机、扇区扩大、反馈配对、计时与返航降落交接，不加载YOLO，不连接真实传感器或飞控。

截至 2026-12-01，以上公共接口和门框应用层纯函数测试均已通过；这只证明主机侧逻辑和编译边界正确，不证明飞控接管、相机实时帧或撞击恢复已经通过飞行验证。
