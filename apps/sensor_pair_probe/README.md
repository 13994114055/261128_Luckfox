# 姿态与光流/测距联合只读探针

UART3 后台接收 MTF-02P，UART4 仅请求标准 MSP_ATTITUDE(108)。不使用 SensorManager 当前的私有快照探测路径，不输出控制量。

在仓库根目录构建：

```sh
make -C apps/sensor_pair_probe host-check
make -C apps/sensor_pair_probe
```

板端临时运行入口（部署及运行另行进行）：

```sh
/tmp/sensor_pair_probe /dev/ttyS3 /dev/ttyS4 15
```

运行条件为无桨、未解锁，两条串口均无人占用。Ctrl-C 结束；程序无持久配置写入。默认 15 秒。

CSV 使用 Luckfox CLOCK_MONOTONIC 微秒时间；接收时间不是飞控/传感器实际采样时间，不代表硬件同步。未收到样本时 age=-1。姿态年龄不超过 200 ms 时有效；光流/测距复用 mtf02_read 的 100 ms 新鲜度及质量判据，两路独立失效。重复读缓存不增加 MTF 帧数，不更新其时间。paired_valid 只表示同一行的有效标记同时成立，不保证采样时刻一致。roll/pitch 保留真实测量，水平控制目标为 0°/0°，无上位机零偏补偿。

验收记录包括有效配对行数、两路年龄、校验错误和超时。主机模拟应覆盖仅光流停止、仅 MSP 停止，验证另一来源的新回复不会刷新停更来源的时间。该探针不提供角速度，不证明定点控制具备所需输入。
