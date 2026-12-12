# MTF-02P 板端最小诊断程序

这个程序只做一件事：在 Luckfox 上打开 `/dev/ttyS3`，被动接收 MTF-02P 的 Micolink `0x51` 帧，并打印通过校验的测距和光流样本。

它不打开 UART4，不连接 F722，不发送 MSP，不解锁，也不输出飞行控制量。

## 交叉编译

在仓库根目录执行：

```sh
make -C apps/mtf02_probe print-config
make -C apps/mtf02_probe
file apps/mtf02_probe/build/mtf02_probe
```

生成的文件应为 ARM 32-bit EABI5 ELF。构建依赖仓库根目录下的 `luckfox-pico` SDK；也可以用 `SDK=/path/to/luckfox-pico` 指定其他 SDK 目录。

## 板端运行

把程序上传到板端临时目录后运行：

```sh
scp apps/mtf02_probe/build/mtf02_probe root@172.32.0.93:/tmp/
ssh root@172.32.0.93 '/tmp/mtf02_probe /dev/ttyS3 10'
```

第二个参数是运行秒数，省略时持续运行，按 `Ctrl-C` 结束。运行前不要让另一个程序同时打开 `/dev/ttyS3`；MTF-02P 应保持原来的 115200、8N1 接线和供电。

成功判据是看到 `valid_samples` 大于 0、`micolink_frames` 持续增加且 `checksum_errors=0`。这只证明板端应用能读取和解析 MTF-02P，不证明 F722 通信、定点控制或受击检测。
