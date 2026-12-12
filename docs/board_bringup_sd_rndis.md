# Luckfox Pico Mini B RV1103：SD 启动与 USB RNDIS 记录

> 专题说明（含历史进度）：当前状态与下一步统一见仓库 `docs/handoff_2026-12-10.md`，导航见 `docs/README.md`。旧状态、部署/控制命令不构成本次操作授权。

> 2026-12-09交接纠正：此文是历史SD操作记录。当前运行镜像在Flash `ubi0:rootfs`，不是TF。除非用户另行要求并确认，不为继续开发而重刷或切换介质。最新主线见`handoff_2026-12-10.md`。

这份记录来自 2026-12-06 的实际操作，目标板为 **Luckfox Pico Mini B RV1103**。它记录的是板端启动和主机连接结果，不代表相机、MSP 或飞行功能已经验证。

## 镜像包

官网下载目录包含 `env.img`、`idblock.img`、`uboot.img`、`boot.img`、`oem.img`、`userdata.img`、`rootfs.img`，以及 `update.img`、`download.bin` 和 `sd_update.txt`。

`sd_update.txt` 是分拆镜像写入 SD 卡的依据。这个包不是一个可以直接 `dd` 到整张卡的普通裸盘镜像；不要把 `update.img` 直接写到 `/dev/sdb`。本次使用的目标设备是读卡器枚举出的 `/dev/sdb`，容量约 29.5 GiB；内部 NVMe 是 `/dev/nvme0n1`，不能混淆。

## 写入流程

写入前先确认设备并卸载可能的分区：

```bash
IMG="/home/user/code/26822_RM/26917_MirocFly/Host_SoC/1_Luckfox/Luckfox_Pico_Mini_B_MicroSD_250313"
DEV="/dev/sdb"

lsblk -o NAME,PATH,SIZE,MODEL,TRAN,RM,MOUNTPOINTS "$DEV"
sudo sh -c 'umount /dev/sdb?* 2>/dev/null || true'
```

按 `sd_update.txt` 的扇区偏移写入：

```bash
sudo dd if="$IMG/env.img"       of="$DEV" bs=512 seek=$((0x0))      conv=fsync status=progress
sudo dd if="$IMG/idblock.img"   of="$DEV" bs=512 seek=$((0x40))     conv=fsync status=progress
sudo dd if="$IMG/uboot.img"     of="$DEV" bs=512 seek=$((0x440))    conv=fsync status=progress
sudo dd if="$IMG/boot.img"      of="$DEV" bs=512 seek=$((0x640))    conv=fsync status=progress
sudo dd if="$IMG/oem.img"       of="$DEV" bs=512 seek=$((0x10640))  conv=fsync status=progress
sudo dd if="$IMG/userdata.img"  of="$DEV" bs=512 seek=$((0x110640)) conv=fsync status=progress
sudo dd if="$IMG/rootfs.img"    of="$DEV" bs=512 seek=$((0x190640)) conv=fsync status=progress
sync
sudo eject "$DEV"
```

## 写后校验

只看 `dd` 的输出不够；第一次写入时前四段一致，但 `oem`、`userdata`、`rootfs` 不一致，板子因此没有按预期启动。必须从 SD 卡按同一偏移回读并比较 SHA256：

```bash
sudo dd if="$DEV" of=/tmp/sd-oem.bin      bs=512 skip=$((0x10640))  count=$((0x220d8)) status=none
sudo dd if="$DEV" of=/tmp/sd-userdata.bin bs=512 skip=$((0x110640)) count=$((0x4c4a))  status=none
sudo dd if="$DEV" of=/tmp/sd-rootfs.bin   bs=512 skip=$((0x190640)) count=$((0xc3eb8)) status=none

sha256sum "$IMG/oem.img" /tmp/sd-oem.bin \
          "$IMG/userdata.img" /tmp/sd-userdata.bin \
          "$IMG/rootfs.img" /tmp/sd-rootfs.bin
```

最终应确认 7 对镜像哈希全部一致。哈希一致后再把卡插回板子。

## 启动和 USB 连接

本板实测镜像能启动。电脑看到的 USB ID：

- `2207:0019 rk3xxx`：官网示例中也作为开发板成功进入系统后的 USB 设备出现；不能单凭这个 ID 判断仍停在 Loader。
- 按住 `BOOT` 上电时曾出现 `2207:110c`，这是另一种 Rockchip 启动状态。测试 SD 启动时应断电、插卡、松开 `BOOT`，再上电。

进入系统后，Luckfox 会通过 USB 暴露 RNDIS 网卡。电脑端网卡名称每次可能不同，例如 `enp0s20f0u3u2` 或 `enx...`；`rndis_host` 是驱动名，不是网卡名。每次重插 USB 后先查：

```bash
ip -br link
```

找到新出现的 USB 网卡后，在主机端配置静态地址，再 SSH：

```bash
DEV=enp0s20f0u3u2   # 替换成当前实际网卡名
sudo ip addr replace 172.32.0.98/24 dev "$DEV"
sudo ip link set "$DEV" up
ping -c 3 172.32.0.93
ssh root@172.32.0.93
```

主机地址是 `172.32.0.98/24`，板端地址是 `172.32.0.93`。USB RNDIS 重新枚举后，主机端静态 IP 不会自动保留；网卡掉线时应重新执行上述配置。

## 使用 `luckfox-config`

Ubuntu 镜像中提供 `/usr/bin/luckfox-config` 配置工具。通过 Ghostty 等终端 SSH 登录时，先设置兼容的终端类型，否则 `dialog` 全屏界面可能显示错位或覆盖原有输出：

```sh
export TERM=xterm-256color
luckfox-config
```

如果界面已经错乱，先执行 `reset`，再设置 `TERM` 后重试：

```sh
reset
export TERM=xterm-256color
luckfox-config
```

在工具中修改 UART、引脚复用等配置后退出并重启板子使设备树配置生效。重启后应重新通过 USB RNDIS 配置主机网卡，再 SSH 登录，并检查对应的 `/dev/ttyS*` 节点和设备树 `status`；配置工具能打开不等于串口引脚已经完成电气和协议验证。

## 板端只读确认

SSH 登录后先保存以下信息：

```sh
uname -a
cat /proc/device-tree/model 2>/dev/null || true
cat /etc/os-release 2>/dev/null || true
ip addr
df -h
ls -l /dev/video* /dev/tty* 2>/dev/null || true
```

本次成功进入 `root@luckfox`，看到 `/oem`、`/userdata`、`/root`、`/usr` 等系统目录；这证明系统已经运行，但还没有证明相机、MSP 或飞行链路可用。

### 当前运行系统与 UART 配置

当前已实际 SSH 验证的工作卡不是 Ubuntu，而是 Buildroot：

```text
Buildroot 2023.02.6
Linux 5.10.160
```

通过 SSH 终端打开厂商配置工具时：

```sh
export TERM=xterm-256color
luckfox-config
```

界面错乱时先运行 `reset`。修改 UART/引脚复用后重启，再重新配置 RNDIS 网卡。当前 `/etc/luckfox.cfg` 包含 `UART3_M1_STATUS=1` 和 `UART4_M1_STATUS=1`；重启后两个串口节点均存在且设备树状态为 `okay`。

用 debugfs 只读确认 pinctrl：

```sh
mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
cat /sys/kernel/debug/pinctrl/*/pinmux-pins | grep -E 'gpio1-(20|21|24|25)'
```

应看到 UART4 使用 `gpio1-20/21`、UART3 使用 `gpio1-24/25`。这只能证明内核复用申请成功；官方排针上 UART3 M1 是 pin 12 TX、pin 13 RX，仍须单独验证物理导通和电平。

## 常见误判

- `2207:0019` 不等于“必然烧写失败”或“必然停在 Loader”；必须结合 RNDIS、SSH 或串口日志判断。
- `ip -br link` 中的 `UNKNOWN` 对 RNDIS 虚拟网卡可以是正常状态；重点看是否有 `UP,LOWER_UP` 和 IPv4 地址。
- `enp...`/`enx...` 是实际网卡名，`rndis_host` 不是网卡名。
- 没有 `/dev/ttyUSB*` 不代表系统没启动；当前连接方式是 USB RNDIS，串口需要另接 3.3V USB-UART。
- `update.img` 是 Rockchip RKFW 打包文件；本次 SD 卡写入使用分拆镜像和 `sd_update.txt`，不要用未经确认的工具盲写。
- 换 Ubuntu 镜像前先确认板型和启动日志；当前板型与本记录的 RV1103 镜像已经验证可以启动。
- 参考仓库的 `onboard/mtf02.c` 被动解析 MSPv2，与当前 MTF-02P 主动输出的 Micolink 不同。当前 Micolink 已连续接收成功，不需要先发送轮询。
- 2026-12-08 曾观察到 UART3/4 均未注册，重新用 `luckfox-config` 开启后恢复；原因和跨重启持久性尚未查明，不能断言会自动关闭。发送前必须检查 `[ -c /dev/ttyS4 ]`；对不存在的路径执行 `printf ... > /dev/ttyS4` 会误建普通文件，本次曾出现 6 字节普通文件。不要用 `mknod` 代替控制器注册；配置工具恢复后已看到真正字符设备。
- 最新 UART4 ↔ F722 UART2 查询和版本结果见 [hardware-validation.md](hardware-validation.md)，下一步见 [handoff_2026-12-08.md](handoff_2026-12-08.md)。
