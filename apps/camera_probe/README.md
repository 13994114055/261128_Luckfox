# SC3336 RAW10 相机探针

该探针只验证 V4L2/CIF 是否能从 SC3336 取到 RAW10 帧，不包含视觉、飞控或任务状态机。

主机编译：

```sh
cc -O2 -Wall -Wextra -o capture_raw10 capture_raw10.c
```

板端使用前，先确认 `media-ctl` 和 `v4l2-ctl` 的节点、sensor 地址及当前镜像一致，再运行 `capture-mini.sh`。脚本会停止占用相机的 `rkipc`，配置 320×240 RAW10，并把一帧写到 `/tmp/camera-320x240.raw10`。
