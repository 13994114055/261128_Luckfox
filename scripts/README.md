# 脚本

SD 镜像写入不是本目录脚本的默认动作。需要烧录时，先阅读 [`docs/board_bringup_sd_rndis.md`](../docs/board_bringup_sd_rndis.md)，确认目标块设备、分拆镜像偏移和写后 SHA256 校验。

- `fetch_luckfox_sdk.sh`：按 `vendor/sdk-manifest.json` 获取固定版本 SDK；SDK 目录被 `.gitignore` 忽略。

板端探针脚本放在对应应用目录，例如 `apps/camera_probe/capture-mini.sh`，避免把不同硬件验证步骤混成一个启动脚本。
