# 脚本

- `fetch_luckfox_sdk.sh`：按 `vendor/sdk-manifest.json` 获取固定版本 SDK；SDK 目录被 `.gitignore` 忽略。

板端探针脚本放在对应应用目录，例如 `apps/camera_probe/capture-mini.sh`，避免把不同硬件验证步骤混成一个启动脚本。
