# SDK/BSP 获取记录

完整 Luckfox SDK 约 1.6 GB，不提交到应用仓库。`sdk-manifest.json` 固定了来源和 commit，使用 `scripts/fetch_luckfox_sdk.sh` 获取同一版本。

SDK 只提供 RV1103 的交叉编译、内核、设备树和板级基础；应用层代码仍放在本仓库的 `src/`、`apps/` 和 `tests/`。升级 SDK 时必须记录新的 commit，并重新验证相机节点、串口和运行时库。
