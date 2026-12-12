# Luckfox SDK 使用边界

本仓库只记录 SDK 的获取、配置和版本，不提交完整 SDK、工具链或生成镜像。

SDK 获取记录以本仓库的 manifest 为准；父项目中的 `drone/` 只作为历史参考，不是本仓库的依赖。

```text
vendor/sdk-manifest.json
scripts/fetch_luckfox_sdk.sh
```

参考流程是：

```bash
git clone https://github.com/LuckfoxTECH/luckfox-pico.git
cd <SDK_PATH>
./build.sh lunch
source tools/linux/toolchain/arm-rockchip830-linux-uclibcgnueabihf/env_install_toolchain.sh
./build.sh app
```

实际板型、启动介质、系统版本和工具链路径必须以当前硬件和 SDK 版本为准，不能直接照抄旧工程的路径。应用仓库的交叉编译应通过明确的 `CROSS_COMPILE` 或 `CC` 配置完成，避免把开发机环境写死在源码中。

当前 manifest 固定的是 Luckfox Pico SDK commit `824b817f889c2cbff1d48fcdb18ab494a68f69d1`。本地已放置并核验的 SDK 目录为仓库根目录下的 `luckfox-pico/`；完整 SDK 和工具链由 `.gitignore` 忽略，不提交到本仓库。

2026-12-08 已验证：SDK 包含 `RV1103_Luckfox_Pico_Mini` 板级配置，工具链为 `arm-rockchip830-linux-uclibcgnueabihf-gcc` 8.3.0；最小 ARM 目标文件和 `apps/mtf02_probe` 均可交叉编译。随后用户已将 `apps/mtf02_probe` 上传板端 `/tmp/` 并运行 10 秒，得到 485 有效样本、486 Micolink 帧、0 校验错误、0 格式错误、13122 接收字节。交叉编译到板端运行、传感器解析的链路已通过；详见 [hardware-validation.md](hardware-validation.md)。SDK 的使用不代表需要重编或刷写系统镜像。

## 依赖记录

后续每次变更 SDK 时记录：

- SDK 仓库和 commit/tag；
- 板型和启动介质；
- toolchain 名称和版本；
- 目标板系统镜像版本；
- 应用依赖的媒体、NPU 或 OpenCV 库版本。
