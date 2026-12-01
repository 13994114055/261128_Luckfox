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

当前 manifest 固定的是 Luckfox Pico SDK commit `824b817f889c2cbff1d48fcdb18ab494a68f69d1`，安装目录为 `sdk/luckfox-pico`；完整 SDK 仍被 `.gitignore` 忽略，尚未作为本地已验证板端工具链结论。

## 依赖记录

后续每次变更 SDK 时记录：

- SDK 仓库和 commit/tag；
- 板型和启动介质；
- toolchain 名称和版本；
- 目标板系统镜像版本；
- 应用依赖的媒体、NPU 或 OpenCV 库版本。
