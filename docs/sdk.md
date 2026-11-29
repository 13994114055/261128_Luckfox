# Luckfox SDK 使用边界

本仓库只记录 SDK 的获取、配置和版本，不提交完整 SDK、工具链或生成镜像。

参考 SDK 文档位于父项目只读参考工程：

```text
drone/.toolchains/luckfox-sdk-resolution/README_CN.md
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

## 依赖记录

后续每次变更 SDK 时记录：

- SDK 仓库和 commit/tag；
- 板型和启动介质；
- toolchain 名称和版本；
- 目标板系统镜像版本；
- 应用依赖的媒体、NPU 或 OpenCV 库版本。
