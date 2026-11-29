# src

按 `docs/architecture.md` 的层次建立 `platform/`、`transport/`、`sensors/`、`perception/`、`control/`、`mission/`、`safety/` 子目录。

先定义跨层接口，再填充具体实现；不要让任务状态机直接依赖板端设备文件。
