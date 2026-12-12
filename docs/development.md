# 开发约定

## 修改顺序

1. 先写接口和数据流说明；
2. 在主机上加入 mock 或单元测试；
3. 再接入 Luckfox 平台实现；
4. 通过板端只读运行验证后，才考虑任何飞行联调。

当前公共框架已进入 `main`。门框、撞击和受击恢复属于 `zzx` 应用分支，不能直接把应用假设写成公共驱动事实。门框应用只通过三类接口工作：公共 `SensorSnapshot`、队友到门框的 `READY_TO_CROSS` 交接、门框到队友的结果交接；不得修改队友的目标搜索、YOLO 或启动位置实现来适配门框。当前规划入口是 [`docs/doorframe_mission_plan.md`](doorframe_mission_plan.md)。

当前交接基线为 `zzx` / `44a7734`，但大量最新实现尚未提交。先读
`handoff_2026-12-10.md` 和 `README.md`（本文同目录文档索引），再核对源码与diff；
不能仅凭提交号恢复当前实现。`system_architecture.md`是目标规划，不代表已实现。

## 提交边界

一个提交只解决一个主题。提交信息说明行为变化和验证方式，例如：

```text
feat: add impact event interface
test: cover stale sensor timestamps
docs: record RV1103 toolchain version
```

## 分支边界

`main` 保存共同基线。个人功能从最新 `main` 创建独立分支，完成主机侧测试后通过 Pull Request 或合并提交回到 `main`。

当前仓库的实际协作分支：

| 分支 | 用途 | 状态 |
|---|---|---|
| `main` | 公共框架 | 已合并框架 PR |
| `zzx` | 起降/定点/安全应用 | 当前HEAD `44a7734`，本地未提交实现为交接主体，远端不含全部工作 |
| `zzp` | 队友功能 | 独立开发 |

开始工作前建议执行：

```bash
git fetch origin
git status --short --branch
git log --oneline --decorate -5
```

先检查 `origin/main` 相对当前功能分支有哪些新提交和接口变化；确实需要公共更新时，再决定如何合并：

```bash
git merge --ff-only origin/main
```

`zzx` 已有自己的提交；如果确认需要合并，使用普通 `git merge origin/main`，解决冲突后先运行主机测试再 push。不要用 reset 或强制推送覆盖功能分支历史。
