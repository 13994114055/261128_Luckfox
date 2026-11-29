# 开发约定

## 修改顺序

1. 先写接口和数据流说明；
2. 在主机上加入 mock 或单元测试；
3. 再接入 Luckfox 平台实现；
4. 通过板端只读运行验证后，才考虑任何飞行联调。

## 提交边界

一个提交只解决一个主题。提交信息说明行为变化和验证方式，例如：

```text
feat: add impact event interface
test: cover stale sensor timestamps
docs: record RV1103 toolchain version
```

## 分支边界

`main` 保存共同基线。个人功能从最新 `main` 创建独立分支，完成主机侧测试后通过 Pull Request 或合并提交回到 `main`。
