# 主机侧测试

测试不需要连接 Luckfox 板，验证硬件接入层的协议和数据转换：

```sh
make -C tests
./tests/mtf02_test
./tests/raw10_test
```

测试程序是临时构建产物，不提交到 Git。
