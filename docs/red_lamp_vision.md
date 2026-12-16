# 红色双灯条视觉接入

本分支当前采用C语言红色双灯条检测，不使用YOLO、模型权重或NPU。来源为用户提供的`drone_vision_extract`；集成路径及源文件摘要记录在`red_lamp_vision_source.json`。

## 数据和责任边界

```text
公共相机 → CameraFrame → RAW10/NV12适配 → 红色双灯条检测
    → SensorSnapshot.raw_vision → 关联/质量与采集上下文
    → target_vision_adapter → SensorSnapshot.vision → 搜索/考核与公共监督
```

检测器不打开摄像头、不访问串口、不产生飞控控制。源工程RAW10转换在当前仓库已存在，继续复用。原工程相机标定、安装角、质量、策略权重和可选camera_model不作为当前硬件配置导入。

当前工作区以搜索/考核框架为基线，保留原有TargetVisionResult，并从另一个工作区移植独立红灯视觉事实接口。提供者及测试已迁移到raw_vision，target_vision_adapter消费显式关联/质量证据及公共采集上下文后再写搜索vision；不固定目标ID、不把原始score当作概率，不自动确认目标身份或任务交接。真实关联和质量提供者尚待接入，缺失时保持PENDING。

## 初版输入与输出

默认构建为640×480、方形像素比例1.0；这是当前RAW640输入的构建设置，仍需当前相机实测校准。320×240来源样例使用单独编译配置，不在运行时缩放图像冒充同一构建。所有使用检测器头文件的对象须使用一致的VISION_WIDTH、VISION_HEIGHT、VISION_Y_SCALE。

适配器支持紧凑或逐行带padding的单平面NV12，以及显式确认CIF连续小端10位打包/BGGR布局的RAW10。RAW10不能仅凭RG10四字符码推断打包方式；需要调用者确认与现有raw10模块一致。检查分辨率、行跨度、缓冲区长度、源时间和新帧后，才转换并检测。

READY且target_detected=0表示新的有效空结果；UNAVAILABLE/ERROR表示没有可信的本次视觉结果。重复帧不重新检测、不增加确认次数；缓存只保留其原始源时间，错误或过期后不继续发布旧目标。来源标记区分LIVE、TEST、REPLAY和未声明来源，检测器不能自行将测试图像标成LIVE。

FULL_PAIR提供两根灯条的观测，POINT_PAIR仅提供两处亮斑中心。灯对推算的门框边界仍不是逐边测量，quad_ok=0时不能认定完整四角或姿态有效。原默认135×125 mm识别板、56 mm灯长仅为参考参数，需替换并验证当前实体几何；本次不输出距离或空间姿态。

检测核心保留静态工作缓冲，必须由单一同步视觉执行链串行调用。适配器只在初始化时申请自己的NV12缓冲，不在每帧创建线程或重复分配内存；使用完当前CameraFrame后不保留其data指针。

## 接入位置

应用在读取共享快照后、任务计算前调用视觉更新回调。真实设备仍归SensorManager和相机provider管理。缺少视觉提供者时快照视觉状态为未就绪；检测结果本身不授权任何飞行动作。当前基线的公共安全仲裁由团队公共层继续接入，本次不实现另一套监督/恢复或飞控输出。

```c
RedLampVision vision = {0};
RedLampVisionConfig cfg;
red_lamp_vision_default_config(&cfg);
/* Set only after verifying the active CIF DDR/BGGR mode. */
cfg.cif_raw10_bggr = 1;
if (red_lamp_vision_init(&vision, &cfg) != 0) return -1;
/* The application supplies its shared monotonic-us clock callback. */
if (red_lamp_vision_set_clock(&vision, shared_monotonic_us, clock_context) != 0 ||
    flight_app_set_vision_provider(&app, &vision, red_lamp_vision_update) != 0) {
    red_lamp_vision_close(&vision);
    return -1;
}
/* Bind target_vision_adapter and public policy separately before dispatch. */
/* Snapshot -> raw_vision -> associated vision -> observe/task -> public output. */
flight_app_step(&app, loop_now_us, &output);
/* Stop the loop before releasing this provider. */
red_lamp_vision_close(&vision);
```

`shared_monotonic_us(void *context)`由应用提供，须与CameraFrame同一时钟域，并在读取相机之后采样。当前相机provider在取帧时填写时间，可能晚于循环开始时刻；若未绑定时钟回调，调用者必须保证传给视觉更新的now_us已晚于取帧。不能把未来时间改成当前时间，也不能刷新旧图时间以通过校验。`processed_us`保留本轮处理时钟读数，重复帧不更新；不把该字段当作实测处理延迟。

结果最多包含一个灯对，不提供跨帧ID、类别概率、目标法向、距离或完整位姿。原始像素坐标保持传感器方向（右为x正、下为y正）；显示旋转与相机安装角转换不属于本次检测。后续任务应先接入关联、允许目标集合及质量判定，再使用搜索／交接接口。

## 离线验证

```sh
make -C tests red_lamp_detector_test red_lamp_raw10_test red_lamp_vision_test red_lamp_vision_320_test
./tests/red_lamp_detector_test
./tests/red_lamp_vision_test
./tests/red_lamp_vision_320_test
make -C tests red_lamp_fixture_test
```

来源合成用例覆盖红色白芯／饱和红灯对、反射、单灯、异色、暗板和亚像素中心。RAW10回归复用当前转换器，包含真实历史RAW帧及合成红灯链路。适配测试同时构建640×480与320×240，覆盖完整／中心点模式、padding、缓冲区长度、来源、重复／乱序／过期／未来帧、时钟和运行时顺序。

八个来源样例按原字节保存在`tests/fixtures/red_lamp`，仅该测试目录的NV12文件加入忽略规则例外。七个历史NV12帧在本算法中均为无检测输出，回放用于比对提取前后的行为，不作为当前赛场识别率或正样本检出率证明。

原始视觉硬回调错误返回-9，搜索适配硬回调错误返回-10，并终止本轮普通任务／发送；-6保留为公共上下文错误。普通视觉错误通过snapshot.raw_vision及适配后的snapshot.vision状态上报，由任务和公共监督处理。应用监督器将硬错误交给公共故障入口。没有回调时保留旧运行时兼容行为，但MIDTERM监督器拒绝缺少必需回调的组装。公共结构已增加字段，所有使用者需重新编译，不能混用旧二进制对象。

尚未验证当前相机实拍识别率、ARM/NEON编译与性能、当前实体几何、板端实时性或飞行效果；未连接设备、未发送MSP。

2026-12-08在Windows / MinGW GCC 4.9.2上完成严格编译及运行：来源检测用例、RAW10检测链路、640×480适配、320×240适配共4个程序通过；现有RAW10、定点适配、MSPv2编解码、任务接口和运行时共5个基础测试通过，FlightApp语法检查通过。编译使用`-O2 -std=c11 -Wall -Wextra -Werror -pedantic`。另编译未修改的来源检测器，与集成版逐一回放七个NV12历史帧，输出一致。

2026-12-08随后在Ubuntu 24.04 WSL/GCC 13完成Linux全量严格编译及主机测试，包括MTF、串口mock、相机provider编译检查、搜索/考核和启动协议。板端及实飞仍未验证，详见[启动实现记录](midterm_startup_implementation.md)。
