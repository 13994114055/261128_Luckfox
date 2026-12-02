# 视觉感知层

视觉层只回答"看到了什么、它相对相机在哪里"，不产生飞控指令，也不读取串口。

## 目录

- `detect/detector.h`：检测后端接口 `IArmorDetector`。YOLO 接入时新增一个实现即可，上层不用改。
- `detect/light_bar_detector.*`：当前实现，旧装甲板双灯条检测（C++17 + OpenCV）。
- `pose/armor_pose.*`：四个角点 → 位姿（OpenCV `solvePnP`），以及塔轴反推、仰角校验、触发角。

## 坐标系

- 板坐标系：原点在板面中心，x 向右、y 向上、z 沿板面法向朝外。
- 相机坐标系：x 向右、y 向下、z 沿光轴向前。

## 角点与模型约定

- 角点顺序统一为 TL、TR、BR、BL（以图像上方为正）。
- 检测器返回的是**灯条中心矩形的四角**，不是装甲板外框。做 PnP 时 `--model` 必须填这个矩形的实测尺寸，否则距离会系统性偏。
- 装甲板外框 135×125 mm、灯条 56 mm；灯条中心距需要实测。
- 板面倾角 `tilt_deg` 为正表示法向朝下，法向仰角应为 `-tilt_deg`；`armor_pose` 用它拒绝翻转解。
- 塔轴反推必须用**法向的水平投影**：板面有 15° 倾角，直接用法向会把轴算低约 71 mm。

## 相机内参

直接用 [config/camera-raw640.yaml](../../config/camera-raw640.yaml)：SC3336 在 640×480 RAW10 模式下的内参和畸变，来自 `drone` 参考工程 2026-11-14 的 bench 标定，`CameraIntrinsics::load` 直接读。

换镜头、调焦或换分辨率后必须重新标定，不能沿用。

## 构建

依赖 OpenCV 的 core、imgproc、imgcodecs、calib3d：

```sh
cmake -S src/perception -B build/perception -DCMAKE_BUILD_TYPE=Release
cmake --build build/perception -j
```

产物：`build/perception/libperception.a`、`armor_detect_cli`。

只在 Linux 或虚拟机里编译：本机 Windows 的 OpenCV 是 MSVC 构建，MinGW 链接不了。板端要先确认 SDK 是否带 OpenCV。

## 检测与位姿

```sh
./build/perception/armor_detect_cli 图1.jpg 图2.jpg \
    --calib config/camera-raw640.yaml --model 灯条中心距,56,275,15 \
    --save build/perception/out
```

不给 `--calib`/`--model` 时只做检测；给全了就额外输出位姿、塔轴和倾角校验值。

## 扩展点（YOLO）

1. 新增 `detect/yolo_detector.{h,cpp}`，实现 `IArmorDetector`；
2. 输出四个角点，顺序 TL、TR、BR、BL，置信度填进去；
3. 角点精修、`ArmorPoseSolver`、任务层都不用改。

YOLO 出框后建议加一步角点精修（ROI 内拟合灯条或板边），因为框角点直接进 PnP 精度不够。

## 验证

精度只能用真实数据验证：实拍角点和外部手段测得的板位姿。
`armor_detect_cli` 只对真实图片输出检测和位姿，不做任何"合成数据自测"；不要用程序自己生成的虚拟位姿充当验证结果。

检测阈值（`LightBarParams`）目前按常见室内照明估的，必须用现场实拍图跑 `armor_detect_cli` 重新调。
