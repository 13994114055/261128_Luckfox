# 视觉感知层

视觉层只回答"看到了什么、它相对相机在哪里"，不产生飞控指令，也不读取串口。

## 目录

- `detect/detector.h`：检测后端接口 `IArmorDetector`。YOLO 接入时新增一个实现即可，上层不用改。
- `detect/light_bar_detector.*`：当前实现，旧装甲板双灯条检测（C++17 + OpenCV）。
- `pose/armor_pose.*`：四个角点 → 位姿（OpenCV `solvePnP`），以及塔轴反推、仰角校验、触发角。
- `../../tools/calibrate_camera.cpp`：相机标定工具，输出 OpenCV 标准 YAML。

## 坐标系

- 板坐标系：原点在板面中心，x 向右、y 向上、z 沿板面法向朝外。
- 相机坐标系：x 向右、y 向下、z 沿光轴向前。

## 角点与模型约定

- 角点顺序统一为 TL、TR、BR、BL（以图像上方为正）。
- 检测器返回的是**灯条中心矩形的四角**，不是 135 mm 的装甲板外框。做 PnP 时 `--model` 必须填这个矩形的实测尺寸，否则距离会系统性偏。
- 板面倾角 `tilt_deg` 为正表示法向朝下，法向仰角应为 `-tilt_deg`；`armor_pose` 用它拒绝翻转解。
- 塔轴反推必须用**法向的水平投影**：板面有 15° 倾角，直接用法向会把轴算低约 71 mm。

## 构建

依赖 OpenCV 的 core、imgproc、imgcodecs、calib3d：

```sh
cmake -S src/perception -B build/perception -DCMAKE_BUILD_TYPE=Release
cmake --build build/perception -j
```

产物：`build/perception/libperception.a`、`armor_detect_cli`、`calibrate_camera`。

只在 Linux 或虚拟机里编译：本机 Windows 的 OpenCV 是 MSVC 构建，MinGW 链接不了。板端要先确认 SDK 是否带 OpenCV。

## 相机标定

```sh
./build/perception/calibrate_camera --pattern 9x6 --square 20 \
    --out camera.yaml IMG_0001.jpg IMG_0002.jpg ...
```

- `--pattern` 是**内侧角点数**，不是格子数；
- `--square` 必须和实际打印尺寸一致，按 100% 比例打印；
- 拍摄距离覆盖 0.3–2 m，角度和位置尽量分散；
- 看到重投影 RMS 小于 0.5 px 再拿去用。

## 检测与位姿

```sh
./build/perception/armor_detect_cli 图1.jpg 图2.jpg \
    --calib camera.yaml --model 灯条宽,灯条高,275,15 \
    --save build/perception/out
```

不给 `--calib`/`--model` 时只做检测；给全了就额外输出位姿、塔轴和倾角校验值。

## 扩展点（YOLO）

1. 新增 `detect/yolo_detector.{h,cpp}`，实现 `IArmorDetector`；
2. 输出四个角点，顺序 TL、TR、BR、BL，置信度填进去；
3. 角点精修、`ArmorPoseSolver`、任务层都不用改。

YOLO 出框后建议加一步角点精修（ROI 内拟合灯条或板边），因为框角点直接进 PnP 精度不够。

## 验证

精度只能用真实数据验证：相机标定结果、实拍角点，以及用卷尺/云台等外部手段测得的板位姿。
仓库目前没有这类数据，`armor_detect_cli` 只对真实图片输出检测和位姿，不做任何“合成数据自测”。
不要用程序自己生成的虚拟位姿充当验证结果。

检测阈值（`LightBarParams`）目前按常见室内照明估的，必须用现场实拍图跑 `armor_detect_cli` 重新调。
