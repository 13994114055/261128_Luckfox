# 配置

- `camera-raw640.yaml`：SC3336 在 640×480 RAW10 模式下的内参和畸变，OpenCV `FileStorage` 格式，`armor_pose` 的 `CameraIntrinsics::load` 直接读。

来源是 `drone` 参考工程 2026-11-14 的 bench 标定，已在该工程 32/50/100 cm 棋盘格上验证。同一台相机、同一模式；**换镜头、调焦或换分辨率后必须重新标定**，不能沿用。
