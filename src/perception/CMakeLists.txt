cmake_minimum_required(VERSION 3.16)
project(luckfox_perception LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# core/imgproc 用于检测，calib3d 用于 solvePnP 和标定，imgcodecs 供工具读写图片。
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)

add_library(perception
    detect/light_bar_detector.cpp
    pose/armor_pose.cpp)
target_include_directories(perception
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
           ${CMAKE_CURRENT_SOURCE_DIR}/detect
           ${CMAKE_CURRENT_SOURCE_DIR}/pose
           ${OpenCV_INCLUDE_DIRS})
target_link_libraries(perception PUBLIC ${OpenCV_LIBS})

# 主机侧调试：读真实图片，打印检测（可选位姿）。
add_executable(armor_detect_cli
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tests/perception/detect_cli.cpp)
target_link_libraries(armor_detect_cli PRIVATE perception)

# 相机标定：棋盘格图像 -> 内参/畸变 YAML。
add_executable(calibrate_camera
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/calibrate_camera.cpp)
target_link_libraries(calibrate_camera PRIVATE ${OpenCV_LIBS})

enable_testing()
