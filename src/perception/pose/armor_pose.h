#ifndef LUCKFOX_ARMOR_POSE_H
#define LUCKFOX_ARMOR_POSE_H

/* 由四个角点解装甲板位姿，并给出塔轴和倾角校验。
 *
 * 求解用 OpenCV 的 solvePnP（平面目标用 IPPE，再迭代优化）。塔轴反推和仰角
 * 属于业务几何，放在这里一起实现，全模块只有一套几何代码。
 *
 * 这里的模型尺寸对应**检测器返回的角点矩形**（灯条中心矩形），不是装甲板
 * 外框，填错会系统性偏距离。
 */

#include "detector.h"

#include <opencv2/core.hpp>

#include <string>

namespace perception {

struct CameraIntrinsics {
    cv::Matx33d K = cv::Matx33d::eye();
    cv::Mat dist; /* 5x1 CV_64F，默认全零表示无畸变 */
    int width = 0;
    int height = 0;

    CameraIntrinsics();
    /* 读 OpenCV calibrateCamera 写出的 YAML。 */
    bool load(const std::string& path);
    bool valid() const;
};

struct ArmorModelSpec {
    double width_mm = 0.0;  /* 灯条矩形宽 */
    double height_mm = 0.0; /* 灯条矩形高 */
    double tower_radius_mm = 275.0;
    double tilt_deg = 15.0; /* 法向朝下为正，仰角应为 -tilt_deg */
    double max_reprojection_px = 3.0;
    double max_elevation_error_deg = 5.0;
};

struct ArmorObservation {
    bool valid = false;
    cv::Vec3d t_mm = {0.0, 0.0, 0.0};
    cv::Matx33d R = cv::Matx33d::eye(); /* 板 -> 相机 */
    cv::Vec3d normal = {0.0, 0.0, 1.0};
    cv::Vec3d axis_mm = {0.0, 0.0, 0.0}; /* 板心高度处的塔轴点，相机系 */
    double elevation_deg = 0.0;
    double reprojection_px = 0.0;
    float confidence = 0.0f; /* 沿用检测器的置信度 */
};

class ArmorPoseSolver {
public:
    ArmorPoseSolver(const CameraIntrinsics& camera, const ArmorModelSpec& model);

    /* world_up_cam 是世界竖直方向在相机系下的表示（由 IMU 姿态给出）。
     * 返回 false 表示解不可用（点在相机后方、重投影过大、倾角先验不符）。 */
    bool solve(const ArmorCandidate& candidate, const cv::Vec3d& world_up_cam,
               ArmorObservation& out) const;

    const CameraIntrinsics& camera() const { return camera_; }
    const ArmorModelSpec& model() const { return model_; }

private:
    CameraIntrinsics camera_;
    ArmorModelSpec model_;
};

/* 由板位姿反推板心高度处的塔轴点：
 *   axis = t - tower_radius * normalize(n - (n·up) up)
 * world_up_cam 是世界竖直方向在相机系下的表示。必须用水平投影：板面有 15°
 * 倾角，直接用原始法向会把轴算低约 71 mm。法向接近竖直时返回 false。 */
bool tower_axis_from_pose(const cv::Vec3d& t_mm, const cv::Matx33d& R,
                          double tower_radius_mm,
                          const cv::Vec3d& world_up_cam, cv::Vec3d& axis_mm);

/* v 相对水平面的仰角（度）。对装甲板法向，该值应等于 -tilt_deg。 */
double elevation_deg(const cv::Vec3d& v, const cv::Vec3d& world_up);

/* 冲刺期间板转过的角度：|omega| * t_flight，单位弧度。 */
double trigger_angle_rad(double omega_rad_s, double t_flight_s);

} /* namespace perception */

#endif
