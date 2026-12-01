#include "armor_pose.h"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace perception {

namespace {

std::vector<cv::Point3d> plate_object_points(const ArmorModelSpec& model)
{
    const double hw = 0.5 * model.width_mm;
    const double hh = 0.5 * model.height_mm;
    /* 与检测器一致：TL、TR、BR、BL。板坐标系 x 向右、y 向上、z 朝外。 */
    return {{-hw, hh, 0.0}, {hw, hh, 0.0}, {hw, -hh, 0.0}, {-hw, -hh, 0.0}};
}

std::vector<cv::Point2d> candidate_points(const ArmorCandidate& candidate)
{
    std::vector<cv::Point2d> points;
    points.reserve(4);
    for (int i = 0; i < 4; ++i)
        points.emplace_back(candidate.corners[i].x, candidate.corners[i].y);
    return points;
}

double reprojection_rms(const std::vector<cv::Point3d>& object_points,
                        const std::vector<cv::Point2d>& image_points,
                        const cv::Mat& rvec, const cv::Mat& tvec,
                        const CameraIntrinsics& camera)
{
    std::vector<cv::Point2d> projected;
    cv::projectPoints(object_points, rvec, tvec, camera.K, camera.dist,
                      projected);
    double sum = 0.0;
    for (size_t i = 0; i < image_points.size(); ++i) {
        const double dx = projected[i].x - image_points[i].x;
        const double dy = projected[i].y - image_points[i].y;
        sum += dx * dx + dy * dy;
    }
    return std::sqrt(sum / static_cast<double>(image_points.size()));
}

} /* namespace */

CameraIntrinsics::CameraIntrinsics()
    : dist(cv::Mat::zeros(5, 1, CV_64F))
{
}

bool CameraIntrinsics::load(const std::string& path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) return false;

    cv::Mat k;
    fs["camera_matrix"] >> k;
    if (k.empty() || k.rows != 3 || k.cols != 3) return false;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) K(r, c) = k.at<double>(r, c);

    cv::Mat d;
    fs["distortion_coefficients"] >> d;
    if (!d.empty()) {
        const cv::Mat dense = d.reshape(1, 1);
        dist = cv::Mat::zeros(5, 1, CV_64F);
        for (int i = 0; i < 5 && i < dense.cols; ++i)
            dist.at<double>(i, 0) = dense.at<double>(0, i);
    }

    if (!fs["image_width"].empty()) fs["image_width"] >> width;
    if (!fs["image_height"].empty()) fs["image_height"] >> height;
    return valid();
}

bool CameraIntrinsics::valid() const
{
    return K(0, 0) > 1.0 && K(1, 1) > 1.0;
}

ArmorPoseSolver::ArmorPoseSolver(const CameraIntrinsics& camera,
                                 const ArmorModelSpec& model)
    : camera_(camera), model_(model)
{
}

bool ArmorPoseSolver::solve(const ArmorCandidate& candidate,
                            const cv::Vec3d& world_up_cam,
                            ArmorObservation& out) const
{
    out = ArmorObservation{};
    if (!camera_.valid() || model_.width_mm <= 0.0 || model_.height_mm <= 0.0)
        return false;

    const std::vector<cv::Point3d> object_points = plate_object_points(model_);
    const std::vector<cv::Point2d> image_points = candidate_points(candidate);

    std::vector<cv::Mat> rvecs, tvecs;
    const int solutions = cv::solvePnPGeneric(
        object_points, image_points, camera_.K, camera_.dist, rvecs, tvecs,
        false, cv::SOLVEPNP_IPPE);
    if (solutions <= 0) return false;

    /* 平面目标有两组解，取在相机前方且重投影最小的那个。 */
    int best = -1;
    double best_error = 0.0;
    for (int i = 0; i < solutions; ++i) {
        if (tvecs[i].at<double>(2) <= 50.0) continue;
        const double error = reprojection_rms(object_points, image_points,
                                              rvecs[i], tvecs[i], camera_);
        if (best < 0 || error < best_error) {
            best = i;
            best_error = error;
        }
    }
    if (best < 0) return false;

    cv::Mat rvec = rvecs[best].clone();
    cv::Mat tvec = tvecs[best].clone();
    cv::solvePnP(object_points, image_points, camera_.K, camera_.dist, rvec,
                 tvec, true, cv::SOLVEPNP_ITERATIVE);

    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);

    const double error = reprojection_rms(object_points, image_points, rvec,
                                          tvec, camera_);
    if (error > model_.max_reprojection_px) return false;

    out.t_mm = cv::Vec3d(tvec.at<double>(0), tvec.at<double>(1),
                         tvec.at<double>(2));
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            out.R(r, c) = rotation.at<double>(r, c);
    out.normal = cv::Vec3d(out.R(0, 2), out.R(1, 2), out.R(2, 2));
    out.reprojection_px = error;
    out.confidence = candidate.confidence;

    tower_axis_from_pose(out.t_mm, out.R, model_.tower_radius_mm, world_up_cam,
                         out.axis_mm);
    out.elevation_deg = elevation_deg(out.normal, world_up_cam);

    /* 板面固定下倾，仰角必须和先验一致；偏离说明位姿解翻转或角点错了。 */
    if (std::fabs(out.elevation_deg + model_.tilt_deg) >
        model_.max_elevation_error_deg)
        return false;

    out.valid = true;
    return true;
}

bool tower_axis_from_pose(const cv::Vec3d& t_mm, const cv::Matx33d& R,
                          double tower_radius_mm,
                          const cv::Vec3d& world_up_cam, cv::Vec3d& axis_mm)
{
    if (tower_radius_mm <= 0.0) return false;

    cv::Vec3d up = world_up_cam;
    const double up_norm = cv::norm(up);
    if (up_norm < 1e-9) return false;
    up /= up_norm;

    const cv::Vec3d normal(R(0, 2), R(1, 2), R(2, 2));
    const cv::Vec3d horizontal = normal - normal.dot(up) * up;
    const double horizontal_norm = cv::norm(horizontal);
    if (horizontal_norm < 1e-6) return false; /* 法向接近竖直，投影退化 */

    axis_mm = t_mm - tower_radius_mm * (horizontal / horizontal_norm);
    return true;
}

double elevation_deg(const cv::Vec3d& v, const cv::Vec3d& world_up)
{
    const double v_norm = cv::norm(v);
    const double up_norm = cv::norm(world_up);
    if (v_norm < 1e-9 || up_norm < 1e-9) return 0.0;

    double cosine = v.dot(world_up) / (v_norm * up_norm);
    cosine = std::max(-1.0, std::min(1.0, cosine));
    return std::asin(cosine) * 180.0 / CV_PI;
}

double trigger_angle_rad(double omega_rad_s, double t_flight_s)
{
    return std::fabs(omega_rad_s) * std::fabs(t_flight_s);
}

} /* namespace perception */
