/* 相机标定工具：读棋盘格图像，输出内参、畸变和重投影误差。
 *
 * 用法：
 *   calibrate_camera [--pattern 9x6] [--square 20] [--out camera.yaml] 图像...
 *
 * --pattern 是**内侧角点数**（不是格子数），例如 9x6 表示横向 9 个、纵向 6 个
 * 内侧角点。--square 是格子边长，单位毫米，必须和实际打印尺寸一致。
 *
 * 输出是 OpenCV 标准 YAML，armor_pose 里的 CameraIntrinsics::load 直接读。
 */

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

void usage(const char* argv0)
{
    std::fprintf(stderr,
                 "用法: %s [--pattern 9x6] [--square 20] [--out camera.yaml] 图像...\n",
                 argv0);
}

} /* namespace */

int main(int argc, char** argv)
{
    int cols = 9;
    int rows = 6;
    double square_mm = 20.0;
    std::string out_path = "camera.yaml";
    std::vector<std::string> images;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--pattern" && i + 1 < argc) {
            std::sscanf(argv[++i], "%dx%d", &cols, &rows);
        } else if (arg == "--square" && i + 1 < argc) {
            square_mm = std::atof(argv[++i]);
        } else if (arg == "--out" && i + 1 < argc) {
            out_path = argv[++i];
        } else {
            images.push_back(arg);
        }
    }
    if (images.empty() || cols < 3 || rows < 3 || square_mm <= 0.0) {
        usage(argv[0]);
        return 2;
    }

    const cv::Size pattern(cols, rows);
    std::vector<std::vector<cv::Point3f>> object_points;
    std::vector<std::vector<cv::Point2f>> image_points;
    cv::Size image_size;

    for (const std::string& path : images) {
        const cv::Mat gray = cv::imread(path, cv::IMREAD_GRAYSCALE);
        if (gray.empty()) {
            std::fprintf(stderr, "读取失败: %s\n", path.c_str());
            continue;
        }
        if (image_size.width == 0) {
            image_size = gray.size();
        } else if (gray.size() != image_size) {
            std::fprintf(stderr, "尺寸不一致，跳过: %s\n", path.c_str());
            continue;
        }

        std::vector<cv::Point2f> corners;
        bool found = cv::findChessboardCornersSB(
            gray, pattern, corners,
            cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);
        if (!found) {
            found = cv::findChessboardCorners(
                gray, pattern, corners,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
            if (found)
                cv::cornerSubPix(gray, corners, cv::Size(11, 11),
                                 cv::Size(-1, -1),
                                 cv::TermCriteria(cv::TermCriteria::EPS +
                                                      cv::TermCriteria::COUNT,
                                                  30, 0.01));
        }
        if (!found) {
            std::fprintf(stderr, "未检测到棋盘格，跳过: %s\n", path.c_str());
            continue;
        }

        std::vector<cv::Point3f> object;
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                object.emplace_back(static_cast<float>(c * square_mm),
                                    static_cast<float>(r * square_mm), 0.0f);
        object_points.push_back(object);
        image_points.push_back(corners);
    }

    if (object_points.size() < 5) {
        std::fprintf(stderr, "有效图像 %zu 张，至少需要 5 张\n",
                     object_points.size());
        return 1;
    }

    cv::Mat camera_matrix;
    cv::Mat dist_coeffs;
    std::vector<cv::Mat> rvecs, tvecs;
    const double rms = cv::calibrateCamera(object_points, image_points,
                                           image_size, camera_matrix,
                                           dist_coeffs, rvecs, tvecs);

    std::printf("图像 %zu 张，尺寸 %dx%d\n", object_points.size(),
                image_size.width, image_size.height);
    std::printf("整体重投影 RMS = %.3f px\n", rms);
    for (size_t i = 0; i < object_points.size(); ++i) {
        std::vector<cv::Point2d> projected;
        cv::projectPoints(object_points[i], rvecs[i], tvecs[i], camera_matrix,
                          dist_coeffs, projected);
        double sum = 0.0;
        for (size_t k = 0; k < projected.size(); ++k) {
            const double dx = projected[k].x - image_points[i][k].x;
            const double dy = projected[k].y - image_points[i][k].y;
            sum += dx * dx + dy * dy;
        }
        std::printf("  图 %2zu 平均误差 = %.3f px\n", i + 1,
                    std::sqrt(sum / static_cast<double>(projected.size())));
    }

    cv::FileStorage fs(out_path, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        std::fprintf(stderr, "无法写入: %s\n", out_path.c_str());
        return 1;
    }
    fs << "image_width" << image_size.width;
    fs << "image_height" << image_size.height;
    fs << "camera_matrix" << camera_matrix;
    fs << "distortion_coefficients" << dist_coeffs;
    fs << "rms" << rms;
    fs << "images" << static_cast<int>(object_points.size());
    fs.release();
    std::printf("已写入 %s\n", out_path.c_str());
    return 0;
}
