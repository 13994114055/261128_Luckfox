/* 检测 + 位姿的命令行调试工具。
 *
 *   armor_detect_cli <图像...> [--save 目录] [--calib camera.yaml]
 *                    [--model 宽,高[,塔半径[,倾角]]] [--up x,y,z]
 *
 * 只跑真实图像。不给 --calib/--model 时只输出检测结果；给全了就额外输出
 * 位姿、塔轴和倾角校验值。
 */

#include "armor_pose.h"
#include "light_bar_detector.h"

#include <opencv2/imgcodecs.hpp>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

std::string stem_of(const std::string& path)
{
    const size_t slash = path.find_last_of("/\\");
    std::string name = (slash == std::string::npos) ? path : path.substr(slash + 1);
    const size_t dot = name.find_last_of('.');
    return (dot == std::string::npos) ? name : name.substr(0, dot);
}

bool split_numbers(const std::string& text, double* values, int max_values,
                   int& count)
{
    count = 0;
    size_t begin = 0;
    while (begin <= text.size() && count < max_values) {
        const size_t comma = text.find(',', begin);
        const std::string token =
            text.substr(begin, comma == std::string::npos ? std::string::npos
                                                          : comma - begin);
        if (token.empty()) break;
        values[count++] = std::atof(token.c_str());
        if (comma == std::string::npos) break;
        begin = comma + 1;
    }
    return count > 0;
}

void usage(const char* argv0)
{
    std::fprintf(stderr,
                 "用法: %s <图像...> [--save 目录] [--calib camera.yaml] "
                 "[--model 宽,高[,塔半径[,倾角]]] [--up x,y,z]\n",
                 argv0);
}

} /* namespace */

int main(int argc, char** argv)
{
    std::string save_dir;
    std::string calib_path;
    perception::ArmorModelSpec model;
    bool have_model = false;
    cv::Vec3d up(0.0, -1.0, 0.0); /* 相机水平时，世界竖直方向朝上 = -y */
    std::vector<std::string> paths;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--save" && i + 1 < argc) {
            save_dir = argv[++i];
        } else if (arg == "--calib" && i + 1 < argc) {
            calib_path = argv[++i];
        } else if (arg == "--model" && i + 1 < argc) {
            double v[4] = {0, 0, 275.0, 15.0};
            int n = 0;
            if (!split_numbers(argv[++i], v, 4, n)) {
                std::fprintf(stderr, "--model 格式错误\n");
                return 2;
            }
            model.width_mm = v[0];
            model.height_mm = (n > 1) ? v[1] : v[0];
            model.tower_radius_mm = (n > 2) ? v[2] : 275.0;
            model.tilt_deg = (n > 3) ? v[3] : 15.0;
            have_model = true;
        } else if (arg == "--up" && i + 1 < argc) {
            double v[3] = {0, -1, 0};
            int n = 0;
            if (!split_numbers(argv[++i], v, 3, n) || n != 3) {
                std::fprintf(stderr, "--up 格式错误，需要 x,y,z\n");
                return 2;
            }
            up = cv::Vec3d(v[0], v[1], v[2]);
        } else {
            paths.push_back(arg);
        }
    }
    if (paths.empty()) {
        usage(argv[0]);
        return 2;
    }

    perception::CameraIntrinsics camera;
    if (!calib_path.empty() && !camera.load(calib_path)) {
        std::fprintf(stderr, "读取标定失败: %s\n", calib_path.c_str());
        return 2;
    }

    std::unique_ptr<perception::ArmorPoseSolver> solver;
    if (camera.valid() && have_model && model.width_mm > 0.0 &&
        model.height_mm > 0.0) {
        solver = std::make_unique<perception::ArmorPoseSolver>(camera, model);
    }

    perception::LightBarDetector detector;
    int images = 0;
    int with_candidate = 0;
    int with_pose = 0;

    for (const std::string& path : paths) {
        const cv::Mat image = cv::imread(path, cv::IMREAD_COLOR);
        if (image.empty()) {
            std::fprintf(stderr, "读取失败: %s\n", path.c_str());
            continue;
        }
        ++images;

        const std::vector<perception::ArmorCandidate> candidates =
            detector.detect(image);
        const perception::DetectStats& stats = detector.stats();
        std::printf("%s: %dx%d 灯条=%d 配对=%d 候选=%zu\n", path.c_str(),
                    image.cols, image.rows, stats.bars, stats.pairs,
                    candidates.size());
        if (!candidates.empty()) ++with_candidate;

        for (size_t i = 0; i < candidates.size(); ++i) {
            const perception::ArmorCandidate& c = candidates[i];
            std::printf("  #%zu conf=%.2f center=(%.1f, %.1f) w=%.1f h=%.1f\n",
                        i, static_cast<double>(c.confidence),
                        static_cast<double>(c.center.x),
                        static_cast<double>(c.center.y),
                        static_cast<double>(c.width_px),
                        static_cast<double>(c.height_px));
            for (int k = 0; k < 4; ++k)
                std::printf("    corner%d=(%.1f, %.1f)\n", k,
                            static_cast<double>(c.corners[k].x),
                            static_cast<double>(c.corners[k].y));
            if (!solver) continue;

            perception::ArmorObservation observation;
            if (!solver->solve(c, up, observation)) {
                std::printf("    pose: 不可用（重投影或倾角校验未通过）\n");
                continue;
            }
            ++with_pose;
            std::printf("    pose: t=(%.1f, %.1f, %.1f) mm reproj=%.2f px "
                        "elev=%.1f deg axis=(%.1f, %.1f, %.1f)\n",
                        observation.t_mm[0], observation.t_mm[1],
                        observation.t_mm[2], observation.reprojection_px,
                        observation.elevation_deg, observation.axis_mm[0],
                        observation.axis_mm[1], observation.axis_mm[2]);
        }

        if (!save_dir.empty()) {
            const std::string out = save_dir + "/" + stem_of(path) + ".detect.jpg";
            if (!cv::imwrite(out, perception::draw_candidates(image, candidates)))
                std::fprintf(stderr, "写入失败: %s\n", out.c_str());
        }
    }

    std::printf("共处理 %d 张，检测到目标 %d 张", images, with_candidate);
    if (solver) std::printf("，得到位姿 %d 个", with_pose);
    std::printf("\n");
    return images == 0 ? 1 : 0;
}
