#ifndef LUCKFOX_LIGHT_BAR_DETECTOR_H
#define LUCKFOX_LIGHT_BAR_DETECTOR_H

/* 旧装甲板的双灯条检测。YOLO 接入后它会保留为：
 *   1. 没有模型时的回退方案；
 *   2. YOLO 给出 ROI 后的角点精修前端。
 *
 * 参数默认值按常见室内照明估的，不保证比赛现场可用，必须用实拍图调。
 */

#include "detector.h"

#include <opencv2/core.hpp>

#include <vector>

namespace perception {

struct LightBarParams {
    int binary_threshold = 200;
    int min_bar_area_px = 25;

    float min_bar_length_px = 20.0f;
    float max_bar_length_px = 400.0f;
    float min_bar_aspect = 2.0f;
    float max_bar_aspect = 12.0f;

    float max_angle_diff_deg = 10.0f;
    float max_length_ratio = 1.5f;
    float max_perpendicular_dev_deg = 20.0f;
    float min_gap_ratio = 0.8f; /* 灯条中心距 / 平均灯条长度 */
    float max_gap_ratio = 4.0f;

    float dedupe_center_px = 24.0f;
    int max_candidates = 8;
};

struct DetectStats {
    int bars = 0;
    int pairs = 0;
};

class LightBarDetector final : public IArmorDetector {
public:
    explicit LightBarDetector(const LightBarParams& params = LightBarParams());

    std::vector<ArmorCandidate> detect(const cv::Mat& bgr) override;
    const char* name() const override { return "light_bar"; }

    const DetectStats& stats() const { return stats_; }
    const LightBarParams& params() const { return params_; }
    void set_params(const LightBarParams& params) { params_ = params; }

private:
    struct Bar {
        cv::Point2f top;
        cv::Point2f bottom;
        cv::Point2f center;
        float length = 0.0f;
        float width = 0.0f;
        float angle_deg = 0.0f; /* 长轴方向，图像坐标系 */
    };

    std::vector<Bar> find_bars(const cv::Mat& gray) const;
    bool pair_bars(const Bar& a, const Bar& b, ArmorCandidate& out) const;
    static void dedupe(std::vector<ArmorCandidate>& candidates, float min_dist);

    LightBarParams params_;
    DetectStats stats_;
};

/* 把检测结果画到图像上，调试用；返回新图，不修改输入。 */
cv::Mat draw_candidates(const cv::Mat& bgr,
                        const std::vector<ArmorCandidate>& candidates);

} /* namespace perception */

#endif
