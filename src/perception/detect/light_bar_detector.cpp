#include "light_bar_detector.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace perception {

namespace {

constexpr float kPi = 3.14159265358979323846f;

float deg2rad(float d) { return d * kPi / 180.0f; }
float rad2deg(float r) { return r * 180.0f / kPi; }

/* 两条灯条的夹角按无向直线算，结果落在 [0, 90]。 */
float undirected_angle_diff(float a_deg, float b_deg)
{
    float d = std::fmod(std::fabs(a_deg - b_deg), 180.0f);
    return d > 90.0f ? 180.0f - d : d;
}

float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

} /* namespace */

LightBarDetector::LightBarDetector(const LightBarParams& params)
    : params_(params)
{
}

std::vector<LightBarDetector::Bar> LightBarDetector::find_bars(
    const cv::Mat& gray) const
{
    std::vector<Bar> bars;
    cv::Mat binary;
    cv::threshold(gray, binary, params_.binary_threshold, 255,
                  cv::THRESH_BINARY);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary, contours, cv::RETR_EXTERNAL,
                     cv::CHAIN_APPROX_SIMPLE);

    for (const auto& contour : contours) {
        if (cv::contourArea(contour) < params_.min_bar_area_px) continue;

        const cv::RotatedRect rect = cv::minAreaRect(contour);
        const float w = rect.size.width;
        const float h = rect.size.height;
        const float length = std::max(w, h);
        const float width = std::min(w, h);
        if (width <= 0.1f) continue;
        if (length < params_.min_bar_length_px ||
            length > params_.max_bar_length_px)
            continue;
        const float aspect = length / width;
        if (aspect < params_.min_bar_aspect || aspect > params_.max_bar_aspect)
            continue;

        /* OpenCV 4.5 之后 angle 落在 [0, 90)，长边可能沿 width 也可能沿 height。 */
        const float long_angle = (w >= h) ? rect.angle : rect.angle + 90.0f;
        const float dx = std::cos(deg2rad(long_angle));
        const float dy = std::sin(deg2rad(long_angle));

        Bar bar;
        bar.center = rect.center;
        const cv::Point2f half(dx * length * 0.5f, dy * length * 0.5f);
        const cv::Point2f p1 = bar.center + half;
        const cv::Point2f p2 = bar.center - half;
        if (p1.y <= p2.y) {
            bar.top = p1;
            bar.bottom = p2;
        } else {
            bar.top = p2;
            bar.bottom = p1;
        }
        bar.length = length;
        bar.width = width;
        bar.angle_deg = rad2deg(
            std::atan2(bar.bottom.y - bar.top.y, bar.bottom.x - bar.top.x));
        bars.push_back(bar);
    }
    return bars;
}

bool LightBarDetector::pair_bars(const Bar& a, const Bar& b,
                                 ArmorCandidate& out) const
{
    const float angle_diff = undirected_angle_diff(a.angle_deg, b.angle_deg);
    if (angle_diff > params_.max_angle_diff_deg) return false;

    const float len_max = std::max(a.length, b.length);
    const float len_min = std::min(a.length, b.length);
    if (len_min < 1.0f) return false;
    if (len_max / len_min > params_.max_length_ratio) return false;

    const cv::Point2f d = b.center - a.center;
    const float dist = std::sqrt(d.x * d.x + d.y * d.y);
    if (dist < 1.0f) return false;

    const float avg_len = 0.5f * (a.length + b.length);
    const float gap_ratio = dist / avg_len;
    if (gap_ratio < params_.min_gap_ratio || gap_ratio > params_.max_gap_ratio)
        return false;

    /* 两灯条连心线应大致垂直于灯条长轴。 */
    const float ax = std::cos(deg2rad(a.angle_deg));
    const float ay = std::sin(deg2rad(a.angle_deg));
    const float along = std::fabs(d.x * ax + d.y * ay) / dist;
    if (along > std::sin(deg2rad(params_.max_perpendicular_dev_deg)))
        return false;

    /* 用灯条长轴的法向判断谁在左、谁在右。 */
    const cv::Point2f perp(-ay, ax);
    const bool a_is_left = (perp.x * d.x + perp.y * d.y) < 0.0f;
    const Bar& left = a_is_left ? a : b;
    const Bar& right = a_is_left ? b : a;

    out.corners[0] = left.top;
    out.corners[1] = right.top;
    out.corners[2] = right.bottom;
    out.corners[3] = left.bottom;
    out.center = 0.25f * (out.corners[0] + out.corners[1] + out.corners[2] +
                          out.corners[3]);
    out.width_px = std::hypot(out.corners[1].x - out.corners[0].x,
                              out.corners[1].y - out.corners[0].y);
    out.height_px = std::hypot(out.corners[3].x - out.corners[0].x,
                               out.corners[3].y - out.corners[0].y);
    out.angle_deg = rad2deg(std::atan2(out.corners[1].y - out.corners[0].y,
                                       out.corners[1].x - out.corners[0].x));

    float conf = 1.0f;
    conf -= 0.35f * (angle_diff / params_.max_angle_diff_deg);
    conf -= 0.25f * ((len_max / len_min - 1.0f) /
                     (params_.max_length_ratio - 1.0f));
    conf -= 0.20f * (along /
                     std::sin(deg2rad(params_.max_perpendicular_dev_deg)));
    out.confidence = clamp01(conf);
    return true;
}

void LightBarDetector::dedupe(std::vector<ArmorCandidate>& candidates,
                              float min_dist)
{
    std::vector<ArmorCandidate> kept;
    for (const auto& candidate : candidates) {
        bool duplicate = false;
        for (const auto& other : kept) {
            const float dx = candidate.center.x - other.center.x;
            const float dy = candidate.center.y - other.center.y;
            if (std::sqrt(dx * dx + dy * dy) < min_dist) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) kept.push_back(candidate);
    }
    candidates.swap(kept);
}

std::vector<ArmorCandidate> LightBarDetector::detect(const cv::Mat& bgr)
{
    stats_ = DetectStats{};
    std::vector<ArmorCandidate> result;
    if (bgr.empty()) return result;

    cv::Mat gray;
    if (bgr.channels() == 3)
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    else
        gray = bgr;

    const std::vector<Bar> bars = find_bars(gray);
    stats_.bars = static_cast<int>(bars.size());

    for (size_t i = 0; i < bars.size(); ++i) {
        for (size_t j = i + 1; j < bars.size(); ++j) {
            ArmorCandidate candidate;
            if (pair_bars(bars[i], bars[j], candidate)) {
                result.push_back(candidate);
                ++stats_.pairs;
            }
        }
    }

    std::sort(result.begin(), result.end(),
              [](const ArmorCandidate& x, const ArmorCandidate& y) {
                  return x.confidence > y.confidence;
              });
    dedupe(result, params_.dedupe_center_px);
    if (params_.max_candidates > 0 &&
        result.size() > static_cast<size_t>(params_.max_candidates))
        result.resize(static_cast<size_t>(params_.max_candidates));
    return result;
}

cv::Mat draw_candidates(const cv::Mat& bgr,
                        const std::vector<ArmorCandidate>& candidates)
{
    cv::Mat canvas = bgr.clone();
    for (size_t i = 0; i < candidates.size(); ++i) {
        const ArmorCandidate& c = candidates[i];
        cv::Point pts[4];
        for (int k = 0; k < 4; ++k)
            pts[k] = cv::Point(cvRound(c.corners[k].x), cvRound(c.corners[k].y));
        const cv::Point* poly[1] = {pts};
        int count = 4;
        cv::polylines(canvas, poly, &count, 1, true, cv::Scalar(0, 255, 0), 2);
        cv::circle(canvas, cv::Point(cvRound(c.center.x), cvRound(c.center.y)), 3,
                   cv::Scalar(0, 0, 255), -1);
        char label[64];
        std::snprintf(label, sizeof(label), "#%zu c=%.2f", i,
                      static_cast<double>(c.confidence));
        cv::putText(canvas, label,
                    cv::Point(cvRound(c.center.x) + 6, cvRound(c.center.y) - 6),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
    }
    return canvas;
}

} /* namespace perception */
