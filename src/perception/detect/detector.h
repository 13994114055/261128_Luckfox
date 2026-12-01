#ifndef LUCKFOX_PERCEPTION_DETECTOR_H
#define LUCKFOX_PERCEPTION_DETECTOR_H

/* 检测后端的公共接口。
 *
 * 现在只有灯条检测（LightBarDetector），以后接 YOLO 时新增一个实现即可：
 * 角点精修、PnP、任务逻辑都只依赖这个接口，不依赖具体检测算法。
 *
 * 角点约定：TL、TR、BR、BL，与 pose/armor_pose 的平面 PnP 一致。
 */

#include <opencv2/core.hpp>

#include <vector>

namespace perception {

struct ArmorCandidate {
    cv::Point2f corners[4] = {}; /* TL, TR, BR, BL */
    cv::Point2f center = {};
    float width_px = 0.0f;
    float height_px = 0.0f;
    float angle_deg = 0.0f;
    float confidence = 0.0f;
};

class IArmorDetector {
public:
    virtual ~IArmorDetector() = default;

    /* 返回按置信度降序排列的候选。实现不得修改输入图像。 */
    virtual std::vector<ArmorCandidate> detect(const cv::Mat& bgr) = 0;

    /* 用于日志和调试输出。 */
    virtual const char* name() const = 0;
};

} /* namespace perception */

#endif
