/*
 * msp_rc.h — 摇杆映射（纯数学，头文件内联，零依赖）
 *
 * 视觉偏移量(像素) → 摇杆值(µs)。放在单独头文件里，
 * 因为这是"控制律"，不是"通信"——别的项目可以只用它。
 */
#ifndef MIROMSP_RC_H
#define MIROMSP_RC_H

#include <stdint.h>

#define MSP_RC_MIN     1000
#define MSP_RC_MID     1500
#define MSP_RC_MAX     2000

static inline int msp_clamp_i(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/*
 * 像素偏移 → 摇杆值
 *   offset_px : 目标相对画面中心的像素偏移
 *   kp        : 增益（µs/px）
 *   sign      : +1 正向 / -1 反向（用于坐标翻转）
 *   lo,hi     : 限幅（建议 1100..1500）
 * 返回 µs
 */
static inline int msp_rc_from_offset(int offset_px, double kp, int sign, int lo, int hi)
{
    int v = MSP_RC_MID + sign * (int)(kp * (double)offset_px);
    return msp_clamp_i(v, lo, hi);
}

/* 通用限幅版：给定中位与增益 */
static inline int msp_rc_map(int offset_px, double kp, int center, int sign,
                             int lo, int hi)
{
    int v = center + sign * (int)(kp * (double)offset_px);
    return msp_clamp_i(v, lo, hi);
}

#endif /* MIROMSP_RC_H */
