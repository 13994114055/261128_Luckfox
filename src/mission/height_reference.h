#ifndef LUCKFOX_HEIGHT_REFERENCE_H
#define LUCKFOX_HEIGHT_REFERENCE_H

#include <stdint.h>

/* Task-owned trajectory, not part of a position/altitude controller. */
typedef struct {
    float start_m, target_m, rate_m_s, current_m;
    uint64_t started_us, last_step_us;
    uint8_t initialized, active;
} HeightReference;

void height_reference_reset(HeightReference *reference);
/* Start/replace an ascent from an explicitly supplied reference. Finite
 * 0.08..5.8m endpoints, target>=start, finite rate>0; no flight defaults.
 * Caller supplies the same height frame and clock as its controller. */
int height_reference_start(HeightReference *reference, float start_m,
                            float target_m, float rate_m_s, uint64_t now_us);
/* Pure reference generation; no controller, sensor, ControlIntent or IO.
 * Time rollback cancels and returns -1 without modifying height_m. */
int height_reference_step(HeightReference *reference, uint64_t now_us,
                           float *height_m);
/* Retain last reference. Caller owns cancellation on landing/control fault,
 * safety override and all flight authorization; completion is not arrival. */
void height_reference_cancel(HeightReference *reference);

#endif
