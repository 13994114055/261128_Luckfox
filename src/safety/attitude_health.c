#include "attitude_health.h"

#include <math.h>

int attitude_health_is_stable(const AttitudeHealthInput *input,
                              const AttitudeHealthPolicy *policy,
                              float yaw_rate_limit_dps,
                              uint8_t *stable)
{
    if (!input || !policy || !stable || policy->max_abs_angle_deg < 0.0f ||
        policy->max_abs_rate_dps < 0.0f)
        return -1;
    *stable = 0;
    if (!input->valid) return 0;
    const float yaw_limit = yaw_rate_limit_dps > policy->max_abs_rate_dps ?
        yaw_rate_limit_dps : policy->max_abs_rate_dps;
    *stable = (uint8_t)(fabsf(input->roll_deg) <= policy->max_abs_angle_deg &&
                        fabsf(input->pitch_deg) <= policy->max_abs_angle_deg &&
                        fabsf(input->roll_rate_dps) <= policy->max_abs_rate_dps &&
                        fabsf(input->pitch_rate_dps) <= policy->max_abs_rate_dps &&
                        fabsf(input->yaw_rate_dps) <= yaw_limit);
    return 0;
}
