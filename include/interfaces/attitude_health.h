#ifndef LUCKFOX_ATTITUDE_HEALTH_H
#define LUCKFOX_ATTITUDE_HEALTH_H

#include <stdint.h>

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_rate_dps;
    float roll_rate_dps;
    float pitch_rate_dps;
    uint8_t valid;
} AttitudeHealthInput;

typedef struct {
    float max_abs_angle_deg;
    float max_abs_rate_dps;
} AttitudeHealthPolicy;

int attitude_health_is_stable(const AttitudeHealthInput *input,
                              const AttitudeHealthPolicy *policy,
                              uint8_t *stable);

#endif
