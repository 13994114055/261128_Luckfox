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

/* yaw_rate_limit_dps: expected yaw-rate limit for an intentional commanded
 * yaw maneuver. Above the policy limit it widens ONLY the yaw-axis rate
 * check; roll/pitch rates and both angles keep policy limits. Non-positive
 * values fall back to the policy limit. */
int attitude_health_is_stable(const AttitudeHealthInput *input,
                              const AttitudeHealthPolicy *policy,
                              float yaw_rate_limit_dps,
                              uint8_t *stable);

#endif
