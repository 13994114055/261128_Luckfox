#include "attitude_health.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const AttitudeHealthPolicy policy = {
        .max_abs_angle_deg = 8.0f,
        .max_abs_rate_dps = 30.0f,
    };
    AttitudeHealthInput input = {
        .roll_deg = 5.0f, .pitch_deg = -4.0f,
        .roll_rate_dps = 10.0f, .pitch_rate_dps = -8.0f,
        .yaw_rate_dps = 12.0f, .valid = 1,
    };
    uint8_t stable = 0;
    assert(attitude_health_is_stable(&input, &policy,
                                     policy.max_abs_rate_dps, &stable) == 0);
    assert(stable == 1);
    input.roll_deg = 9.0f;
    assert(attitude_health_is_stable(&input, &policy,
                                     policy.max_abs_rate_dps, &stable) == 0);
    assert(stable == 0);
    input.valid = 0;
    assert(attitude_health_is_stable(&input, &policy,
                                     policy.max_abs_rate_dps, &stable) == 0);
    assert(stable == 0);

    /* Yaw-maneuver exemption: a commanded spin exceeds the policy rate.
     * The yaw axis widens to the expected limit only; roll/pitch rates and
     * both angles still enforce the policy limits. */
    input.valid = 1;
    input.roll_deg = 5.0f;
    input.yaw_rate_dps = 90.0f; /* spin rate above the 30 dps policy */
    assert(attitude_health_is_stable(&input, &policy, 90.0f, &stable) == 0);
    assert(stable == 1);
    /* Same spin WITHOUT the declaration stays unstable. */
    assert(attitude_health_is_stable(&input, &policy,
                                     policy.max_abs_rate_dps, &stable) == 0);
    assert(stable == 0);
    /* The exemption never rescues a roll/pitch rate violation. */
    input.roll_rate_dps = 40.0f;
    assert(attitude_health_is_stable(&input, &policy, 90.0f, &stable) == 0);
    assert(stable == 0);
    input.roll_rate_dps = 10.0f;
    /* The exemption never rescues an angle violation. */
    input.pitch_deg = 12.0f;
    assert(attitude_health_is_stable(&input, &policy, 90.0f, &stable) == 0);
    assert(stable == 0);
    /* A non-positive limit falls back to the policy limit. */
    input.pitch_deg = -4.0f;
    input.yaw_rate_dps = 35.0f;
    assert(attitude_health_is_stable(&input, &policy, 0.0f, &stable) == 0);
    assert(stable == 0);
    assert(attitude_health_is_stable(&input, &policy, 40.0f, &stable) == 0);
    assert(stable == 1);

    puts("attitude health predicate PASS");
    return 0;
}
