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
    assert(attitude_health_is_stable(&input, &policy, &stable) == 0);
    assert(stable == 1);
    input.roll_deg = 9.0f;
    assert(attitude_health_is_stable(&input, &policy, &stable) == 0);
    assert(stable == 0);
    input.valid = 0;
    assert(attitude_health_is_stable(&input, &policy, &stable) == 0);
    assert(stable == 0);
    puts("attitude health predicate PASS");
    return 0;
}
