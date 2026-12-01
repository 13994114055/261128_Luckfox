#include "doorframe_profile.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 1e-4f);
}

int main(void)
{
    DoorframeProfileConfig config = {
        .gate_speed_mps = 2.0f,
        .planned_accel_mps2 = 1.5f,
        .gate_distance_m = 3.0f,
    };
    DoorframeProfile profile;

    assert(doorframe_profile_build(&config, &profile) == 0);
    near(profile.accel_time_s, 2.0f / 1.5f);
    near(profile.accel_distance_m, 2.0f * 2.0f / 3.0f);
    near(profile.cruise_distance_m, 3.0f - 2.0f * 2.0f / 3.0f);
    near(doorframe_profile_speed(&profile, 0.0f), 0.0f);
    near(doorframe_profile_speed(&profile, profile.accel_time_s), 2.0f);
    near(doorframe_profile_speed(&profile, profile.total_time_s + 1.0f), 2.0f);

    config.gate_distance_m = 0.5f;
    assert(doorframe_profile_build(&config, &profile) < 0);
    config.gate_distance_m = 3.0f;
    config.planned_accel_mps2 = 0.0f;
    assert(doorframe_profile_build(&config, &profile) < 0);
    puts("doorframe speed profile formulas PASS");
    return 0;
}
