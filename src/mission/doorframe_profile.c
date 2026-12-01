#include "doorframe_profile.h"

int doorframe_profile_build(const DoorframeProfileConfig *config,
                            DoorframeProfile *profile)
{
    if (!config || !profile || config->gate_speed_mps <= 0.0f ||
        config->planned_accel_mps2 <= 0.0f || config->gate_distance_m <= 0.0f)
        return -1;

    profile->gate_speed_mps = config->gate_speed_mps;
    profile->planned_accel_mps2 = config->planned_accel_mps2;
    profile->accel_time_s = config->gate_speed_mps / config->planned_accel_mps2;
    profile->accel_distance_m =
        config->gate_speed_mps * config->gate_speed_mps /
        (2.0f * config->planned_accel_mps2);
    if (profile->accel_distance_m > config->gate_distance_m)
        return -1;

    profile->cruise_distance_m =
        config->gate_distance_m - profile->accel_distance_m;
    profile->cruise_time_s = profile->cruise_distance_m / config->gate_speed_mps;
    profile->total_time_s = profile->accel_time_s + profile->cruise_time_s;
    return 0;
}

float doorframe_profile_speed(const DoorframeProfile *profile, float t_s)
{
    if (!profile || t_s <= 0.0f)
        return 0.0f;
    if (t_s < profile->accel_time_s)
        return t_s * profile->planned_accel_mps2;
    return profile->gate_speed_mps;
}
