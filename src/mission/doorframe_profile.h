#ifndef LUCKFOX_DOORFRAME_PROFILE_H
#define LUCKFOX_DOORFRAME_PROFILE_H

typedef struct {
    float gate_speed_mps;
    float planned_accel_mps2;
    float gate_distance_m;
} DoorframeProfileConfig;

typedef struct {
    float gate_speed_mps;
    float planned_accel_mps2;
    float accel_time_s;
    float accel_distance_m;
    float cruise_distance_m;
    float cruise_time_s;
    float total_time_s;
} DoorframeProfile;

/* Build a rest-to-gate-speed profile with a constant acceleration phase. */
int doorframe_profile_build(const DoorframeProfileConfig *config,
                            DoorframeProfile *profile);

/* Desired speed at elapsed time t for the profile. */
float doorframe_profile_speed(const DoorframeProfile *profile, float t_s);

#endif
