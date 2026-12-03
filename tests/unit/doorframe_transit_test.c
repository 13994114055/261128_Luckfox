#include "doorframe_transit.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    DoorframeProfile profile;
    DoorframeProfileConfig profile_config = {
        .gate_speed_mps = 2.0f,
        .planned_accel_mps2 = 2.0f,
        .gate_distance_m = 2.0f,
    };
    assert(doorframe_profile_build(&profile_config, &profile) == 0);

    DoorframeTransit transit;
    DoorframeTransitConfig config = {
        .profile = profile,
        .gate_normal_pitch_deg = 15.0f,
        .dynamic_pitch_deg = 4.0f,
        .max_runtime_us = 3000000,
    };
    assert(doorframe_transit_init(&transit, &config) == 0);

    DoorframeTransitOutput output;
    assert(doorframe_transit_step(&transit,
                                  &(DoorframeTransitInput){.now_us = 1000},
                                  &output) == 0);
    assert(output.state == DOORFRAME_TRANSIT_WAIT_READY);

    assert(doorframe_transit_step(&transit,
                                  &(DoorframeTransitInput){
                                      .ready_to_cross = 1, .now_us = 2000},
                                  &output) == 0);
    assert(output.state == DOORFRAME_TRANSIT_ACCELERATE);
    assert(output.desired_pitch_deg == 19.0f);

    assert(doorframe_transit_step(&transit,
                                  &(DoorframeTransitInput){.now_us = 1002000},
                                  &output) == 0);
    assert(output.state == DOORFRAME_TRANSIT_COMMIT);
    assert(output.committed == 1);
    assert(output.desired_speed_mps == 2.0f);

    assert(doorframe_transit_step(&transit,
                                  &(DoorframeTransitInput){.now_us = 2002000},
                                  &output) == 0);
    assert(output.complete == 1);

    puts("doorframe transit state and profile integration PASS");
    return 0;
}
