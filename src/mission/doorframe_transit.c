#include "doorframe_transit.h"

#include <string.h>

static void reset_output(DoorframeTransitOutput *output)
{
    memset(output, 0, sizeof(*output));
}

int doorframe_transit_init(DoorframeTransit *transit,
                           const DoorframeTransitConfig *config)
{
    if (!transit || !config || config->profile.total_time_s <= 0.0f ||
        config->profile.gate_speed_mps <= 0.0f ||
        config->max_runtime_us == 0)
        return -1;
    memset(transit, 0, sizeof(*transit));
    transit->config = *config;
    transit->state = DOORFRAME_TRANSIT_WAIT_READY;
    return 0;
}

int doorframe_transit_step(DoorframeTransit *transit,
                           const DoorframeTransitInput *input,
                           DoorframeTransitOutput *output)
{
    if (!transit || !input || !output || input->now_us == 0) return -1;
    reset_output(output);

    if (transit->state == DOORFRAME_TRANSIT_WAIT_READY) {
        if (input->abort_requested) {
            transit->state = DOORFRAME_TRANSIT_ABORTED;
        } else if (input->ready_to_cross) {
            transit->started_us = input->now_us;
            transit->state = DOORFRAME_TRANSIT_ACCELERATE;
        }
    } else if (input->abort_requested &&
               transit->state != DOORFRAME_TRANSIT_COMPLETE) {
        transit->state = DOORFRAME_TRANSIT_ABORTED;
    }

    uint64_t elapsed_us = transit->started_us == 0 ? 0 :
                          input->now_us - transit->started_us;
    if (transit->started_us != 0 &&
        (input->now_us < transit->started_us ||
         elapsed_us > transit->config.max_runtime_us)) {
        transit->state = DOORFRAME_TRANSIT_ABORTED;
        elapsed_us = input->now_us >= transit->started_us ?
                     input->now_us - transit->started_us : 0;
    }

    const float elapsed_s = (float)elapsed_us / 1000000.0f;
    if (transit->state == DOORFRAME_TRANSIT_ACCELERATE) {
        output->desired_speed_mps = doorframe_profile_speed(
            &transit->config.profile, elapsed_s);
        output->desired_pitch_deg = transit->config.gate_normal_pitch_deg +
                                    transit->config.dynamic_pitch_deg;
        if (elapsed_s >= transit->config.profile.accel_time_s)
            transit->state = DOORFRAME_TRANSIT_COMMIT;
    } else if (transit->state == DOORFRAME_TRANSIT_COMMIT) {
        output->desired_speed_mps = transit->config.profile.gate_speed_mps;
        output->desired_pitch_deg = transit->config.gate_normal_pitch_deg +
                                    transit->config.dynamic_pitch_deg;
        if (elapsed_s >= transit->config.profile.total_time_s)
            transit->state = DOORFRAME_TRANSIT_COMPLETE;
    }

    output->state = transit->state;
    output->elapsed_us = elapsed_us;
    output->active = (uint8_t)(transit->state == DOORFRAME_TRANSIT_ACCELERATE ||
                               transit->state == DOORFRAME_TRANSIT_COMMIT);
    output->committed = (uint8_t)(transit->state == DOORFRAME_TRANSIT_COMMIT);
    output->complete = (uint8_t)(transit->state == DOORFRAME_TRANSIT_COMPLETE);
    output->aborted = (uint8_t)(transit->state == DOORFRAME_TRANSIT_ABORTED);
    return 0;
}
