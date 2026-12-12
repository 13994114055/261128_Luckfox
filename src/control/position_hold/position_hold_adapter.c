#include "position_hold_adapter.h"

#include <math.h>
#include <string.h>

static void convert_flow(const OpticalFlowSample *in, Mtf02Sample *out)
{
    memset(out, 0, sizeof(*out));
    out->flow_x = in->flow_x;
    out->flow_y = in->flow_y;
    out->flow_rate_x_rad_s = in->flow_rate_x_rad_s;
    out->flow_rate_y_rad_s = in->flow_rate_y_rad_s;
    out->flow_delta_us = in->flow_delta_us;
    out->flow_delta_ms = in->flow_delta_us / 1000ULL;
    out->distance_mm = in->distance_mm;
    out->flow_quality = in->flow_quality;
    out->range_quality = in->range_quality;
    out->micolink = in->micolink;
    out->tof_status = in->tof_status;
    out->flow_status = in->flow_status;
    out->received_us = in->timestamp_us;
    out->received_ms = in->timestamp_us / 1000ULL;
    out->range_received_us = in->range_timestamp_us;
    out->range_received_ms = in->range_timestamp_us / 1000ULL;
    out->valid = in->flow_valid != 0;
    out->range_valid = in->range_valid != 0;
}

static void convert_flight(const FlightState *in, MspClient *out)
{
    memset(out, 0, sizeof(*out));
    out->attitude_valid = in->attitude_valid != 0;
    out->imu_valid = in->gyro_valid != 0;
    out->last_attitude_ms = in->attitude_timestamp_us / 1000ULL;
    out->last_imu_ms = in->gyro_timestamp_us / 1000ULL;
    out->roll_deg = in->roll_deg;
    out->pitch_deg = in->pitch_deg;
    out->yaw_deg = in->yaw_deg;
    memcpy(out->rates_rad_s, in->gyro_rad_s, sizeof(out->rates_rad_s));
    out->attitude_sample_ms = (double)out->last_attitude_ms;
    out->gyro_sample_ms = in->gyro_timestamp_us * 0.001;
    /* Count and contents have already passed admission; never truncate. */
    const unsigned n = (unsigned)in->gyro_history_count;
    for (unsigned i = 0; i < n; ++i) {
        out->gyro_history[i].time_ms = in->gyro_history[i].timestamp_us * 0.001;
        memcpy(out->gyro_history[i].rates, in->gyro_history[i].gyro_rad_s,
               sizeof(out->gyro_history[i].rates));
    }
    out->gyro_history_count = n;
}

static int source_fresh(uint64_t stamp, uint64_t now, uint64_t max_age)
{
    return stamp != 0 && stamp <= now && now - stamp <= max_age;
}

static int control_flight_admitted(const FlightState *state, uint64_t now)
{
    /* Preserve the core's age/rate bounds, but check source timestamps before
     * reducing to ms. A general packet receipt cannot stand in for a gyro
     * observation. This validates input, not hardware calibration. */
    if (!state->attitude_valid || !state->gyro_valid ||
        !source_fresh(state->attitude_timestamp_us, now, 200000) ||
        !source_fresh(state->gyro_timestamp_us, now, 150000)) return 0;
    for (int i = 0; i < 3; ++i)
        if (!isfinite(state->gyro_rad_s[i]) ||
            fabsf(state->gyro_rad_s[i]) > 30.0f) return 0;
    const size_t n = state->gyro_history_count;
    if (n > FLIGHT_GYRO_HISTORY_MAX || n > MSP_GYRO_HISTORY) return 0;
    for (size_t i = 0; i < n; ++i) {
        const GyroSample *sample = &state->gyro_history[i];
        if (!sample->timestamp_us || sample->timestamp_us > now ||
            sample->timestamp_us > state->gyro_timestamp_us ||
            (i && sample->timestamp_us <= state->gyro_history[i - 1].timestamp_us))
            return 0;
        for (int axis = 0; axis < 3; ++axis)
            if (!isfinite(sample->gyro_rad_s[axis]) ||
                fabsf(sample->gyro_rad_s[axis]) > 30.0f) return 0;
    }
    /* A populated history must include the current gyro observation. This
     * checks structural coherence, not physical sample synchronization. */
    if (n && state->gyro_history[n - 1].timestamp_us != state->gyro_timestamp_us)
        return 0;
    return 1;
}

void position_hold_controller_reset(PositionHoldController *controller)
{
    if (!controller) return;
    memset(controller, 0, sizeof(*controller));
    position_hold_reset(&controller->core);
}

int position_hold_controller_entry_ready(const SensorSnapshot *snapshot,
                                          uint64_t now_us)
{
    if (!snapshot || now_us < 1000 ||
        !control_flight_admitted(&snapshot->flight, now_us) ||
        !snapshot->flow.range_valid || !snapshot->flow.flow_valid ||
        !source_fresh(snapshot->flow.range_timestamp_us, now_us,
                       MTF02_MAX_AGE_MS * 1000ULL) ||
        !source_fresh(snapshot->flow.timestamp_us, now_us,
                       MTF02_MAX_AGE_MS * 1000ULL)) return 0;
    Mtf02Sample flow;
    MspClient flight;
    convert_flow(&snapshot->flow, &flow);
    convert_flight(&snapshot->flight, &flight);
    return position_hold_ready(&flow, now_us / 1000ULL, &flight,
                                MTF02_CONFIGURED_ALIGNMENT, 0.0f);
}

int position_hold_controller_set_horizontal_target(PositionHoldController *controller,
                                                    HorizontalTarget target)
{
    if (!controller || !controller->core.active || controller->core.landing_active ||
        controller->core.range_fault || controller->core.horizontal_latched ||
        controller->core.awaiting_flow_entry || controller->core.flow_bad_since_ms ||
        controller->core.horizontal_config_fault ||
        (controller->core.horizontal_mode != HOLD_HORIZONTAL_POSITION &&
         controller->core.horizontal_mode != HOLD_HORIZONTAL_VELOCITY) ||
        !isfinite(target.north) || !isfinite(target.east)) return -1;
    if (target.mode == HORIZONTAL_TARGET_POSITION) {
        if (fabsf(target.north) > POSITION_HOLD_MAX_POSITION_M ||
            fabsf(target.east) > POSITION_HOLD_MAX_POSITION_M) return -1;
    } else if (target.mode == HORIZONTAL_TARGET_VELOCITY) {
        if (hypotf(target.north, target.east) > POSITION_HOLD_MAX_SPEED_M_S) return -1;
    } else return -1;
    controller->core.horizontal.target = target;
    return 0;
}

int position_hold_controller_set_takeoff_reference(PositionHoldController *controller,
                                                   float takeoff_clearance_m)
{
    if (!controller || controller->core.active || controller->takeoff_reference_set ||
        !isfinite(takeoff_clearance_m) || takeoff_clearance_m < 0.0f ||
        takeoff_clearance_m > 5.8f)
        return -1;
    controller->takeoff_clearance_m = takeoff_clearance_m;
    controller->takeoff_reference_set = 1;
    return 0;
}

int position_hold_controller_set_flow_offset(PositionHoldController *controller,
                                             float offset_forward_m,
                                             float offset_left_m)
{
    if (!controller || controller->core.active || controller->flow_offset_set ||
        !isfinite(offset_forward_m) || !isfinite(offset_left_m) ||
        fabsf(offset_forward_m) > 0.5f || fabsf(offset_left_m) > 0.5f)
        return -1;
    controller->flow_offset_forward_m = offset_forward_m;
    controller->flow_offset_left_m = offset_left_m;
    controller->flow_offset_set = 1;
    return 0;
}

int position_hold_controller_set_yaw_rate(PositionHoldController *controller,
                                          float rate_rad_s, uint8_t valid)
{
    if (!controller) return -1;
    if (!valid) {
        controller->yaw_rate_command_valid = 0;
        return 0;
    }
    if (!isfinite(rate_rad_s) || fabsf(rate_rad_s) > 4.0f ||
        !controller->core.active || controller->core.landing_active)
        return -1;
    controller->yaw_rate_command_rad_s = rate_rad_s;
    controller->yaw_rate_command_valid = 1;
    return 0;
}

int position_hold_controller_set_takeoff_height_target(PositionHoldController *controller,
                                                       float height_above_takeoff_m)
{
    if (!controller || !controller->takeoff_reference_set ||
        !isfinite(height_above_takeoff_m)) return -1;
    return position_hold_controller_set_height_target(controller,
        height_above_takeoff_m + controller->takeoff_clearance_m);
}

int position_hold_controller_retry_landing(PositionHoldController *controller,
    const SensorSnapshot *snapshot, uint64_t now_us, float height_above_takeoff_m)
{
    if (!controller || !controller->takeoff_reference_set ||
        !isfinite(height_above_takeoff_m) ||
        !position_hold_controller_entry_ready(snapshot, now_us)) return -1;
    PositionHold *h = &controller->core;
    const float target = controller->takeoff_clearance_m + height_above_takeoff_m;
    if (!h->active || !h->vertical.ground_locked || h->horizontal_config_fault ||
        h->vertical.mode != VERTICAL_TRACKING || h->vertical.in_jump ||
        h->vertical.candidate_count || !isfinite(target) || target < 0.08f ||
        target > 5.8f || !isfinite(h->position_north_m) ||
        !isfinite(h->position_east_m) ||
        (h->landing_active && (!h->landing_reason ||
         strcmp(h->landing_reason, "height_reference_landing") != 0)) ||
        (h->range_fault && !h->landing_active)) return -1;
    h->landing_active = h->landed = h->range_fault = 0;
    h->landing_touchdown_since_ms = 0;
    h->horizontal_latched = h->awaiting_flow_entry = 0;
    h->flow_bad_since_ms = h->range_bad_since_ms = 0;
    h->height_target_m = target;
    h->horizontal.target = (HorizontalTarget){.mode = HORIZONTAL_TARGET_POSITION,
        .north = h->position_north_m, .east = h->position_east_m};
    h->horizontal_mode = HOLD_HORIZONTAL_POSITION;
    h->mode = HOLD_TRACKING;
    h->reason = h->horizontal_reason = "landing_retry";
    return 0;
}

int position_hold_controller_height_state(const PositionHoldController *controller,
                                          PositionHoldHeightState *state)
{
    if (!controller || !state || !controller->takeoff_reference_set ||
        !controller->core.active || !controller->core.vertical.initialized)
        return -1;
    *state = (PositionHoldHeightState){
        .height_above_takeoff_m = controller->core.height_m - controller->takeoff_clearance_m,
        .target_above_takeoff_m = controller->core.height_target_m - controller->takeoff_clearance_m,
        .ground_above_takeoff_m = controller->core.vertical.ground_m,
        .vertical_speed_m_s = controller->core.vertical_speed_m_s,
        .estimate_mode = controller->core.vertical.mode,
    };
    return 0;
}

int position_hold_controller_set_height_target(PositionHoldController *controller,
                                               float height_m)
{
    if (!controller || !controller->core.active ||
        controller->core.landing_active || controller->core.range_fault ||
        !isfinite(height_m) || height_m < 0.08f || height_m > 5.8f)
        return -1;
    controller->core.height_target_m = height_m;
    return 0;
}

int position_hold_controller_step(PositionHoldController *controller,
                                  const SensorSnapshot *snapshot,
                                  uint64_t now_us,
                                  ControlIntent *intent)
{
    if (!controller || !snapshot || !intent) return -1;
    memset(intent, 0, sizeof(*intent));
    /* One-shot yaw maneuver command: consumed (or dropped) this step. The
     * mission must re-assert it every tick; a dead mission cannot leave a
     * stale spin rate behind. */
    const uint8_t yaw_command_valid = controller->yaw_rate_command_valid;
    const float yaw_command = controller->yaw_rate_command_rad_s;
    controller->yaw_rate_command_valid = 0;
    controller->yaw_rate_last_dps = 0.0f;
    if (!control_flight_admitted(&snapshot->flight, now_us)) {
        controller->core.reason = "flight_source_unusable";
        return -1;
    }

    Mtf02Sample flow;
    MspClient flight;
    convert_flow(&snapshot->flow, &flow);
    convert_flight(&snapshot->flight, &flight);

    float rates[3] = {0.0f, 0.0f, 0.0f};
    int rc = position_hold_step(&controller->core, &flow,
                                now_us / 1000ULL, &flight,
                                MTF02_CONFIGURED_ALIGNMENT, 0.0f,
                                controller->flow_offset_forward_m,
                                controller->flow_offset_left_m,
                                rates);
    if (rc != 0) return rc;

    controller->initialized = controller->core.active;
    intent->timestamp_us = now_us;
    intent->roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE;
    intent->roll_target_rad = controller->core.target_tilt_rad[0];
    intent->pitch_target_rad = controller->core.target_tilt_rad[1];
    intent->yaw_rate_rad_s = rates[2];
    intent->thrust_n = controller->core.altitude.thrust_n;
    intent->thrust_valid = 1;
    /* Do not expose the core's legacy roll/pitch inner-loop rates as commands.
     * The FC owns the ANGLE attitude loop. Yaw remains a rate request. */
    intent->yaw = rates[2];
    if (yaw_command_valid && isfinite(yaw_command) &&
        !controller->core.landing_active) {
        /* Mission-commanded intentional yaw maneuver: replaces the internal
         * heading-hold yaw rate for this tick. Reported (dps) for the safety
         * layer's yaw-axis stability exemption; never applied in landing. */
        intent->yaw_rate_rad_s = yaw_command;
        intent->yaw = yaw_command;
        controller->yaw_rate_last_dps = yaw_command * (180.0f / 3.14159265358979f);
    }
    intent->valid = 1;
    return 0;
}

void position_hold_controller_request_landing(PositionHoldController *controller,
                                              uint64_t now_us,
                                              const char *reason)
{
    if (!controller) return;
    position_hold_request_landing(&controller->core, now_us / 1000ULL, reason);
}

const PositionHold *position_hold_controller_state(
    const PositionHoldController *controller)
{
    return controller ? &controller->core : NULL;
}
