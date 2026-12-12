#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "sensor_manager.h"

#include "flight_state.h"
#include "miromsp/msp_tele.h"

#include <string.h>
#include <math.h>
#include <time.h>

static void clear_control_gyro(FlightState *state)
{
    state->gyro_valid = 0;
    state->gyro_timestamp_us = 0;
    state->gyro_fc_time_us = 0;
    state->gyro_history_count = 0;
    memset(state->gyro_rad_s, 0, sizeof(state->gyro_rad_s));
    memset(state->gyro_dps, 0, sizeof(state->gyro_dps));
    memset(state->gyro_history, 0, sizeof(state->gyro_history));
}

int sensor_manager_set_msp_mode(SensorManager *manager, SensorMspMode mode)
{
    if (!manager || (mode != SENSOR_MSP_STANDARD_ATTITUDE &&
                     mode != SENSOR_MSP_COMPANION_SNAPSHOT)) return -1;
    manager->msp_mode = mode;
    manager->diagnostic_gyro_deg_s_per_count = 0;
    manager->arm_feedback_enabled = 0;
    manager->accel_enabled = 0;
    manager->control_gyro = (SensorControlGyroConfig){0};
    memset(&manager->gyro_diagnostic, 0, sizeof(manager->gyro_diagnostic));
    memset(&manager->flight_state, 0, sizeof(manager->flight_state));
    msp_snapshot_client_init(&manager->snapshot_client);
    return 0;
}

int sensor_manager_enable_arm_feedback(SensorManager *manager, uint8_t enabled)
{
    if (!manager || enabled > 1) return -1;
    manager->arm_feedback_enabled = enabled;
    manager->flight_state.arm_status_valid = 0;
    manager->flight_state.arm_status_timestamp_us = 0;
    manager->flight_state.armed = 0;
    return 0;
}

int sensor_manager_enable_accel(SensorManager *manager, uint8_t enabled)
{
    if (!manager || manager->msp_mode != SENSOR_MSP_STANDARD_ATTITUDE ||
        enabled > 1) return -1;
    manager->accel_enabled = enabled;
    manager->flight_state.accel_valid = 0;
    manager->flight_state.accel_timestamp_us = 0;
    return 0;
}

int sensor_manager_configure_control_gyro(SensorManager *manager,
                                          const SensorControlGyroConfig *c)
{
    if (!manager || !c || c->enabled > 1) return -1;
    if (!c->enabled) {
        manager->control_gyro = (SensorControlGyroConfig){0};
        clear_control_gyro(&manager->flight_state);
        return 0;
    }
    if (!manager->started || manager->control_gyro_locked ||
        manager->msp_mode != SENSOR_MSP_STANDARD_ATTITUDE ||
        !isfinite(c->deg_s_per_count) || c->deg_s_per_count <= 0 ||
        !c->max_request_us || c->max_request_us > 150000 ||
        !c->max_gap_us || c->max_gap_us > 150000) return -1;
    unsigned seen = 0;
    int signs = 1, inversions = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const int axis = c->body_axis[i];
        const int absolute = axis < 0 ? -axis : axis;
        if (absolute < 1 || absolute > 3 || (seen & (1u << absolute))) return -1;
        seen |= 1u << absolute;
        if (axis < 0) signs = -signs;
        for (unsigned j = 0; j < i; ++j) {
            const int previous = c->body_axis[j] < 0 ?
                -c->body_axis[j] : c->body_axis[j];
            if (previous > absolute) ++inversions;
        }
    }
    if ((inversions % 2 ? -signs : signs) != 1) return -1;
    manager->control_gyro = *c;
    clear_control_gyro(&manager->flight_state);
    return 0;
}

static void observe_control_gyro(SensorManager *manager, const msp_frame_t *frame,
                                  uint64_t begin, uint64_t end)
{
    const SensorControlGyroConfig *c = &manager->control_gyro;
    FlightState *state = &manager->flight_state;
    float raw[3], body[3];
    if (end - begin > c->max_request_us ||
        msp_tele_parse_gyro_rad_s(frame, c->deg_s_per_count, raw) != 0) return;
    for (unsigned i = 0; i < 3; ++i) {
        const int axis = c->body_axis[i];
        const unsigned index = (unsigned)(axis < 0 ? -axis : axis) - 1;
        body[i] = axis < 0 ? -raw[index] : raw[index];
        if (!isfinite(body[i]) || fabsf(body[i]) > 30.0f) return;
    }
    if (state->gyro_history_count) {
        if (end <= state->gyro_timestamp_us) return;
        if (end - state->gyro_timestamp_us > c->max_gap_us)
            clear_control_gyro(state);
    }
    if (state->gyro_history_count >= FLIGHT_GYRO_HISTORY_MAX) {
        memmove(state->gyro_history, state->gyro_history + 1,
                  (FLIGHT_GYRO_HISTORY_MAX - 1) * sizeof(state->gyro_history[0]));
        state->gyro_history_count = FLIGHT_GYRO_HISTORY_MAX - 1;
    }
    GyroSample *sample = &state->gyro_history[state->gyro_history_count++];
    sample->timestamp_us = end;
    memcpy(sample->gyro_rad_s, body, sizeof(body));
    memcpy(state->gyro_rad_s, body, sizeof(body));
    for (unsigned i = 0; i < 3; ++i)
        state->gyro_dps[i] = body[i] * 57.29577951308232f;
    state->gyro_timestamp_us = end;
    state->gyro_fc_time_us = 0; /* Standard102 has no FC sample timestamp. */
    state->gyro_valid = 1;
}

int sensor_manager_set_micolink_range_calibration(SensorManager *manager,
                                                   int32_t offset_mm,
                                                   int32_t min_raw_mm)
{
    if (!manager || !manager->started || manager->range_calibration_locked ||
        offset_mm < 0 || min_raw_mm < 0 ||
        (min_raw_mm == 0 && offset_mm != 0) ||
        (int64_t)offset_mm + min_raw_mm > 6000) return -1;
    manager->micolink_range_offset_mm = offset_mm;
    manager->micolink_min_raw_range_mm = min_raw_mm;
    return 0;
}

int sensor_manager_set_gyro_diagnostic_scale(SensorManager *manager,
                                             float deg_s_per_count)
{
    if (!manager || manager->msp_mode != SENSOR_MSP_STANDARD_ATTITUDE ||
        !isfinite(deg_s_per_count) || deg_s_per_count < 0) return -1;
    manager->diagnostic_gyro_deg_s_per_count = deg_s_per_count;
    memset(&manager->gyro_diagnostic, 0, sizeof(manager->gyro_diagnostic));
    return 0;
}

int sensor_manager_gyro_diagnostic(const SensorManager *manager,
                                    uint64_t now_us, uint64_t max_age_us,
                                    SensorGyroDiagnostic *out)
{
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!manager || !manager->started || !manager->gyro_diagnostic.valid ||
        now_us < manager->gyro_diagnostic.received_us ||
        now_us - manager->gyro_diagnostic.received_us > max_age_us) return -1;
    *out = manager->gyro_diagnostic;
    return 0;
}

static void copy_mtf(const SensorManager *manager, const Mtf02Sample *in,
                      OpticalFlowSample *out)
{
    memset(out, 0, sizeof(*out));
    out->timestamp_us = in->received_us;
    out->range_timestamp_us = in->range_received_us;
    out->flow_x = in->flow_x;
    out->flow_y = in->flow_y;
    out->flow_rate_x_rad_s = in->flow_rate_x_rad_s;
    out->flow_rate_y_rad_s = in->flow_rate_y_rad_s;
    out->flow_delta_us = in->flow_delta_us;
    out->distance_mm = in->distance_mm;
    out->raw_distance_mm = in->distance_mm;
    out->flow_quality = in->flow_quality;
    out->range_quality = in->range_quality;
    out->micolink = in->micolink;
    out->tof_status = in->tof_status;
    out->flow_status = in->flow_status;
    out->flow_valid = (uint8_t)(in->valid != 0);
    out->range_valid = (uint8_t)(in->range_valid != 0);
    if (in->micolink && manager->micolink_min_raw_range_mm > 0) {
        const int64_t corrected = (int64_t)in->distance_mm +
                                  manager->micolink_range_offset_mm;
        /* Keep raw evidence even on rejection; never overflow/saturate into
         * a plausible height, or manufacture valid data inside the blind zone.
         * The explicit minimum is inclusive: profile 22 rejects both 20/21. */
        if (in->distance_mm < manager->micolink_min_raw_range_mm ||
            corrected <= 0 || corrected > 6000) {
            out->flow_valid = out->range_valid = 0;
            return;
        }
        out->distance_mm = (int32_t)corrected;
        out->range_offset_applied = 1;
    }
}

int sensor_manager_start(SensorManager *manager, const char *mtf_device,
                         float flow_scale, msp_client_t *msp)
{
    if (!manager || !mtf_device || !msp) return -1;
    memset(manager, 0, sizeof(*manager));
    manager->msp = msp;
    msp_snapshot_client_init(&manager->snapshot_client);
    if (mtf_link_start(&manager->mtf_link, mtf_device, flow_scale) != 0)
        return -1;
    manager->started = 1;
    return 0;
}

void sensor_manager_set_camera(SensorManager *manager,
                               sensor_camera_read_fn read,
                               void *context)
{
    if (!manager) return;
    manager->camera_read = read;
    manager->camera_context = context;
}

int sensor_manager_snapshot(SensorManager *manager, SensorSnapshot *snapshot,
                            uint64_t now_us)
{
    if (!manager || !snapshot || !manager->started || !manager->msp) return -1;
    manager->range_calibration_locked = 1;
    manager->control_gyro_locked = 1;
    struct timespec entered, completed;
    const int have_entry_clock =
        clock_gettime(CLOCK_MONOTONIC, &entered) == 0;
    memset(snapshot, 0, sizeof(*snapshot));
    memset(&manager->gyro_diagnostic, 0, sizeof(manager->gyro_diagnostic));
    snapshot->timestamp_us = now_us;

    if (manager->camera_read)
        (void)manager->camera_read(manager->camera_context, &snapshot->camera);

    msp_snapshot_t fc_snapshot;
    if (manager->msp_mode == SENSOR_MSP_STANDARD_ATTITUDE) {
        msp_tele_t telemetry;
        msp_tele_init(&telemetry);
        FlightState *state = &manager->flight_state;
        state->attitude_valid = 0;
        state->gyro_valid = 0;
        state->accel_valid = 0;
        state->accel_timestamp_us = 0;
        if (!manager->control_gyro.enabled) clear_control_gyro(state);
        state->timestamp_us = now_us;
        if (msp_tele_read_attitude(manager->msp, &telemetry) == 0) {
            struct timespec received;
            if (clock_gettime(CLOCK_MONOTONIC, &received) == 0) {
                state->timestamp_us = (uint64_t)received.tv_sec * 1000000ULL +
                                      (uint64_t)received.tv_nsec / 1000ULL;
                state->attitude_timestamp_us = state->timestamp_us;
                state->roll_deg = telemetry.att_roll * 0.1f;
                state->pitch_deg = telemetry.att_pitch * 0.1f;
                state->yaw_deg = telemetry.att_yaw;
                state->attitude_valid = 1;
            }
        }
        if (manager->accel_enabled ||
            manager->diagnostic_gyro_deg_s_per_count > 0 ||
            manager->control_gyro.enabled) {
            msp_frame_t frame;
            struct timespec requested, received;
            if (clock_gettime(CLOCK_MONOTONIC, &requested) == 0 &&
                msp_client_request(manager->msp, MSP_RAW_IMU, NULL, 0,
                                    &frame) == 0 &&
                clock_gettime(CLOCK_MONOTONIC, &received) == 0) {
                const uint64_t begin_us =
                    (uint64_t)requested.tv_sec * 1000000ULL +
                    (uint64_t)requested.tv_nsec / 1000ULL;
                const uint64_t end_us =
                    (uint64_t)received.tv_sec * 1000000ULL +
                    (uint64_t)received.tv_nsec / 1000ULL;
                if (begin_us && end_us >= begin_us) {
                    int16_t accel[3];
                    float gyro[3];
                    if (manager->control_gyro.enabled)
                        observe_control_gyro(manager, &frame, begin_us, end_us);
                    if (manager->accel_enabled &&
                        msp_tele_parse_raw_imu(&frame, accel) == 0) {
                        memcpy(state->accel_raw_lsb, accel, sizeof(accel));
                        state->accel_timestamp_us = end_us;
                        state->accel_valid = 1;
                    }
                    if (manager->diagnostic_gyro_deg_s_per_count > 0 &&
                        msp_tele_parse_gyro_rad_s(&frame,
                            manager->diagnostic_gyro_deg_s_per_count, gyro) == 0) {
                        manager->gyro_diagnostic.request_start_us = begin_us;
                        manager->gyro_diagnostic.received_us = end_us;
                        memcpy(manager->gyro_diagnostic.gyro_rad_s, gyro, sizeof(gyro));
                        manager->gyro_diagnostic.valid = 1;
                    }
                }
            }
        }
        if (!state->gyro_valid) clear_control_gyro(state);
    } else if (msp_snapshot_read(manager->msp, &manager->snapshot_client,
                          now_us, &fc_snapshot) == 0) {
        (void)flight_state_from_snapshot(&fc_snapshot, &manager->flight_state);
        (void)flight_state_read_accel(manager->msp, &manager->flight_state);
    } else {
        /* Ordinary MSP_ATTITUDE remains a useful fallback, but it must leave
         * gyro_valid=0 because it carries no gyro sample or history. */
        FlightState fallback;
        if (flight_state_read(manager->msp, &fallback) == 0) {
            manager->flight_state.timestamp_us = fallback.timestamp_us;
            manager->flight_state.attitude_timestamp_us = fallback.timestamp_us;
            manager->flight_state.roll_deg = fallback.roll_deg;
            manager->flight_state.pitch_deg = fallback.pitch_deg;
            manager->flight_state.yaw_deg = fallback.yaw_deg;
            manager->flight_state.attitude_valid = fallback.attitude_valid;
            manager->flight_state.gyro_valid = 0;
            manager->flight_state.accel_timestamp_us =
                fallback.accel_timestamp_us;
            memcpy(manager->flight_state.accel_raw_lsb,
                   fallback.accel_raw_lsb,
                   sizeof(manager->flight_state.accel_raw_lsb));
            manager->flight_state.accel_valid = fallback.accel_valid;
        } else {
            /* Do not publish the previous valid sample as if it were current.
             * Keeping the old numeric values is useful for diagnostics, but
             * both validity flags must gate every consumer. */
            manager->flight_state.timestamp_us = now_us;
            manager->flight_state.attitude_valid = 0;
            manager->flight_state.gyro_valid = 0;
            manager->flight_state.accel_timestamp_us = 0;
            manager->flight_state.accel_valid = 0;
        }
    }
    /* Independent of attitude/private-snapshot success. Never recycle an old
     * actual-ARM observation after a failed/disabled poll. */
    manager->flight_state.arm_status_valid = 0;
    manager->flight_state.arm_status_timestamp_us = 0;
    manager->flight_state.armed = 0;
    if (manager->arm_feedback_enabled) {
        uint8_t armed;
        struct timespec received;
        if (msp_tele_read_armed(manager->msp, &armed) == 0 &&
            clock_gettime(CLOCK_MONOTONIC, &received) == 0) {
            manager->flight_state.arm_status_timestamp_us =
                (uint64_t)received.tv_sec * 1000000ULL +
                (uint64_t)received.tv_nsec / 1000ULL;
            manager->flight_state.armed = armed;
            manager->flight_state.arm_status_valid = 1;
        }
    }
    /* Polling can block while the MTF thread keeps receiving. Copy its latest
     * data only afterwards, and age it at completion rather than entry.
     * Add measured duration to the caller's time domain to preserve injected
     * clocks used by offline callers. Overflow/clock failure fails closed. */
    if (have_entry_clock &&
        clock_gettime(CLOCK_MONOTONIC, &completed) == 0) {
        const uint64_t entry_us = (uint64_t)entered.tv_sec * 1000000ULL +
                                  (uint64_t)entered.tv_nsec / 1000ULL;
        const uint64_t end_us = (uint64_t)completed.tv_sec * 1000000ULL +
                                (uint64_t)completed.tv_nsec / 1000ULL;
        snapshot->completed_timestamp_us = end_us;
        if (end_us >= entry_us && now_us <= UINT64_MAX - (end_us - entry_us)) {
            const uint64_t effective_now = now_us + (end_us - entry_us);
            Mtf02 copy;
            Mtf02Sample sample;
            mtf_link_read(&manager->mtf_link, &copy);
            if (mtf02_read(&copy, effective_now / 1000ULL,
                            MTF02_MAX_AGE_MS, &sample) == 0)
                copy_mtf(manager, &sample, &snapshot->flow);
        }
    }
    snapshot->flight = manager->flight_state;
    return 0;
}

int sensor_manager_health_observation(const SensorSnapshot *snapshot,
                                      const HealthSourceInput *msp_input,
                                      const HealthObservationPolicy *policy,
                                      uint64_t now_us,
                                      HealthObservation *observation)
{
    HealthObservationInput input = {
        .snapshot = snapshot,
        .msp = msp_input,
    };
    return health_observation_from_snapshot(&input, policy, now_us,
                                            observation);
}

int sensor_manager_reopen_flow_serial(SensorManager *manager)
{
    if (!manager || !manager->started) return -1;
    return mtf_link_reopen_serial(&manager->mtf_link);
}

void sensor_manager_stop(SensorManager *manager)
{
    if (!manager || !manager->started) return;
    mtf_link_stop(&manager->mtf_link);
    manager->started = 0;
}
