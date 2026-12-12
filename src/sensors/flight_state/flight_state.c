#include "flight_state.h"

#include <math.h>
#include <string.h>
#include <time.h>

static uint64_t now_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

int flight_state_read(msp_client_t *client, FlightState *state)
{
    msp_tele_t telemetry;
    if (!client || !state) return -1;
    memset(state, 0, sizeof(*state));
    msp_tele_init(&telemetry);
    if (msp_tele_read_attitude(client, &telemetry) != 0) return -1;
    state->timestamp_us = now_us();
    if (!state->timestamp_us) return -1;
    state->attitude_timestamp_us = state->timestamp_us;
    state->roll_deg = telemetry.att_roll * 0.1f;
    state->pitch_deg = telemetry.att_pitch * 0.1f;
    state->yaw_deg = telemetry.att_yaw;
    state->attitude_valid = 1;
    (void)flight_state_read_accel(client, state);
    return 0;
}

int flight_state_read_accel(msp_client_t *client, FlightState *state)
{
    msp_tele_t telemetry;
    if (!state) return -1;
    state->accel_valid = 0;
    state->accel_timestamp_us = 0;
    if (!client) return -1;

    msp_tele_init(&telemetry);
    if (msp_tele_read_raw_imu(client, &telemetry) != 0) return -1;
    const uint64_t received_us = now_us();
    if (!received_us) return -1;

    memcpy(state->accel_raw_lsb, telemetry.accel_raw_lsb,
           sizeof(state->accel_raw_lsb));
    state->accel_timestamp_us = received_us;
    state->accel_valid = 1;
    return 0;
}

int flight_state_from_snapshot(const msp_snapshot_t *snapshot,
                               FlightState *state)
{
    if (!snapshot || !state || !snapshot->valid) return -1;

    uint64_t sample_us = snapshot->received_us;
    if (snapshot->gyro_age_us <= snapshot->received_us)
        sample_us = snapshot->received_us - snapshot->gyro_age_us;

    if (state->gyro_valid && state->gyro_history_count > 0) {
        uint32_t previous_fc = state->gyro_fc_time_us;
        uint32_t delta_fc = snapshot->fc_time_us - previous_fc;
        if (delta_fc > 0 && delta_fc < 200000u)
            sample_us = state->gyro_history[state->gyro_history_count - 1].timestamp_us + delta_fc;
        else if ((int32_t)(snapshot->fc_time_us - previous_fc) <= 0)
            state->gyro_history_count = 0;
    }

    state->timestamp_us = snapshot->received_us;
    state->attitude_timestamp_us = snapshot->received_us >= snapshot->attitude_age_us ?
                                   snapshot->received_us - snapshot->attitude_age_us : 0;
    state->gyro_timestamp_us = sample_us;
    state->gyro_fc_time_us = snapshot->fc_time_us;
    state->roll_deg = snapshot->attitude_deg[0];
    state->pitch_deg = snapshot->attitude_deg[1];
    state->yaw_deg = snapshot->attitude_deg[2];
    memcpy(state->gyro_rad_s, snapshot->gyro_rad_s, sizeof(state->gyro_rad_s));
    for (int i = 0; i < 3; ++i)
        state->gyro_dps[i] = state->gyro_rad_s[i] * 57.29577951308232f;
    state->attitude_valid = 1;
    state->gyro_valid = 1;

    if (state->gyro_history_count >= FLIGHT_GYRO_HISTORY_MAX) {
        memmove(state->gyro_history, state->gyro_history + 1,
                sizeof(state->gyro_history) - sizeof(state->gyro_history[0]));
        state->gyro_history_count = FLIGHT_GYRO_HISTORY_MAX - 1;
    }
    GyroSample *sample = &state->gyro_history[state->gyro_history_count++];
    sample->timestamp_us = sample_us;
    memcpy(sample->gyro_rad_s, snapshot->gyro_rad_s,
           sizeof(sample->gyro_rad_s));
    return 0;
}
