#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "sensor_manager.h"

#include "flight_state.h"

#include <string.h>

static void copy_mtf(const Mtf02Sample *in, OpticalFlowSample *out)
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
    out->flow_quality = in->flow_quality;
    out->range_quality = in->range_quality;
    out->flow_valid = (uint8_t)(in->valid != 0);
    out->range_valid = (uint8_t)(in->range_valid != 0);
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
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->timestamp_us = now_us;

    if (manager->camera_read)
        (void)manager->camera_read(manager->camera_context, &snapshot->camera);

    Mtf02 copy;
    Mtf02Sample sample;
    mtf_link_read(&manager->mtf_link, &copy);
    if (mtf02_read(&copy, now_us / 1000ULL, MTF02_MAX_AGE_MS, &sample) == 0)
        copy_mtf(&sample, &snapshot->flow);

    msp_snapshot_t fc_snapshot;
    if (msp_snapshot_read(manager->msp, &manager->snapshot_client,
                          now_us, &fc_snapshot) == 0) {
        (void)flight_state_from_snapshot(&fc_snapshot, &manager->flight_state);
        (void)flight_state_read_accel(manager->msp, &manager->flight_state,
                                       now_us);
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
            manager->flight_state.accel_timestamp_us = now_us;
            manager->flight_state.accel_valid = 0;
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
