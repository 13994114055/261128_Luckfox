#include "sensor_manager.h"

#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

static int camera_read(void *context, CameraFrame *frame)
{
    static const uint8_t pixels[] = {1, 2, 3, 4};
    (void)context;
    memset(frame, 0, sizeof(*frame));
    frame->timestamp_us = 1234567;
    frame->data = pixels;
    frame->bytes = sizeof(pixels);
    frame->width = 2;
    frame->height = 2;
    frame->stride = 2;
    frame->valid = 1;
    return 0;
}

int main(void)
{
    SensorManager manager;
    msp_client_t msp;
    SensorSnapshot snapshot;

    memset(&manager, 0, sizeof(manager));
    memset(&msp, 0, sizeof(msp));
    msp.io.fd = -1; /* force both snapshot and ATTITUDE requests to fail */
    assert(sensor_manager_reopen_flow_serial(NULL) == -1);
    manager.msp = &msp;
    manager.started = 1;
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    sensor_manager_set_camera(&manager, camera_read, NULL);

    /* Seed stale-looking values to prove a failed read cannot publish them. */
    manager.flight_state.roll_deg = 42.0f;
    manager.flight_state.attitude_valid = 1;
    manager.flight_state.gyro_valid = 1;

    assert(sensor_manager_snapshot(&manager, &snapshot, 9000000) == 0);
    assert(snapshot.camera.valid == 1);
    assert(snapshot.camera.data[0] == 1 && snapshot.camera.bytes == 4);
    assert(snapshot.flow.flow_valid == 0 && snapshot.flow.range_valid == 0);
    assert(snapshot.flight.attitude_valid == 0);
    assert(snapshot.flight.gyro_valid == 0);
    assert(snapshot.flight.accel_valid == 0);
    assert(snapshot.flight.accel_timestamp_us == 9000000);
    assert(snapshot.flight.timestamp_us == 9000000);

    const HealthObservationPolicy health_policy = {
        .camera = {.max_age_us = 10000000},
        .flow = {.max_age_us = 1000000},
        .range = {.max_age_us = 1000000},
        .attitude = {.max_age_us = 1000000},
        .gyro = {.max_age_us = 1000000},
        .accel = {.max_age_us = 1000000},
        .msp = {.max_age_us = 1000000},
    };
    HealthSourceInput msp_input = {0};
    HealthObservation health;
    assert(sensor_manager_health_observation(&snapshot, &msp_input,
                                             &health_policy, 9000000,
                                             &health) == 0);
    assert(health.camera.state == HEALTH_SOURCE_FRESH);
    assert(health.flow.state == HEALTH_SOURCE_UNKNOWN);
    assert(health.attitude.state == HEALTH_SOURCE_UNKNOWN);
    assert(health.msp.state == HEALTH_SOURCE_UNKNOWN);

    sensor_manager_stop(&manager);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    puts("sensor manager snapshot ownership and invalidation PASS");
    return 0;
}
