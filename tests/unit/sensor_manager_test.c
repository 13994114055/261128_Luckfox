#include "sensor_manager.h"
#include "position_hold_adapter.h"
#include "altitude_controller.h"
#include "miromsp/msp_control_output.h"

#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include <time.h>

static void *arm_feedback_fc(void *context)
{
    const int fd = *(int *)context;
    /* Success/unarmed, success/armed, STATUS failure, mapping failure. */
    for (unsigned round = 0; round < 4; ++round) {
        for (unsigned poll = 0; poll < (round == 3 ? 2u : 3u); ++poll) {
            const uint8_t cmd = poll == 0 ? MSP_ATTITUDE :
                poll == 1 ? MSP_BOXIDS : MSP_STATUS;
            uint8_t request[6];
            size_t used = 0;
            while (used < sizeof(request)) {
                const ssize_t n = read(fd, request + used, sizeof(request) - used);
                assert(n > 0);
                used += (size_t)n;
            }
            const uint8_t expected[] = {'$', 'M', '<', 0, cmd, cmd};
            assert(memcmp(request, expected, sizeof(expected)) == 0);
            if (round == 2 && cmd == MSP_STATUS) continue; /* Real timeout. */
            uint8_t payload[11] = {0};
            uint8_t len = cmd == MSP_ATTITUDE ? 6 : cmd == MSP_BOXIDS ? 3 : 11;
            if (cmd == MSP_BOXIDS) {
                payload[0] = 1; payload[1] = 7; payload[2] = 0;
            }
            if (cmd == MSP_STATUS && round) payload[6] = 4;
            const char dir = (round == 2 && cmd == MSP_STATUS) ||
                (round == 3 && cmd == MSP_BOXIDS) ? MSP_DIR_ERROR : MSP_DIR_FROM_FC;
            uint8_t response[32];
            size_t size = msp_encode(dir, cmd, payload, len, response, sizeof(response));
            assert(write(fd, response, size) == (ssize_t)size);
        }
    }
    return NULL;
}

static uint64_t monotonic_us(void)
{
    struct timespec ts;
    assert(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL;
}

static void test_actual_arm_feedback(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 30;
    SensorManager manager = {.msp = &client, .started = 1};
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    assert(!manager.arm_feedback_enabled);
    assert(sensor_manager_enable_arm_feedback(NULL, 1) == -1);
    assert(sensor_manager_enable_arm_feedback(&manager, 2) == -1);
    assert(sensor_manager_enable_arm_feedback(&manager, 1) == 0);
    pthread_t thread;
    assert(pthread_create(&thread, NULL, arm_feedback_fc, &sockets[1]) == 0);
    SensorSnapshot snapshot;
    for (unsigned round = 0; round < 4; ++round) {
        const uint64_t entry = monotonic_us();
        assert(sensor_manager_snapshot(&manager, &snapshot, entry) == 0);
        assert(snapshot.timestamp_us == entry);
        assert(snapshot.completed_timestamp_us >= entry);
        assert(snapshot.flight.attitude_valid);
        assert(!snapshot.flight.gyro_valid && !snapshot.flight.accel_valid);
        if (round < 2) {
            assert(snapshot.flight.arm_status_valid);
            assert(snapshot.flight.armed == (round == 1));
            assert(snapshot.flight.arm_status_timestamp_us >= entry);
            assert(snapshot.flight.arm_status_timestamp_us <=
                    snapshot.completed_timestamp_us);
        } else {
            assert(!snapshot.flight.arm_status_valid && !snapshot.flight.armed);
            assert(!snapshot.flight.arm_status_timestamp_us);
        }
    }
    assert(pthread_join(thread, NULL) == 0);
    assert(client.stats.tx == 11);
    assert(client.stats.timeout == 1);
    assert(sensor_manager_enable_arm_feedback(&manager, 0) == 0);
    assert(!manager.flight_state.arm_status_valid);
    assert(sensor_manager_enable_arm_feedback(&manager, 1) == 0);
    assert(sensor_manager_set_msp_mode(&manager, SENSOR_MSP_STANDARD_ATTITUDE) == 0);
    assert(!manager.arm_feedback_enabled && !manager.flight_state.arm_status_valid);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    close(sockets[0]); close(sockets[1]);
}

static void *diagnostic_fc(void *context)
{
    const int fd = *(int *)context;
    for (unsigned i = 0; i < 6; ++i) {
        uint8_t request[6];
        size_t used = 0;
        while (used < sizeof(request)) {
            ssize_t n = read(fd, request + used, sizeof(request) - used);
            assert(n > 0);
            used += (size_t)n;
        }
        uint8_t cmd = i % 2 ? MSP_RAW_IMU : MSP_ATTITUDE;
        const uint8_t expected[] = {'$', 'M', '<', 0, cmd, cmd};
        assert(memcmp(request, expected, sizeof(expected)) == 0);
        if (i == 3 || i == 4) continue; /* gyro timeout, then attitude timeout */
        uint8_t payload[18] = {0};
        if (cmd == MSP_ATTITUDE) {
            payload[0] = 10; payload[2] = 20; payload[4] = 30;
        } else {
            payload[7] = 0x40; /* +16384 */
            payload[9] = 0xc0; /* -16384 */
        }
        uint8_t response[32];
        size_t len = msp_encode(MSP_DIR_FROM_FC, cmd, payload,
                                cmd == MSP_ATTITUDE ? 6 : 18,
                                response, sizeof(response));
        assert(write(fd, response, len) == (ssize_t)len);
    }
    return NULL;
}

static void test_gyro_diagnostic_isolation(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 50;
    SensorManager manager = {0};
    manager.msp = &client; manager.started = 1;
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager, NAN) == -1);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager, -1) == -1);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager, INFINITY) == -1);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager,
                                                  2000.0f / 32768) == 0);
    pthread_t thread;
    assert(pthread_create(&thread, NULL, diagnostic_fc, &sockets[1]) == 0);
    SensorSnapshot snapshot;
    SensorGyroDiagnostic diagnostic;
    assert(sensor_manager_snapshot(&manager, &snapshot, 1000000) == 0);
    assert(snapshot.flight.attitude_valid);
    assert(!snapshot.flight.gyro_valid && !snapshot.flight.accel_valid);
    assert(snapshot.flight.gyro_history_count == 0);
    uint64_t received = manager.gyro_diagnostic.received_us;
    assert(received >= snapshot.flight.attitude_timestamp_us);
    assert(sensor_manager_gyro_diagnostic(&manager, received, 200000,
                                           &diagnostic) == 0);
    assert(diagnostic.request_start_us != 0);
    assert(diagnostic.request_start_us >= snapshot.flight.attitude_timestamp_us);
    assert(diagnostic.request_start_us <= diagnostic.received_us);
    assert(fabsf(diagnostic.gyro_rad_s[0] - 17.45329252f) < 1e-5f);
    assert(fabsf(diagnostic.gyro_rad_s[1] + 17.45329252f) < 1e-5f);
    assert(sensor_manager_gyro_diagnostic(&manager, received + 200001,
                                           200000, &diagnostic) == -1);
    assert(!diagnostic.valid && diagnostic.received_us == 0);
    assert(diagnostic.request_start_us == 0);
    assert(sensor_manager_gyro_diagnostic(&manager, received - 1,
                                           200000, &diagnostic) == -1);
    assert(sensor_manager_snapshot(&manager, &snapshot, 2000000) == 0);
    assert(snapshot.flight.attitude_valid && !snapshot.flight.gyro_valid);
    assert(!manager.gyro_diagnostic.valid);
    assert(manager.gyro_diagnostic.request_start_us == 0);
    assert(sensor_manager_snapshot(&manager, &snapshot, 3000000) == 0);
    assert(!snapshot.flight.attitude_valid && !snapshot.flight.gyro_valid);
    assert(manager.gyro_diagnostic.valid); /* independent source success */
    assert(pthread_join(thread, NULL) == 0);
    assert(client.stats.tx == 6 && client.stats.timeout == 2);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 0) == 0);
    assert(!manager.gyro_diagnostic.valid);
    assert(sensor_manager_set_msp_mode(&manager,
                                      SENSOR_MSP_COMPANION_SNAPSHOT) == 0);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 1) == -1);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    close(sockets[0]); close(sockets[1]);
}

static void test_standard_attitude_only(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    const uint8_t payload[] = {0xfb, 0xff, 0xe5, 0xff, 0x1e, 0x01};
    uint8_t response[32];
    size_t length = msp_encode(MSP_DIR_FROM_FC, MSP_ATTITUDE, payload,
                               sizeof(payload), response, sizeof(response));
    assert(write(sockets[1], response, length) == (ssize_t)length);
    msp_client_t client = {0};
    client.io.fd = sockets[0];
    client.timeout_ms = 50;
    SensorManager manager = {0};
    manager.msp = &client;
    manager.started = 1;
    assert(manager.msp_mode == SENSOR_MSP_STANDARD_ATTITUDE);
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    manager.flight_state.gyro_valid = 1;
    manager.flight_state.accel_valid = 1;
    manager.flight_state.gyro_history_count = 1;
    SensorSnapshot snapshot;
    assert(sensor_manager_snapshot(&manager, &snapshot, 1000000) == 0);
    assert(snapshot.flight.attitude_valid);
    assert(fabsf(snapshot.flight.roll_deg + 0.5f) < 1e-6f);
    assert(fabsf(snapshot.flight.pitch_deg + 2.7f) < 1e-6f);
    assert(snapshot.flight.yaw_deg == 286.0f);
    assert(!snapshot.flight.gyro_valid && !snapshot.flight.accel_valid);
    assert(!snapshot.flight.accel_timestamp_us);
    assert(snapshot.flight.gyro_history_count == 0);
    assert(client.stats.tx == 1);
    uint8_t request[32];
    assert(recv(sockets[1], request, sizeof(request), MSG_DONTWAIT) == 6);
    const uint8_t expected[] = {'$', 'M', '<', 0, 108, 108};
    assert(memcmp(request, expected, sizeof(expected)) == 0);
    assert(sensor_manager_snapshot(&manager, &snapshot, 2000000) == 0);
    assert(!snapshot.flight.attitude_valid);
    assert(sensor_manager_set_msp_mode(&manager, (SensorMspMode)99) == -1);
    assert(sensor_manager_set_msp_mode(&manager,
                                      SENSOR_MSP_COMPANION_SNAPSHOT) == 0);
    assert(manager.msp_mode == SENSOR_MSP_COMPANION_SNAPSHOT);
    assert(!manager.flight_state.attitude_valid);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    close(sockets[0]);
    close(sockets[1]);
}

typedef struct {
    int fd;
    uint64_t raw_reply_us[10];
} AccelFc;

static void *accel_fc(void *context)
{
    AccelFc *fc = context;
    for (unsigned round = 0; round < 10; ++round) {
        /* Round 7 has neither opt-in; round 8 also polls actual ARM. */
        const unsigned count = round == 7 ? 1 : round == 8 ? 4 : 2;
        const uint8_t commands[] = {MSP_ATTITUDE, MSP_RAW_IMU,
                                     MSP_BOXIDS, MSP_STATUS};
        for (unsigned poll = 0; poll < count; ++poll) {
            const uint8_t cmd = commands[poll];
            uint8_t request[6];
            size_t used = 0;
            while (used < sizeof(request)) {
                const ssize_t n = read(fc->fd, request + used, sizeof(request) - used);
                assert(n > 0);
                used += (size_t)n;
            }
            const uint8_t expected[] = {'$', 'M', '<', 0, cmd, cmd};
            assert(memcmp(request, expected, sizeof(expected)) == 0);
            if ((round == 3 && cmd == MSP_RAW_IMU) ||
                (round == 4 && cmd == MSP_ATTITUDE)) continue;
            uint8_t payload[18] = {0};
            uint8_t len = 6;
            char direction = MSP_DIR_FROM_FC;
            if (cmd == MSP_RAW_IMU) {
                const int16_t raw[] = {-123, 456, -2048, 16384, -16384, 0};
                for (unsigned i = 0; i < 6; ++i) {
                    payload[2 * i] = (uint16_t)raw[i] & 255;
                    payload[2 * i + 1] = (uint16_t)raw[i] >> 8;
                }
                len = round == 2 ? 5 : round == 6 ? 6 : 18;
                if (round == 9) direction = MSP_DIR_ERROR;
                fc->raw_reply_us[round] = monotonic_us();
            } else if (cmd == MSP_BOXIDS) {
                payload[0] = 1; payload[1] = 0; len = 2;
            } else if (cmd == MSP_STATUS) {
                payload[6] = 2; len = 11;
            }
            uint8_t response[32];
            const size_t size = msp_encode(direction, cmd, payload, len,
                                            response, sizeof(response));
            assert(write(fc->fd, response, size) == (ssize_t)size);
        }
    }
    return NULL;
}

static void test_explicit_acceleration(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 50;
    SensorManager manager = {.msp = &client, .started = 1};
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    assert(!manager.accel_enabled);
    assert(sensor_manager_enable_accel(NULL, 1) == -1);
    assert(sensor_manager_enable_accel(&manager, 2) == -1);
    assert(sensor_manager_enable_accel(&manager, 1) == 0);
    AccelFc fc = {.fd = sockets[1]};
    pthread_t thread;
    assert(pthread_create(&thread, NULL, accel_fc, &fc) == 0);
    uint64_t stamps[10] = {0};
    for (unsigned round = 0; round < 10; ++round) {
        if (round == 1) {
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager,
                                                            2000.0f / 32768) == 0);
        } else if (round == 5 || round == 7) {
            assert(sensor_manager_enable_accel(&manager, 0) == 0);
            assert(!manager.flight_state.accel_valid);
            assert(!manager.flight_state.accel_timestamp_us);
        } else if (round == 6) {
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 0) == 0);
            assert(sensor_manager_enable_accel(&manager, 1) == 0);
        } else if (round == 8) {
            assert(sensor_manager_enable_accel(&manager, 1) == 0);
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 1) == 0);
            assert(sensor_manager_set_msp_mode(&manager,
                                               SENSOR_MSP_STANDARD_ATTITUDE) == 0);
            assert(!manager.accel_enabled && !manager.diagnostic_gyro_deg_s_per_count);
            assert(!manager.flight_state.accel_valid &&
                    !manager.flight_state.accel_timestamp_us);
            assert(sensor_manager_enable_accel(&manager, 1) == 0);
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager,
                                                            2000.0f / 32768) == 0);
            assert(sensor_manager_enable_arm_feedback(&manager, 1) == 0);
        } else if (round == 9) {
            assert(sensor_manager_enable_arm_feedback(&manager, 0) == 0);
        }
        SensorSnapshot snapshot;
        const uint64_t entry = monotonic_us();
        const uint32_t old_tx = client.stats.tx;
        assert(sensor_manager_snapshot(&manager, &snapshot, entry) == 0);
        assert(client.stats.tx - old_tx == (round == 7 ? 1u : round == 8 ? 4u : 2u));
        assert(snapshot.flight.attitude_valid == (round != 4));
        assert(!snapshot.flight.gyro_valid && !snapshot.flight.gyro_history_count);
        const int valid = round == 0 || round == 1 || round == 4 ||
                          round == 6 || round == 8;
        assert(snapshot.flight.accel_valid == valid);
        stamps[round] = snapshot.flight.accel_timestamp_us;
        if (valid) {
            assert(stamps[round] >= entry);
            assert(stamps[round] <= snapshot.completed_timestamp_us);
            assert(snapshot.flight.accel_raw_lsb[0] == -123);
            assert(snapshot.flight.accel_raw_lsb[1] == 456);
            assert(snapshot.flight.accel_raw_lsb[2] == -2048);
            if (snapshot.flight.attitude_valid)
                assert(stamps[round] >= snapshot.flight.attitude_timestamp_us);
        } else {
            assert(!stamps[round]); /* Failed/disabled read never reuses old evidence. */
        }
        const int gyro_diag = round == 1 || round == 4 || round == 5 || round == 8;
        assert(manager.gyro_diagnostic.valid == gyro_diag);
        if (gyro_diag && valid)
            assert(manager.gyro_diagnostic.received_us == stamps[round]);
        if (round == 8) {
            assert(snapshot.flight.arm_status_valid && snapshot.flight.armed);
            assert(snapshot.flight.arm_status_timestamp_us >= stamps[round]);
        }
    }
    assert(pthread_join(thread, NULL) == 0);
    for (unsigned round = 0; round < 10; ++round)
        if (stamps[round]) assert(stamps[round] >= fc.raw_reply_us[round]);
    assert(client.stats.tx == 21 && client.stats.timeout == 2);
    assert(sensor_manager_set_msp_mode(&manager, SENSOR_MSP_COMPANION_SNAPSHOT) == 0);
    assert(!manager.accel_enabled && !manager.flight_state.accel_valid);
    assert(sensor_manager_enable_accel(&manager, 1) == -1);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    close(sockets[0]); close(sockets[1]);
}

/* Synthetic values exercise the ingress contract; none are flight parameters. */
static SensorControlGyroConfig control_gyro_config(void)
{
    return (SensorControlGyroConfig){.enabled = 1, .deg_s_per_count = 0.1f,
        .body_axis = {2, -1, 3}, .max_request_us = 20000, .max_gap_us = 30000};
}

static void test_control_gyro_configuration(void)
{
    SensorManager manager = {.started = 1};
    const SensorControlGyroConfig good = control_gyro_config();
    assert(sensor_manager_configure_control_gyro(NULL, &good) == -1);
    assert(sensor_manager_configure_control_gyro(&manager, NULL) == -1);
    for (unsigned fault = 0; fault < 16; ++fault) {
        SensorControlGyroConfig c = good;
        switch (fault) {
        case 0: c.enabled = 2; break;
        case 1: c.deg_s_per_count = 0; break;
        case 2: c.deg_s_per_count = -1; break;
        case 3: c.deg_s_per_count = NAN; break;
        case 4: c.deg_s_per_count = INFINITY; break;
        case 5: c.max_request_us = 0; break;
        case 6: c.max_request_us = 150001; break;
        case 7: c.max_gap_us = 0; break;
        case 8: c.max_gap_us = 150001; break;
        case 9: c.body_axis[0] = 0; break;
        case 10: c.body_axis[0] = 4; break;
        case 11: c.body_axis[0] = -128; break;
        case 12: c.body_axis[1] = 2; break;
        case 13: c.body_axis[0] = -2; break; /* Left-handed mapping. */
        case 14: manager.started = 0; break;
        case 15: manager.msp_mode = SENSOR_MSP_COMPANION_SNAPSHOT; break;
        }
        assert(sensor_manager_configure_control_gyro(&manager, &c) == -1);
        assert(!manager.control_gyro.enabled);
        manager.started = 1;
        manager.msp_mode = SENSOR_MSP_STANDARD_ATTITUDE;
    }
    assert(sensor_manager_configure_control_gyro(&manager, &good) == 0);
    SensorControlGyroConfig other = good;
    other.body_axis[0] = 1; other.body_axis[1] = 2;
    assert(sensor_manager_configure_control_gyro(&manager, &other) == 0);
    manager.control_gyro_locked = 1;
    assert(sensor_manager_configure_control_gyro(&manager, &good) == -1);
    assert(manager.control_gyro.body_axis[0] == 1);
    const SensorControlGyroConfig off = {0};
    assert(sensor_manager_configure_control_gyro(&manager, &off) == 0);
    assert(sensor_manager_configure_control_gyro(&manager, &good) == -1);
}

static void *control_gyro_fc(void *context)
{
    const int fd = *(int *)context;
    for (unsigned round = 0; round < 55; ++round) {
        for (unsigned poll = 0; poll < (round >= 53 ? 1u : 2u); ++poll) {
            const uint8_t cmd = poll == 0 ? MSP_ATTITUDE : MSP_RAW_IMU;
            uint8_t request[6];
            size_t used = 0;
            while (used < sizeof(request)) {
                const ssize_t n = read(fd, request + used, sizeof(request) - used);
                assert(n > 0);
                used += (size_t)n;
            }
            const uint8_t expected[] = {'$', 'M', '<', 0, cmd, cmd};
            assert(memcmp(request, expected, sizeof(expected)) == 0);
            if ((round == 11 && cmd == MSP_RAW_IMU) ||
                (round == 12 && cmd == MSP_ATTITUDE)) continue;
            uint8_t payload[18] = {0}, response[32];
            uint8_t length = 6;
            char direction = MSP_DIR_FROM_FC;
            if (cmd == MSP_RAW_IMU) {
                const int16_t raw[] = {0, 0, 2048, 100, -200,
                                        round == 10 ? 32767 : 300};
                for (unsigned i = 0; i < 6; ++i) {
                    payload[2 * i] = (uint16_t)raw[i] & 255;
                    payload[2 * i + 1] = (uint16_t)raw[i] >> 8;
                }
                length = round == 8 ? 6 : 18;
                if (round == 13) direction = MSP_DIR_ERROR;
                if (round == 9) {
                    const struct timespec delay = {.tv_nsec = 40000000};
                    assert(nanosleep(&delay, NULL) == 0);
                }
            }
            const size_t size = msp_encode(direction, cmd, payload, length,
                                            response, sizeof(response));
            if (round == 14 && cmd == MSP_RAW_IMU) response[size - 1] ^= 0xff;
            assert(write(fd, response, size) == (ssize_t)size);
        }
    }
    return NULL;
}

static void assert_gyro_flow_ingress(SensorSnapshot s, int ready)
{
    /* Synthetic pure-rotation flow, paired with REAL decoded host-time history.
     * Tests the software37ms window, not actual device timing/calibration. */
    const uint64_t now = s.completed_timestamp_us;
    const uint64_t stamp = s.flight.gyro_timestamp_us;
    s.flow = (OpticalFlowSample){.timestamp_us = stamp,
        .range_timestamp_us = stamp, .flow_delta_us = 20000,
        .distance_mm = 1000, .flow_quality = 120, .range_quality = 255,
        .flow_valid = 1, .range_valid = 1,
        .flow_rate_x_rad_s = -0.34906585f, .flow_rate_y_rad_s = 0.17453293f};
    assert(position_hold_controller_entry_ready(&s, now) == ready);
    PositionHoldController controller;
    ControlIntent control;
    position_hold_controller_reset(&controller);
    if (ready) {
        assert(position_hold_controller_step(&controller, &s, now, &control) == 0);
        assert(control.valid && control.thrust_valid);
        assert(fabsf(controller.core.velocity_north_m_s) < 1e-5f);
        assert(fabsf(controller.core.velocity_east_m_s) < 1e-5f);
    } else {
        /* The standalone core can legitimately run Z with LEVEL fallback;
         * missing history must deny XY, not disable independent altitude. */
        assert(position_hold_controller_step(&controller, &s, now, &control) == 0);
        assert(controller.core.horizontal_mode == HOLD_HORIZONTAL_LEVEL);
        assert(controller.core.horizontal_latched);
        assert(control.roll_target_rad == 0 && control.pitch_target_rad == 0);
    }
    /* Honest receive stamps are later than call entry: direct entry-clock
     * consumers must still reject them. Runtime now selects completion instead. */
    assert(!position_hold_controller_entry_ready(&s, s.timestamp_us));
}

static void test_control_gyro_ingress(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 80;
    SensorManager manager = {.msp = &client, .started = 1};
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    const SensorControlGyroConfig config = control_gyro_config(), off = {0};
    assert(sensor_manager_configure_control_gyro(&manager, &config) == 0);
    assert(sensor_manager_enable_accel(&manager, 1) == 0);
    assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 0.01f) == 0);
    pthread_t thread;
    assert(pthread_create(&thread, NULL, control_gyro_fc, &sockets[1]) == 0);
    uint64_t previous = 0;
    unsigned full_history = 0;
    for (unsigned round = 0; round < 55; ++round) {
        if (round == 1) {
            assert(sensor_manager_enable_accel(&manager, 0) == 0);
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 0) == 0);
        } else if (round == 2) {
            assert(sensor_manager_enable_accel(&manager, 1) == 0);
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 0.01f) == 0);
        }
        if (round == 16) {
            const struct timespec gap = {.tv_nsec = 40000000};
            assert(nanosleep(&gap, NULL) == 0);
        }
        if (round == 50) {
            assert(sensor_manager_configure_control_gyro(&manager, &off) == 0);
            assert(!manager.flight_state.gyro_valid && !manager.flight_state.gyro_history_count);
            assert(!manager.flight_state.gyro_timestamp_us);
            assert(sensor_manager_configure_control_gyro(&manager, &config) == -1);
        } else if (round == 51) {
            assert(sensor_manager_set_gyro_diagnostic_scale(&manager, 0) == 0);
        } else if (round == 53) {
            assert(sensor_manager_enable_accel(&manager, 0) == 0);
        } else if (round == 54) {
            assert(sensor_manager_set_msp_mode(&manager, SENSOR_MSP_STANDARD_ATTITUDE) == 0);
            assert(!manager.control_gyro.enabled && manager.control_gyro_locked);
            assert(sensor_manager_configure_control_gyro(&manager, &config) == -1);
        }
        SensorSnapshot s;
        const uint64_t entry = monotonic_us();
        const uint32_t old_tx = client.stats.tx;
        assert(sensor_manager_snapshot(&manager, &s, entry) == 0);
        assert(client.stats.tx - old_tx == (round >= 53 ? 1u : 2u));
        assert(s.flight.attitude_valid == (round != 12));
        const int valid = round < 50 && !(round >= 8 && round <= 11) &&
                          round != 13 && round != 14;
        assert(s.flight.gyro_valid == valid);
        const int accel = round < 53 && round != 1 && round != 11 &&
                          round != 13 && round != 14;
        assert(s.flight.accel_valid == accel);
        const int diagnostic = round < 51 && round != 1 && round != 8 && round != 11 &&
                               round != 13 && round != 14;
        assert(manager.gyro_diagnostic.valid == diagnostic);
        if (valid) {
            assert(s.flight.gyro_timestamp_us >= entry &&
                    s.flight.gyro_timestamp_us <= s.completed_timestamp_us);
            assert(s.flight.gyro_timestamp_us > previous);
            previous = s.flight.gyro_timestamp_us;
            assert(!s.flight.gyro_fc_time_us);
            assert(fabsf(s.flight.gyro_rad_s[0] + 0.34906585f) < 1e-6f);
            assert(fabsf(s.flight.gyro_rad_s[1] + 0.17453293f) < 1e-6f);
            assert(fabsf(s.flight.gyro_rad_s[2] - 0.52359878f) < 1e-6f);
            assert(fabsf(s.flight.gyro_dps[0] + 20) < 1e-5f);
            assert(s.flight.gyro_history_count > 0 &&
                    s.flight.gyro_history_count <= FLIGHT_GYRO_HISTORY_MAX);
            if (round == 0 || round == 12 || round == 15 || round == 16) {
                assert(s.flight.gyro_history_count == 1);
                if (s.flight.attitude_valid) assert_gyro_flow_ingress(s, 0);
            }
            for (size_t i = 1; i < s.flight.gyro_history_count; ++i)
                assert(s.flight.gyro_history[i].timestamp_us >
                        s.flight.gyro_history[i - 1].timestamp_us);
            assert(s.flight.gyro_history[s.flight.gyro_history_count - 1].timestamp_us ==
                    s.flight.gyro_timestamp_us);
            if (s.flight.gyro_history_count == FLIGHT_GYRO_HISTORY_MAX) ++full_history;
            if (round == 7 || round == 49) assert_gyro_flow_ingress(s, 1);
            if (diagnostic) {
                assert(s.flight.gyro_timestamp_us == manager.gyro_diagnostic.received_us);
                /* Diagnostic scale/mapping remain independent. */
                assert(fabsf(manager.gyro_diagnostic.gyro_rad_s[0] - 0.01745329f) < 1e-6f);
            }
        } else {
            assert(!s.flight.gyro_timestamp_us && !s.flight.gyro_history_count);
        }
        if (round < 50) {
            const struct timespec spacing = {.tv_nsec = 10000000};
            assert(nanosleep(&spacing, NULL) == 0);
        }
    }
    assert(pthread_join(thread, NULL) == 0);
    assert(full_history >= 2);
    assert(client.stats.tx == 108 && client.stats.timeout == 3 && client.stats.bad_frame == 1);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    close(sockets[0]); close(sockets[1]);
}

static const uint8_t wire_micolink[] = {
    0xef,0x0f,0x00,0x51,0xa2,0x14,
    0x54,0xca,0x00,0x00,0x88,0x00,0x00,0x00,
    0xff,0x64,0x01,0xff,0xf6,0xff,0x28,0x00,
    0x9c,0x01,0xff,0xff,0xc6
};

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

static void feed_micolink_frame(Mtf02 *sensor, const uint8_t *frame,
                                uint64_t first_us, uint64_t second_us)
{
    for (unsigned i = 0; i < sizeof(wire_micolink); ++i)
        (void)mtf02_feed_us(sensor, frame[i], first_us);
    for (unsigned i = 0; i < sizeof(wire_micolink); ++i)
        (void)mtf02_feed_us(sensor, frame[i], second_us);
}

static void refresh_micolink_checksum(uint8_t frame[sizeof(wire_micolink)])
{
    uint8_t sum = 0;
    for (unsigned i = 0; i + 1 < sizeof(wire_micolink); ++i)
        sum = (uint8_t)(sum + frame[i]);
    frame[sizeof(wire_micolink) - 1] = sum;
}

static void set_micolink_flow(uint8_t frame[sizeof(wire_micolink)],
                              int16_t flow_x, int16_t flow_y)
{
    const uint16_t x = (uint16_t)flow_x;
    const uint16_t y = (uint16_t)flow_y;
    frame[18] = (uint8_t)x;
    frame[19] = (uint8_t)(x >> 8);
    frame[20] = (uint8_t)y;
    frame[21] = (uint8_t)(y >> 8);
    refresh_micolink_checksum(frame);
}

static void set_micolink_distance(uint8_t frame[sizeof(wire_micolink)],
                                  uint32_t distance_mm)
{
    for (unsigned i = 0; i < 4; ++i)
        frame[10 + i] = (uint8_t)(distance_mm >> (8 * i));
    refresh_micolink_checksum(frame);
}

static void *flow_during_msp(void *context)
{
    SensorManager *manager = context;
    const struct timespec pause = {.tv_nsec = 80000000L};
    nanosleep(&pause, NULL);
    pthread_mutex_lock(&manager->mtf_link.mutex);
    feed_micolink_frame(&manager->mtf_link.sensor, wire_micolink,
                        9060000, 9080000);
    pthread_mutex_unlock(&manager->mtf_link.mutex);
    return NULL;
}

static void test_flow_expires_during_msp(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 150;
    SensorManager manager = {0};
    manager.msp = &client; manager.started = 1;
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    feed_micolink_frame(&manager.mtf_link.sensor, wire_micolink,
                        8980000, 9000000);
    SensorSnapshot snapshot;
    /* Flow is fresh at entry, but no new frame arrives during the 150ms
     * attitude timeout. Return must not retain entry-time validity. */
    assert(sensor_manager_snapshot(&manager, &snapshot, 9000000) == 0);
    assert(client.stats.timeout == 1);
    assert(!snapshot.flow.flow_valid && !snapshot.flow.range_valid);
    assert(!snapshot.flight.attitude_valid && !snapshot.flight.gyro_valid);
    /* A frame received by the MTF thread during the next blocking poll must
     * be included, not hidden behind a pre-poll copy. */
    pthread_t thread;
    assert(pthread_create(&thread, NULL, flow_during_msp, &manager) == 0);
    assert(sensor_manager_snapshot(&manager, &snapshot, 9000000) == 0);
    assert(pthread_join(thread, NULL) == 0);
    assert(snapshot.flow.flow_valid && snapshot.flow.range_valid);
    assert(snapshot.flow.timestamp_us == 9080000);
    assert(snapshot.flow.range_timestamp_us == 9080000);
    assert(!snapshot.flight.gyro_valid);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    close(sockets[0]); close(sockets[1]);
}

static void test_explicit_micolink_range_calibration(void)
{
    msp_client_t client = {0};
    client.io.fd = -1; /* No hardware: isolate the real MTF snapshot path. */
    SensorManager manager = {.msp = &client, .started = 1};
    assert(pthread_mutex_init(&manager.mtf_link.mutex, NULL) == 0);
    assert(SENSOR_MICOLINK_RANGE_OFFSET_MM == 60);
    assert(SENSOR_MICOLINK_MIN_RAW_RANGE_MM == 22);
    assert(sensor_manager_set_micolink_range_calibration(NULL, 60, 22) == -1);
    SensorManager inactive = {0};
    assert(sensor_manager_set_micolink_range_calibration(&inactive, 60, 22) == -1);
    assert(sensor_manager_set_micolink_range_calibration(&manager, -1, 22) == -1);
    assert(sensor_manager_set_micolink_range_calibration(&manager, 60, 0) == -1);
    assert(sensor_manager_set_micolink_range_calibration(&manager, INT32_MAX, 22) == -1);
    assert(!manager.micolink_min_raw_range_mm);
    assert(sensor_manager_set_micolink_range_calibration(&manager,
        SENSOR_MICOLINK_RANGE_OFFSET_MM, SENSOR_MICOLINK_MIN_RAW_RANGE_MM) == 0);
    assert(manager.micolink_min_raw_range_mm == 22);

    /* Fresh, good-quality 20mm can persist; it must never become 80mm.
     * Include re-entry below the floor after valid observations as on descent. */
    const uint32_t distances[] = {19, 20, 20, 20, 21, 22, 23, 40, 22, 21, 20,
                                  5941, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(distances) / sizeof(distances[0]); ++i) {
        uint8_t frame[sizeof(wire_micolink)];
        memcpy(frame, wire_micolink, sizeof(frame));
        set_micolink_distance(frame, distances[i]);
        const uint64_t now = 9000000 + i * 40000ULL;
        feed_micolink_frame(&manager.mtf_link.sensor, frame, now - 20000, now);
        SensorSnapshot snapshot;
        assert(sensor_manager_snapshot(&manager, &snapshot, now) == 0);
        const int32_t raw = distances[i] > INT32_MAX ? INT32_MAX : (int32_t)distances[i];
        assert(snapshot.flow.raw_distance_mm == raw);
        assert(manager.mtf_link.sensor.sample.distance_mm == raw); /* Parser untouched. */
        assert(snapshot.flow.range_timestamp_us == now);
        assert(snapshot.flow.flow_x == -10 && snapshot.flow.flow_y == 40);
        /* Synthetic level FC observations, not a physical timing/gyro check. */
        snapshot.flight.attitude_valid = snapshot.flight.gyro_valid = 1;
        snapshot.flight.attitude_timestamp_us = snapshot.flight.gyro_timestamp_us = now;
        snapshot.flight.accel_valid = 1;
        snapshot.flight.accel_timestamp_us = now;
        snapshot.flight.accel_raw_lsb[2] = 2048; /* Synthetic, not a verified scale. */
        if (raw < 22 || raw > 5940) {
            assert(!snapshot.flow.range_valid && !snapshot.flow.flow_valid);
            assert(!snapshot.flow.range_offset_applied);
            assert(!position_hold_controller_entry_ready(&snapshot, now));
            AltitudeController blind;
            altitude_controller_reset(&blind);
            assert(altitude_controller_set_takeoff_reference(&blind, 0.010f) == 0);
            AltitudeControlOutput z;
            assert(altitude_controller_step(&blind, &snapshot, now, &z) == -1);
            assert(!blind.active && !z.valid);
            continue;
        }
        assert(snapshot.flow.range_valid && snapshot.flow.flow_valid);
        assert(snapshot.flow.range_offset_applied);
        assert(snapshot.flow.distance_mm == raw + 60);
        assert(position_hold_controller_entry_ready(&snapshot, now));
        PositionHoldController hold;
        position_hold_controller_reset(&hold);
        assert(position_hold_controller_set_takeoff_reference(&hold, 0.010f) == 0);
        ControlIntent intent;
        assert(position_hold_controller_step(&hold, &snapshot, now, &intent) == 0);
        PositionHoldHeightState height;
        assert(position_hold_controller_height_state(&hold, &height) == 0);
        const float clearance = (raw + 60) * 0.001f;
        assert(fabsf(height.height_above_takeoff_m - (clearance - 0.010f)) < 1e-6f);
        assert(hold.takeoff_clearance_m == 0.010f && height.ground_above_takeoff_m == 0);
        assert(fabsf(hold.core.velocity_north_m_s - 0.4f * clearance) < 1e-6f);
        assert(fabsf(hold.core.velocity_east_m_s - 0.1f * clearance) < 1e-6f);
        /* Independent Z consumes the SAME corrected clearance, without XY. */
        AltitudeController altitude;
        altitude_controller_reset(&altitude);
        assert(altitude_controller_set_takeoff_reference(&altitude, 0.010f) == 0);
        AltitudeControlOutput z;
        assert(altitude_controller_step(&altitude, &snapshot, now, &z) == 0);
        assert(fabsf(altitude.vertical.altitude_m - clearance) < 1e-6f);
        /* Correction does not get applied again when copying the same packet. */
        assert(sensor_manager_snapshot(&manager, &snapshot, now) == 0);
        assert(snapshot.flow.distance_mm == raw + 60 && snapshot.flow.raw_distance_mm == raw);
    }
    assert(sensor_manager_set_micolink_range_calibration(&manager, 0, 0) == -1);
    assert(manager.micolink_range_offset_mm == 60);

    uint8_t poor[sizeof(wire_micolink)];
    memcpy(poor, wire_micolink, sizeof(poor));
    set_micolink_distance(poor, 22);
    poor[14] = 0; /* ToF quality zero: offset cannot validate the sample. */
    refresh_micolink_checksum(poor);
    feed_micolink_frame(&manager.mtf_link.sensor, poor, 9960000, 9980000);
    SensorSnapshot snapshot;
    assert(sensor_manager_snapshot(&manager, &snapshot, 9980000) == 0);
    assert(!snapshot.flow.range_valid && !snapshot.flow.flow_valid);

    /* Never make stale samples valid or apply a Micolink offset to MSP data. */
    assert(sensor_manager_snapshot(&manager, &snapshot, 10100000) == 0);
    assert(!snapshot.flow.range_valid && !snapshot.flow.flow_valid);
    manager.mtf_link.sensor.sample.micolink = 0;
    manager.mtf_link.sensor.flow_scale = 1.0f; /* Synthetic MSP counts/degree. */
    manager.mtf_link.sensor.sample.distance_mm = 100;
    manager.mtf_link.sensor.sample.flow_delta_ms = 20;
    manager.mtf_link.sensor.last_range_received_ms = 10000;
    manager.mtf_link.sensor.last_range_received_us = 10000000;
    manager.mtf_link.sensor.last_flow_received_ms = 10000;
    manager.mtf_link.sensor.last_flow_received_us = 10000000;
    assert(sensor_manager_snapshot(&manager, &snapshot, 10000000) == 0);
    assert(snapshot.flow.distance_mm == 100 && snapshot.flow.raw_distance_mm == 100);
    assert(!snapshot.flow.range_offset_applied);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
}

int main(void)
{
    test_explicit_micolink_range_calibration();
    test_actual_arm_feedback();
    test_flow_expires_during_msp();
    test_gyro_diagnostic_isolation();
    test_standard_attitude_only();
    test_explicit_acceleration();
    test_control_gyro_configuration();
    test_control_gyro_ingress();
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
    assert(snapshot.flight.accel_timestamp_us == 0);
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

    /* A captured Micolink frame survives parsing and SensorManager snapshot
     * publication with raw axes and the documented cm/s@1m conversion. */
    feed_micolink_frame(&manager.mtf_link.sensor, wire_micolink,
                        8980000, 9000000);
    assert(sensor_manager_snapshot(&manager, &snapshot, 9000000) == 0);
    assert(snapshot.flow.flow_valid == 1 && snapshot.flow.range_valid == 1);
    assert(snapshot.flow.timestamp_us == 9000000);
    assert(snapshot.flow.range_timestamp_us == 9000000);
    assert(snapshot.flow.distance_mm == 136);
    assert(snapshot.flow.raw_distance_mm == 136 && !snapshot.flow.range_offset_applied);
    assert(snapshot.flow.flow_x == -10 && snapshot.flow.flow_y == 40);
    assert(snapshot.flow.flow_delta_us == 20000);
    assert(snapshot.flow.flow_quality == 156 && snapshot.flow.range_quality == 255);
    assert(snapshot.flow.micolink == 1);
    assert(snapshot.flow.tof_status == 1 && snapshot.flow.flow_status == 1);
    assert(fabsf(snapshot.flow.flow_rate_x_rad_s + 0.1f) < 1e-6f);
    assert(fabsf(snapshot.flow.flow_rate_y_rad_s - 0.4f) < 1e-6f);

    /* Continue through the real adapter/core boundary. The synthetic flight
     * state is level with zero gyro so the captured flow alone determines the
     * initial horizontal velocity. */
    snapshot.flight.attitude_valid = 1;
    snapshot.flight.gyro_valid = 1;
    snapshot.flight.attitude_timestamp_us = 9000000;
    snapshot.flight.gyro_timestamp_us = 9000000;
    snapshot.flight.roll_deg = 0.0f;
    snapshot.flight.pitch_deg = 0.0f;
    snapshot.flight.yaw_deg = 0.0f;
    PositionHoldController controller;
    ControlIntent intent;
    position_hold_controller_reset(&controller);
    int step_rc = position_hold_controller_step(&controller, &snapshot,
                                                9000000, &intent);
    if (step_rc != 0)
        fprintf(stderr, "position-hold step rejected: reason=%s flow=%u/%u "
                        "range=%d at=%llu/%llu attitude=%u gyro=%u "
                        "fc_times=%llu/%llu angle=%.2f/%.2f/%.2f\n",
                controller.core.reason, snapshot.flow.flow_valid,
                snapshot.flow.range_valid, snapshot.flow.distance_mm,
                (unsigned long long)snapshot.flow.timestamp_us,
                (unsigned long long)snapshot.flow.range_timestamp_us,
                snapshot.flight.attitude_valid, snapshot.flight.gyro_valid,
                (unsigned long long)snapshot.flight.attitude_timestamp_us,
                (unsigned long long)snapshot.flight.gyro_timestamp_us,
                snapshot.flight.roll_deg, snapshot.flight.pitch_deg,
                snapshot.flight.yaw_deg);
    assert(step_rc == 0);
    assert(intent.valid && intent.thrust_valid);
    const PositionHold *hold = position_hold_controller_state(&controller);
    assert(hold && hold->active &&
           hold->horizontal_mode == HOLD_HORIZONTAL_POSITION);
    assert(fabsf(hold->velocity_north_m_s - 0.0544f) < 1e-5f);
    assert(fabsf(hold->velocity_east_m_s - 0.0136f) < 1e-5f);
    assert(hold->target_tilt_rad[0] < 0.0f);
    assert(hold->target_tilt_rad[1] < 0.0f);
    assert(intent.roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE);
    assert(intent.roll_target_rad < 0.0f);
    assert(intent.pitch_target_rad < 0.0f);

    const MspControlOutputConfig output_config = {
        .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .angle_limit_rad = {0.5f, 0.5f}, /* Mock calibration, not FC settings. */
        .rc_min_us = 1000,
        .rc_mid_us = 1500,
        .rc_max_us = 2000,
        .rate_limit_rad_s = {2.0f, 2.0f, 4.0f},
        .include_throttle = 1,
        .thrust_min_n = 0.0f,
        .thrust_max_n = 10.0f,
        .throttle_min_us = 1000,
        .throttle_max_us = 2000,
    };
    MspRcCommand command;
    assert(msp_control_output_encode(&intent, &output_config, &command) == 0);
    assert(command.channel_count == 4 && command.override_mask == 0x0F);
    assert(command.channels[0] < output_config.rc_mid_us);
    assert(command.channels[1] < output_config.rc_mid_us);
    assert(command.channels[3] == output_config.rc_mid_us);

    /* Reverse both flow axes, retain the captured range/quality fields, and
     * regenerate the Micolink additive checksum for the opposite quadrant. */
    uint8_t reverse_frame[sizeof(wire_micolink)];
    memcpy(reverse_frame, wire_micolink, sizeof(reverse_frame));
    set_micolink_flow(reverse_frame, 10, -40);
    feed_micolink_frame(&manager.mtf_link.sensor, reverse_frame,
                        9020000, 9040000);
    assert(sensor_manager_snapshot(&manager, &snapshot, 9040000) == 0);
    assert(snapshot.flow.flow_valid && snapshot.flow.range_valid);
    assert(snapshot.flow.flow_x == 10 && snapshot.flow.flow_y == -40);
    snapshot.flight.attitude_valid = 1;
    snapshot.flight.gyro_valid = 1;
    snapshot.flight.attitude_timestamp_us = 9040000;
    snapshot.flight.gyro_timestamp_us = 9040000;
    snapshot.flight.roll_deg = 0.0f;
    snapshot.flight.pitch_deg = 0.0f;
    snapshot.flight.yaw_deg = 0.0f;
    PositionHoldController reverse_controller;
    ControlIntent reverse_intent;
    position_hold_controller_reset(&reverse_controller);
    assert(position_hold_controller_step(&reverse_controller, &snapshot,
                                         9040000, &reverse_intent) == 0);
    const PositionHold *reverse_hold =
        position_hold_controller_state(&reverse_controller);
    assert(reverse_hold && reverse_hold->active &&
           reverse_hold->horizontal_mode == HOLD_HORIZONTAL_POSITION);
    assert(fabsf(reverse_hold->velocity_north_m_s + 0.0544f) < 1e-5f);
    assert(fabsf(reverse_hold->velocity_east_m_s + 0.0136f) < 1e-5f);
    assert(reverse_hold->target_tilt_rad[0] > 0.0f);
    assert(reverse_hold->target_tilt_rad[1] > 0.0f);
    assert(reverse_intent.roll_target_rad > 0.0f);
    assert(reverse_intent.pitch_target_rad > 0.0f);
    assert(msp_control_output_encode(&reverse_intent, &output_config,
                                     &command) == 0);
    assert(command.channels[0] > output_config.rc_mid_us);
    assert(command.channels[1] > output_config.rc_mid_us);
    assert(command.channels[3] == output_config.rc_mid_us);

    /* Preserve the captured raw flow fields while changing only range. The
     * parsed-sample-to-position-hold velocity should scale linearly with the
     * Micolink cm/s@1m convention. */
    const uint32_t test_ranges_mm[] = {500, 1500};
    const float expected_north_m_s[] = {0.2f, 0.6f};
    const float expected_east_m_s[] = {0.05f, 0.15f};
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t range_frame[sizeof(wire_micolink)];
        memcpy(range_frame, wire_micolink, sizeof(range_frame));
        set_micolink_distance(range_frame, test_ranges_mm[i]);
        const uint64_t first_us = 9060000 + (uint64_t)i * 40000;
        const uint64_t second_us = first_us + 20000;
        feed_micolink_frame(&manager.mtf_link.sensor, range_frame,
                            first_us, second_us);
        assert(sensor_manager_snapshot(&manager, &snapshot, second_us) == 0);
        assert(snapshot.flow.distance_mm == (int32_t)test_ranges_mm[i]);
        assert(snapshot.flow.flow_x == -10 && snapshot.flow.flow_y == 40);

        snapshot.flight.attitude_valid = 1;
        snapshot.flight.gyro_valid = 1;
        snapshot.flight.attitude_timestamp_us = second_us;
        snapshot.flight.gyro_timestamp_us = second_us;
        snapshot.flight.roll_deg = 0.0f;
        snapshot.flight.pitch_deg = 0.0f;
        snapshot.flight.yaw_deg = 0.0f;
        PositionHoldController range_controller;
        ControlIntent range_intent;
        position_hold_controller_reset(&range_controller);
        assert(position_hold_controller_step(&range_controller, &snapshot,
                                             second_us, &range_intent) == 0);
        const PositionHold *range_hold =
            position_hold_controller_state(&range_controller);
        assert(range_hold && range_hold->active &&
               range_hold->horizontal_mode == HOLD_HORIZONTAL_POSITION);
        assert(fabsf(range_hold->velocity_north_m_s -
                     expected_north_m_s[i]) < 1e-5f);
        assert(fabsf(range_hold->velocity_east_m_s -
                     expected_east_m_s[i]) < 1e-5f);
    }

    sensor_manager_stop(&manager);
    pthread_mutex_destroy(&manager.mtf_link.mutex);
    puts("sensor manager snapshot ownership and invalidation PASS");
    return 0;
}
