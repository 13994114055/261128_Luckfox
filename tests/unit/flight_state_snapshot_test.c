#include "flight_state.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static uint64_t clock_us(void)
{
    struct timespec ts;
    assert(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL;
}

static void test_accel_receive_timestamp(void)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 10;
    FlightState state = {.attitude_valid = 1, .attitude_timestamp_us = 123};
    uint8_t frame[32];
    const uint8_t payload[] = {0xff, 0xff, 0x01, 0x00, 0x00, 0x80};
    const size_t size = msp_encode(MSP_DIR_FROM_FC, MSP_RAW_IMU,
                                    payload, sizeof(payload), frame, sizeof(frame));
    assert(write(sockets[1], frame, size) == (ssize_t)size);
    const uint64_t entry = clock_us();
    assert(flight_state_read_accel(&client, &state) == 0);
    assert(state.accel_valid && state.accel_timestamp_us >= entry);
    assert(state.accel_timestamp_us <= clock_us());
    assert(state.accel_raw_lsb[0] == -1 && state.accel_raw_lsb[1] == 1 &&
            state.accel_raw_lsb[2] == -32768);
    assert(state.attitude_valid && state.attitude_timestamp_us == 123);
    assert(!state.gyro_valid && !state.gyro_history_count);
    assert(flight_state_read_accel(&client, &state) == -1); /* Timeout. */
    assert(!state.accel_valid && !state.accel_timestamp_us);
    assert(state.attitude_valid && state.attitude_timestamp_us == 123);
    state.accel_valid = 1; state.accel_timestamp_us = 456;
    assert(flight_state_read_accel(NULL, &state) == -1);
    assert(!state.accel_valid && !state.accel_timestamp_us);
    assert(flight_state_read_accel(&client, NULL) == -1);
    close(sockets[0]); close(sockets[1]);
}

static msp_snapshot_t sample(uint32_t fc, uint64_t host, float rate)
{
    msp_snapshot_t s;
    memset(&s, 0, sizeof(s));
    s.valid = 1;
    s.fc_time_us = fc;
    s.received_us = host;
    s.attitude_age_us = 2000;
    s.gyro_age_us = 3000;
    s.gyro_rad_s[0] = rate;
    return s;
}

int main(void)
{
    test_accel_receive_timestamp();
    FlightState state;
    memset(&state, 0, sizeof(state));
    msp_snapshot_t a = sample(100000, 5000000, 0.1f);
    msp_snapshot_t b = sample(110000, 5017000, 0.2f);
    assert(flight_state_from_snapshot(&a, &state) == 0);
    assert(flight_state_from_snapshot(&b, &state) == 0);
    assert(state.gyro_history_count == 2);
    assert(state.gyro_history[1].timestamp_us - state.gyro_history[0].timestamp_us == 10000);
    assert(state.gyro_valid && state.attitude_valid);
    puts("flight snapshot history timing PASS");
    return 0;
}
