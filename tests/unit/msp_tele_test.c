#include "miromsp/msp_tele.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>

static uint64_t clock_us(void)
{
    struct timespec ts;
    assert(clock_gettime(CLOCK_MONOTONIC, &ts) == 0);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL;
}

static void test_semantic_rc_reply(void)
{
    msp_frame_t f = {.cmd = MSP_RC, .dir = MSP_DIR_FROM_FC, .len = 14};
    const uint16_t channels[] = {1500, 1500, 1600, 885, 2000, 1000, 2000};
    for (unsigned i = 0; i < 7; ++i) {
        f.data[2*i] = channels[i] & 255;
        f.data[2*i+1] = channels[i] >> 8;
    }
    msp_tele_t t = {0};
    assert(msp_tele_parse_rc(&f, &t) == 0 && t.nch == 7);
    assert(t.ch[2] == 1600 && t.ch[3] == 885); /* Never swap yaw/throttle. */
    assert(t.ch[5] == 1000 && t.ch[6] == 2000);
    f.data[6] = 0xe8; f.data[7] = 3;
    assert(msp_tele_parse_rc(&f, &t) == 0 && t.ch[3] == 1000);
    f.len = 13;
    assert(msp_tele_parse_rc(&f, &t) != 0);
    f.len = 6;
    assert(msp_tele_parse_rc(&f, &t) != 0);
    f.len = 14; f.dir = MSP_DIR_ERROR;
    assert(msp_tele_parse_rc(&f, &t) != 0);
    f.dir = MSP_DIR_FROM_FC; f.cmd = MSP_STATUS;
    assert(msp_tele_parse_rc(&f, &t) != 0);
}

static void test_actual_armed_decoder(void)
{
    msp_frame_t ids = {.cmd = MSP_BOXIDS, .dir = MSP_DIR_FROM_FC, .len = 3,
                       .data = {1, 7, 0}};
    msp_frame_t status = {.cmd = MSP_STATUS, .dir = MSP_DIR_FROM_FC, .len = 11};
    uint8_t armed = 1;
    assert(msp_tele_parse_armed(&ids, &status, &armed) == 0 && !armed);
    status.data[6] = 1; /* A different active mode does not imply ARM. */
    assert(msp_tele_parse_armed(&ids, &status, &armed) == 0 && !armed);
    status.data[6] = 4;
    assert(msp_tele_parse_armed(&ids, &status, &armed) == 0 && armed);
    ids.data[1] = 0; /* Ambiguous duplicate permanent ID. */
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    ids.data[1] = 7; ids.data[2] = 8;
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    for (unsigned i = 0; i < 33; ++i) ids.data[i] = (uint8_t)(i + 1);
    ids.len = 33; ids.data[32] = 0;
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    ids.len = 32; ids.data[31] = 0; status.data[9] = 0x80;
    assert(msp_tele_parse_armed(&ids, &status, &armed) == 0 && armed);
    status.len = 10;
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    status.len = 11; status.dir = MSP_DIR_ERROR;
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    status.dir = MSP_DIR_FROM_FC; status.cmd = MSP_ACTIVEBOXES;
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    status.cmd = MSP_STATUS; ids.dir = MSP_DIR_ERROR;
    assert(msp_tele_parse_armed(&ids, &status, &armed) != 0 && !armed);
    assert(msp_tele_parse_armed(NULL, &status, &armed) != 0 && !armed);
    assert(msp_tele_parse_armed(&ids, &status, NULL) != 0);
    assert(msp_tele_read_armed(NULL, &armed) != 0 && !armed);
}

static void test_receive_deadline(int version2, int corrupt)
{
    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    pid_t child = fork();
    assert(child >= 0);
    if (child == 0) {
        close(sockets[0]);
        signal(SIGPIPE, SIG_IGN);
        uint8_t request[9];
        size_t received = 0, expected = version2 ? 9 : 6;
        while (received < expected) {
            ssize_t n = read(sockets[1], request + received, expected - received);
            if (n <= 0) _exit(1);
            received += (size_t)n;
        }
        uint8_t response[32];
        size_t len = version2 ?
            msp2_encode(MSP_DIR_FROM_FC, 0, MSP_STATUS, NULL, 0,
                        response, sizeof(response)) :
            msp_encode(MSP_DIR_FROM_FC, MSP_STATUS, NULL, 0,
                        response, sizeof(response));
        if (corrupt) response[len - 1] ^= 0xff;
        const struct timespec pause = {.tv_nsec = 5000000L};
        const uint64_t end = clock_us() + 250000;
        while (clock_us() < end) {
            if (write(sockets[1], response, len) < 0) break;
            nanosleep(&pause, NULL);
        }
        close(sockets[1]);
        _exit(0);
    }
    close(sockets[1]);
    msp_client_t client = {0};
    client.io.fd = sockets[0]; client.timeout_ms = 40;
    const uint64_t start = clock_us();
    int rc = version2 ?
        msp_client_request_v2(&client, MSP_ATTITUDE, NULL, 0, NULL) :
        msp_client_request(&client, MSP_ATTITUDE, NULL, 0, NULL);
    const uint64_t elapsed = clock_us() - start;
    close(sockets[0]);
    int status;
    assert(waitpid(child, &status, 0) == child);
    assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    assert(rc == -1 && client.stats.timeout == 1 && client.stats.tx == 1);
    assert(elapsed >= 30000 && elapsed < 180000);
    if (!corrupt) assert(client.stats.rx > 0);
}

static void test_explicit_gyro_conversion(void)
{
    msp_frame_t frame = {0};
    frame.cmd = MSP_RAW_IMU;
    frame.dir = MSP_DIR_FROM_FC;
    frame.len = 12;
    const int16_t raw[] = {16384, -32768, 0};
    for (unsigned i = 0; i < 3; ++i) {
        frame.data[6 + 2 * i] = (uint16_t)raw[i] & 255;
        frame.data[7 + 2 * i] = (uint16_t)raw[i] >> 8;
    }
    float out[3];
    const float scale = 2000.0f / 32768.0f; /* test input, not a default */
    assert(msp_tele_parse_gyro_rad_s(&frame, scale, out) == 0);
    assert(fabsf(out[0] - 17.45329252f) < 1e-5f);
    assert(fabsf(out[1] + 34.90658504f) < 1e-5f);
    assert(out[2] == 0.0f);
    assert(msp_tele_parse_gyro_rad_s(&frame, scale * 0.5f, out) == 0);
    assert(fabsf(out[0] - 8.72664626f) < 1e-5f);
    const float bad_scales[] = {0, -1, NAN, INFINITY, FLT_MAX};
    for (unsigned i = 0; i < sizeof(bad_scales) / sizeof(*bad_scales); ++i) {
        out[0] = 1; out[1] = 2; out[2] = 3;
        assert(msp_tele_parse_gyro_rad_s(&frame, bad_scales[i], out) != 0);
        assert(out[0] == 1 && out[1] == 2 && out[2] == 3);
    }
    frame.len = 11;
    assert(msp_tele_parse_gyro_rad_s(&frame, scale, out) != 0);
    assert(out[0] == 1 && out[1] == 2 && out[2] == 3);
    frame.len = 12;
    frame.dir = MSP_DIR_ERROR;
    assert(msp_tele_parse_gyro_rad_s(&frame, scale, out) != 0);
    assert(msp_tele_parse_gyro_rad_s(NULL, scale, out) != 0);
    assert(msp_tele_parse_gyro_rad_s(&frame, scale, NULL) != 0);
}

static void test_attitude_request_and_checksum_stats(void)
{
    const uint8_t payload[] = {0x85, 0xff, 0x2d, 0x00, 0x0f, 0x01};
    uint8_t valid[MSP_FRAME_MAX];
    uint8_t invalid[MSP_FRAME_MAX];
    const size_t frame_len = msp_encode(MSP_DIR_FROM_FC, MSP_ATTITUDE,
                                        payload, sizeof(payload),
                                        valid, sizeof(valid));
    assert(frame_len == 12);
    memcpy(invalid, valid, frame_len);
    invalid[frame_len - 1] ^= 0xff;

    int sockets[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    assert(write(sockets[1], invalid, frame_len) == (ssize_t)frame_len);
    assert(write(sockets[1], valid, frame_len) == (ssize_t)frame_len);

    msp_client_t client;
    memset(&client, 0, sizeof(client));
    client.io.fd = sockets[0];
    client.timeout_ms = 20;
    client.retries = 0;
    client.flush_before = 0;
    msp_parser_init(&client.parser);

    msp_tele_t telemetry;
    msp_tele_init(&telemetry);
    assert(msp_tele_read_attitude(&client, &telemetry) == 0);
    assert(telemetry.att_roll == -123);
    assert(telemetry.att_pitch == 45);
    assert(telemetry.att_yaw == 271);
    assert(client.stats.tx == 1);
    assert(client.stats.rx == 1);
    assert(client.stats.bad_frame == 1);
    assert(client.stats.timeout == 0);

    close(sockets[0]);
    close(sockets[1]);
}

int main(void)
{
    test_actual_armed_decoder();
    test_receive_deadline(0, 0);
    test_receive_deadline(0, 1);
    test_receive_deadline(1, 0);
    test_receive_deadline(1, 1);
    msp_frame_t frame;
    msp_tele_t telemetry;
    int16_t accel[3] = {0};

    msp_tele_init(&telemetry);
    memset(&frame, 0, sizeof(frame));
    frame.cmd = MSP_ATTITUDE;
    frame.len = 6;
    frame.data[0] = 0x85; frame.data[1] = 0xff; /* -12.3 degrees */
    frame.data[2] = 0x2d; frame.data[3] = 0x00; /* +4.5 degrees */
    frame.data[4] = 0x0f; frame.data[5] = 0x01; /* 271 degrees */
    assert(msp_tele_parse_attitude(&frame, &telemetry) == 0);
    assert(telemetry.got_att == 1);
    assert(telemetry.att_roll == -123);
    assert(telemetry.att_pitch == 45);
    assert(telemetry.att_yaw == 271);

    frame.len = 5;
    assert(msp_tele_parse_attitude(&frame, &telemetry) != 0);
    frame.len = 6;
    frame.cmd = MSP_RAW_IMU;
    assert(msp_tele_parse_attitude(&frame, &telemetry) != 0);

    memset(&frame, 0, sizeof(frame));
    frame.cmd = MSP_RAW_IMU;
    frame.dir = MSP_DIR_FROM_FC;
    frame.len = 6;
    frame.data[0] = 0x34; frame.data[1] = 0x12;
    frame.data[2] = 0xff; frame.data[3] = 0xff;
    frame.data[4] = 0x00; frame.data[5] = 0x80;
    assert(msp_tele_parse_raw_imu(&frame, accel) == 0);
    assert(accel[0] == 0x1234 && accel[1] == -1 && accel[2] == (int16_t)0x8000);

    frame.dir = MSP_DIR_ERROR;
    assert(msp_tele_parse_raw_imu(&frame, accel) != 0);
    assert(accel[0] == 0x1234 && accel[1] == -1 && accel[2] == (int16_t)0x8000);
    frame.dir = MSP_DIR_TO_FC;
    assert(msp_tele_parse_raw_imu(&frame, accel) != 0);
    frame.dir = MSP_DIR_FROM_FC;
    assert(msp_tele_parse_raw_imu(NULL, accel) != 0);
    assert(msp_tele_parse_raw_imu(&frame, NULL) != 0);

    frame.len = 5;
    assert(msp_tele_parse_raw_imu(&frame, accel) != 0);
    int16_t gyro[3] = {0};
    frame.dir = MSP_DIR_FROM_FC;
    frame.len = 18;
    frame.data[6] = 0x34; frame.data[7] = 0x12;
    frame.data[8] = 0xff; frame.data[9] = 0xff;
    frame.data[10] = 0x00; frame.data[11] = 0x80;
    assert(msp_tele_parse_raw_gyro(&frame, gyro) == 0);
    assert(gyro[0] == 0x1234 && gyro[1] == -1 && gyro[2] == -32768);
    frame.len = 11;
    assert(msp_tele_parse_raw_gyro(&frame, gyro) != 0);
    assert(gyro[0] == 0x1234); /* rejected frames leave output untouched */
    frame.len = 18;
    frame.dir = MSP_DIR_ERROR;
    assert(msp_tele_parse_raw_gyro(&frame, gyro) != 0);
    frame.dir = MSP_DIR_FROM_FC;
    frame.cmd = MSP_ATTITUDE;
    assert(msp_tele_parse_raw_gyro(&frame, gyro) != 0);
    assert(msp_tele_parse_raw_gyro(NULL, gyro) != 0);
    assert(msp_tele_parse_raw_gyro(&frame, NULL) != 0);
    test_semantic_rc_reply();
    test_attitude_request_and_checksum_stats();
    test_explicit_gyro_conversion();
    puts("MSP ATTITUDE units and RAW_IMU signed parsing PASS");
    return 0;
}
