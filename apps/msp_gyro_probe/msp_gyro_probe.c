#include "miromsp/msp_tele.h"
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>

static volatile sig_atomic_t stopped;
static void stop(int sig) { (void)sig; stopped = 1; }
static uint64_t now_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000;
}

int main(int argc, char **argv)
{
    const char *device = argc > 1 ? argv[1] : "/dev/ttyS4";
    char *end = NULL;
    unsigned long seconds = argc > 2 ? strtoul(argv[2], &end, 10) : 5;
    if (argc > 3 || !seconds || seconds > 15 ||
        (argc > 2 && (!argv[2][0] || *end))) {
        fprintf(stderr, "usage: %s [device] [seconds:1..15]\n", argv[0]);
        return 2;
    }
    struct stat st;
    if (stat(device, &st) || !S_ISCHR(st.st_mode)) {
        fprintf(stderr, "refusing non-character or missing device: %s\n", device);
        return 1;
    }
    msp_client_t client;
    if (msp_client_open(&client, device, 115200)) {
        fprintf(stderr, "cannot open %s\n", device);
        return 1;
    }
    client.timeout_ms = 200;
    client.retries = 0;
    client.flush_before = 1;
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    unsigned requests = 0, valid = 0, attitude_valid = 0;
    unsigned malformed = 0, io_errors = 0;
    const uint64_t start = now_us();
    if (!start) { msp_client_close(&client); return 1; }
    puts("# MSP_ATTITUDE(108) + MSP_RAW_IMU(102); sequential, NOT synchronized; gyro NOT deg/s; no control output");
    puts("source,received_monotonic_us,elapsed_ms,x,y,z");
    while (!stopped) {
        uint64_t now = now_us();
        if (!now || now - start >= seconds * 1000000ULL) break;
        msp_frame_t frame;
        int16_t gyro[3];
        msp_tele_t attitude;
        msp_tele_init(&attitude);
        ++requests;
        int rc = msp_client_request(&client, MSP_ATTITUDE, NULL, 0, &frame);
        if (!rc) {
            if (frame.dir == MSP_DIR_FROM_FC &&
                !msp_tele_parse_attitude(&frame, &attitude)) {
                now = now_us();
                if (!now) { ++io_errors; break; }
                ++attitude_valid;
                printf("attitude_deg,%llu,%llu,%.1f,%.1f,%d\n",
                       (unsigned long long)now,
                       (unsigned long long)((now - start) / 1000),
                       attitude.att_roll * 0.1, attitude.att_pitch * 0.1,
                       attitude.att_yaw);
                fflush(stdout);
            } else ++malformed;
        } else if (rc < -1) { ++io_errors; break; }
        now = now_us();
        if (stopped || !now || now - start >= seconds * 1000000ULL) break;
        ++requests;
        rc = msp_client_request(&client, MSP_RAW_IMU, NULL, 0, &frame);
        if (!rc) {
            if (!msp_tele_parse_raw_gyro(&frame, gyro)) {
                now = now_us();
                if (!now) { ++io_errors; break; }
                ++valid;
                printf("gyro_raw,%llu,%llu,%d,%d,%d\n", (unsigned long long)now,
                       (unsigned long long)((now - start) / 1000),
                       gyro[0], gyro[1], gyro[2]);
                fflush(stdout);
            } else ++malformed;
        } else if (rc < -1) { ++io_errors; break; }
        const struct timespec pause = {.tv_nsec = 100000000L};
        nanosleep(&pause, NULL);
    }
    printf("SUMMARY requests=%u gyro_valid=%u attitude_valid=%u checksum_errors=%u timeouts=%u "
           "malformed=%u io_errors=%u\n", requests, valid, attitude_valid,
           client.stats.bad_frame, client.stats.timeout, malformed, io_errors);
    msp_client_close(&client);
    return !valid || !attitude_valid || malformed || io_errors || client.stats.bad_frame ||
           client.stats.timeout ? 1 : 0;
}
