#include "miromsp/msp_client.h"
#include "miromsp/msp_tele.h"

#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

static volatile sig_atomic_t stop_requested;

static void on_signal(int signal_number)
{
    (void)signal_number;
    stop_requested = 1;
}

static uint64_t monotonic_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL +
           (uint64_t)ts.tv_nsec / 1000ULL;
}

static unsigned parse_unsigned(const char *text, unsigned maximum)
{
    char *end = NULL;
    const unsigned long value = strtoul(text, &end, 10);
    if (!text[0] || (end && *end) || value > maximum)
        return 0;
    return (unsigned)value;
}

static int require_character_device(const char *path)
{
    struct stat status;
    if (stat(path, &status) != 0) {
        fprintf(stderr, "stat %s failed: %s\n", path, strerror(errno));
        return -1;
    }
    if (!S_ISCHR(status.st_mode)) {
        fprintf(stderr, "%s is not a character device; refusing to open it\n",
                path);
        return -1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    const char *device = argc > 1 ? argv[1] : "/dev/ttyS4";
    const unsigned duration_s = argc > 2 ? parse_unsigned(argv[2], 86400) : 10;
    const unsigned interval_ms = argc > 3 ? parse_unsigned(argv[3], 60000) : 100;
    if (argc > 4 || (argc > 2 && duration_s == 0 && strcmp(argv[2], "0")) ||
        (argc > 3 && interval_ms == 0)) {
        fprintf(stderr, "usage: %s [device] [seconds] [interval_ms]\n", argv[0]);
        return 2;
    }
    if (require_character_device(device) != 0)
        return 1;

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    msp_client_t client;
    const int open_rc = msp_client_open(&client, device, 115200);
    if (open_rc != 0) {
        fprintf(stderr, "open %s failed: %s\n", device, strerror(-open_rc));
        return 1;
    }
    client.timeout_ms = 200;
    client.retries = 0;
    client.flush_before = 1;

    const uint64_t started_us = monotonic_us();
    unsigned requests = 0;
    unsigned valid_responses = 0;
    unsigned malformed_responses = 0;
    unsigned io_errors = 0;

    printf("querying device=%s baud=115200 command=MSP_ATTITUDE(108) "
           "interval_ms=%u\n", device, interval_ms);
    printf("elapsed_ms,roll_deg,pitch_deg,yaw_deg\n");
    fflush(stdout);

    while (!stop_requested) {
        const uint64_t now_us = monotonic_us();
        if (now_us == 0)
            break;
        if (duration_s != 0 && now_us - started_us >=
                (uint64_t)duration_s * 1000000ULL)
            break;

        msp_frame_t frame;
        ++requests;
        const int request_rc = msp_client_request(&client, MSP_ATTITUDE,
                                                  NULL, 0, &frame);
        if (request_rc == 0) {
            msp_tele_t telemetry;
            msp_tele_init(&telemetry);
            if (msp_tele_parse_attitude(&frame, &telemetry) == 0) {
                ++valid_responses;
                printf("%llu,%.1f,%.1f,%d\n",
                       (unsigned long long)((monotonic_us() - started_us) / 1000ULL),
                       telemetry.att_roll * 0.1,
                       telemetry.att_pitch * 0.1,
                       telemetry.att_yaw);
                fflush(stdout);
            } else {
                ++malformed_responses;
            }
        } else if (request_rc < -1) {
            ++io_errors;
            break;
        }

        const struct timespec pause = {
            .tv_sec = interval_ms / 1000,
            .tv_nsec = (long)(interval_ms % 1000) * 1000000L,
        };
        nanosleep(&pause, NULL);
    }

    printf("SUMMARY requests=%u valid_responses=%u checksum_errors=%u "
           "timeouts=%u malformed_responses=%u io_errors=%u\n",
           requests, valid_responses, client.stats.bad_frame,
           client.stats.timeout, malformed_responses, io_errors);
    msp_client_close(&client);
    return valid_responses > 0 && io_errors == 0 ? 0 : 1;
}
