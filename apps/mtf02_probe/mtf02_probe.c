#include "mtf02.h"

#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

static unsigned parse_seconds(const char *text)
{
    char *end = NULL;
    unsigned long value = strtoul(text, &end, 10);
    if (!text[0] || (end && *end) || value > 86400UL)
        return 0;
    return (unsigned)value;
}

int main(int argc, char **argv)
{
    const char *device = argc > 1 ? argv[1] : "/dev/ttyS3";
    const unsigned duration_s = argc > 2 ? parse_seconds(argv[2]) : 0;
    const uint64_t started_us = monotonic_us();
    uint64_t last_reported_us = 0;
    unsigned valid_samples = 0;

    if (argc > 3 || (argc > 2 && duration_s == 0 && argv[2][0] != '0')) {
        fprintf(stderr, "usage: %s [device] [seconds]\n", argv[0]);
        return 2;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    Mtf02 sensor;
    if (mtf02_open(&sensor, device) != 0) {
        fprintf(stderr, "open %s failed: %s\n", device, strerror(errno));
        return 1;
    }

    printf("listening device=%s baud=115200 protocol=Micolink-0x51\n", device);
    printf("time_ms,distance_mm,range_quality,flow_x,flow_y,flow_x_rate,flow_y_rate,flow_quality\n");
    fflush(stdout);

    while (!stop_requested) {
        const uint64_t now_us = monotonic_us();
        if (now_us == 0)
            break;

        if (mtf02_poll_us(&sensor, now_us) < 0) {
            fprintf(stderr, "UART read failed\n");
            break;
        }

        Mtf02Sample sample;
        const uint64_t now_ms = now_us / 1000ULL;
        if (mtf02_read(&sensor, now_ms, MTF02_MAX_AGE_MS, &sample) == 0 &&
            sample.received_us != last_reported_us) {
            last_reported_us = sample.received_us;
            ++valid_samples;
            printf("%llu,%d,%u,%d,%d,%.3f,%.3f,%u\n",
                   (unsigned long long)sample.received_ms,
                   sample.distance_mm,
                   sample.range_quality,
                   sample.flow_x,
                   sample.flow_y,
                   sample.flow_rate_x_rad_s,
                   sample.flow_rate_y_rad_s,
                   sample.flow_quality);
            fflush(stdout);
        }

        if (duration_s != 0 && now_us - started_us >=
                (uint64_t)duration_s * 1000000ULL)
            break;

        struct timespec pause = {.tv_sec = 0, .tv_nsec = 2000000L};
        nanosleep(&pause, NULL);
    }

    printf("SUMMARY valid_samples=%u micolink_frames=%u checksum_errors=%u "
           "malformed_frames=%u rx_bytes=%u\n",
           valid_samples, sensor.micolink_frames, sensor.checksum_errors,
           sensor.malformed_frames, sensor.rx_bytes);
    mtf02_close(&sensor);
    return valid_samples ? 0 : 1;
}
