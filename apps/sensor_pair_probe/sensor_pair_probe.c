#include "mtf_link.h"
#include "miromsp/msp_tele.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

static volatile sig_atomic_t stopped;
static void stop(int sig) { (void)sig; stopped = 1; }
static uint64_t now_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000ULL;
}
static long long age_us(uint64_t now, uint64_t stamp)
{
    return stamp && now >= stamp ? (long long)(now - stamp) : -1;
}
static int is_char(const char *path)
{
    struct stat s;
    return stat(path, &s) == 0 && S_ISCHR(s.st_mode);
}

int main(int argc, char **argv)
{
    const char *flow_dev = argc > 1 ? argv[1] : "/dev/ttyS3";
    const char *fc_dev = argc > 2 ? argv[2] : "/dev/ttyS4";
    char *end;
    unsigned long seconds = argc > 3 ? strtoul(argv[3], &end, 10) : 15;
    if (argc > 4 || !seconds || seconds > 300 ||
        (argc > 3 && (!argv[3][0] || *end)) ||
        !strcmp(flow_dev, fc_dev)) {
        fprintf(stderr, "usage: %s [flow_device] [fc_device] [seconds:1..300]\n", argv[0]);
        return 2;
    }
    if (!is_char(flow_dev) || !is_char(fc_dev)) {
        fprintf(stderr, "both paths must be character devices\n");
        return 1;
    }
    msp_client_t client;
    if (msp_client_open(&client, fc_dev, 115200)) return 1;
    client.timeout_ms = 100;
    client.retries = 0;
    MtfLink link;
    if (mtf_link_start(&link, flow_dev, MTF02_DEFAULT_FLOW_SCALE)) {
        msp_client_close(&client);
        return 1;
    }
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    msp_tele_t attitude;
    msp_tele_init(&attitude);
    uint64_t att_stamp = 0;
    unsigned rows = 0, paired = 0, responses = 0;
    const uint64_t start = now_us();
    Mtf02 copy;
    puts("now_us,att_rx_us,att_age_us,att_valid,roll_deg,pitch_deg,yaw_deg,flow_rx_us,flow_age_us,flow_valid,flow_x,flow_y,range_rx_us,range_age_us,range_valid,distance_mm");
    while (!stopped && now_us() - start < seconds * 1000000ULL) {
        msp_frame_t frame;
        int rc = msp_client_request(&client, MSP_ATTITUDE, NULL, 0, &frame);
        if (!rc && frame.dir == MSP_DIR_FROM_FC &&
            msp_tele_parse_attitude(&frame, &attitude) == 0) {
            att_stamp = now_us();
            ++responses;
        }
        mtf_link_read(&link, &copy);
        const uint64_t now = now_us();
        Mtf02Sample sample;
        (void)mtf02_read(&copy, now / 1000, MTF02_MAX_AGE_MS, &sample);
        const long long att_age = age_us(now, att_stamp);
        const int att_valid = att_age >= 0 && att_age <= 200000;
        ++rows;
        paired += att_valid && sample.valid && sample.range_valid;
        printf("%llu,%llu,%lld,%d,%.1f,%.1f,%d,%llu,%lld,%d,%d,%d,%llu,%lld,%d,%d\n",
               (unsigned long long)now, (unsigned long long)att_stamp,
               att_age, att_valid, attitude.att_roll * 0.1,
               attitude.att_pitch * 0.1, attitude.att_yaw,
               (unsigned long long)sample.received_us,
               age_us(now, sample.received_us), sample.valid,
               sample.flow_x, sample.flow_y,
               (unsigned long long)sample.range_received_us,
               age_us(now, sample.range_received_us), sample.range_valid,
               sample.distance_mm);
        fflush(stdout);
        if (rc < -1) break;
        const struct timespec pause = {.tv_nsec = 100000000L};
        nanosleep(&pause, NULL);
    }
    mtf_link_read(&link, &copy);
    mtf_link_stop(&link);
    msp_client_close(&client);
    printf("SUMMARY rows=%u paired_valid=%u attitude_responses=%u msp_checksum_errors=%u timeouts=%u mtf_micolink_frames=%u mtf_checksum_errors=%u mtf_io_errors=%u\n",
           rows, paired, responses, client.stats.bad_frame,
           client.stats.timeout, copy.micolink_frames, copy.checksum_errors, copy.io_errors);
    return paired ? 0 : 1;
}
