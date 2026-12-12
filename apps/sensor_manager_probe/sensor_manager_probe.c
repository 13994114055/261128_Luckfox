#include "sensor_manager.h"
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
static int fresh(uint64_t now, uint64_t stamp, uint64_t age)
{ return stamp && now >= stamp && now - stamp <= age; }
static long long age_us(uint64_t now, uint64_t stamp)
{ return stamp && now >= stamp ? (long long)(now - stamp) : -1; }
static int is_char(const char *path)
{ struct stat st; return !stat(path, &st) && S_ISCHR(st.st_mode); }

int main(int argc, char **argv)
{
    const char *flow = argc > 1 ? argv[1] : "/dev/ttyS3";
    const char *fc = argc > 2 ? argv[2] : "/dev/ttyS4";
    char *end = NULL, *pause_end = NULL;
    unsigned long seconds = argc > 3 ? strtoul(argv[3], &end, 10) : 5;
    unsigned long pause_ms = argc > 4 ? strtoul(argv[4], &pause_end, 10) : 100;
    if (argc > 5 || !seconds || seconds > 15 || pause_ms < 5 || pause_ms > 100 ||
        (argc > 4 && (!argv[4][0] || *pause_end)) ||
        (argc > 3 && (!argv[3][0] || *end)) || !strcmp(flow, fc)) {
        fprintf(stderr, "usage: %s [flow_device] [fc_device] [seconds:1..15] [pause_ms:5..100]\n", argv[0]);
        return 2;
    }
    if (!is_char(flow) || !is_char(fc)) return 1;
    msp_client_t client;
    if (msp_client_open(&client, fc, 115200)) return 1;
    client.timeout_ms = 100; client.retries = 0;
    SensorManager manager;
    if (sensor_manager_start(&manager, flow, MTF02_DEFAULT_FLOW_SCALE, &client)) {
        msp_client_close(&client); return 1;
    }
    /* Diagnostic candidate only: not FlightState gyro or control input. */
    if (sensor_manager_set_gyro_diagnostic_scale(&manager, 2000.0f / 32768)) {
        sensor_manager_stop(&manager); msp_client_close(&client); return 1;
    }
    signal(SIGINT, stop); signal(SIGTERM, stop);
    unsigned rows = 0, att_count = 0, gyro_count = 0, paired = 0, violations = 0;
    uint64_t start = now_us(), previous_gyro_rx = 0;
    puts("# SensorManager diagnostic candidate scale=2000/32768; sequential receive times, not synchronized; no control");
    printf("# pause_ms=%lu is post-query wait, NOT a sample period\n", pause_ms);
    puts("now_us,snapshot_start_us,att_rx_us,att_valid,roll_deg,pitch_deg,yaw_deg,gyro_rx_us,gyro_diag_valid,gx_rad_s,gy_rad_s,gz_rad_s,flow_rx_us,flow_valid,range_rx_us,range_valid,distance_mm,control_gyro_valid,flow_x,flow_y,flow_x_rad_s,flow_y_rad_s,flow_delta_us,flow_quality,range_quality,micolink,flow_status,tof_status,att_rx_age_us,gyro_rx_age_us,flow_rx_age_us,range_rx_age_us,snapshot_elapsed_us,gyro_flow_rx_delta_us,gyro_request_start_us,gyro_request_elapsed_us,gyro_rx_interval_us");
    while (!stopped && start) {
        uint64_t before = now_us();
        if (!before || before - start >= seconds * 1000000ULL) break;
        SensorSnapshot snapshot;
        if (sensor_manager_snapshot(&manager, &snapshot, before)) break;
        uint64_t now = now_us();
        if (!now || now < before) break;
        SensorGyroDiagnostic gyro;
        int gv = sensor_manager_gyro_diagnostic(&manager, now, 200000, &gyro) == 0;
        int av = snapshot.flight.attitude_valid && fresh(now, snapshot.flight.attitude_timestamp_us, 200000);
        int fv = snapshot.flow.flow_valid && fresh(now, snapshot.flow.timestamp_us, MTF02_MAX_AGE_MS * 1000ULL);
        int rv = snapshot.flow.range_valid && fresh(now, snapshot.flow.range_timestamp_us, MTF02_MAX_AGE_MS * 1000ULL);
        ++rows; att_count += av; gyro_count += gv; paired += av && gv && fv && rv;
        violations += snapshot.flight.gyro_valid || snapshot.flight.gyro_history_count;
        printf("%llu,%llu,%llu,%d,%.1f,%.1f,%.1f,%llu,%d,%.6f,%.6f,%.6f,%llu,%d,%llu,%d,%d,%u,",
               (unsigned long long)now, (unsigned long long)snapshot.timestamp_us,
               (unsigned long long)snapshot.flight.attitude_timestamp_us, av,
               snapshot.flight.roll_deg, snapshot.flight.pitch_deg, snapshot.flight.yaw_deg,
               (unsigned long long)gyro.received_us, gv,
               gyro.gyro_rad_s[0], gyro.gyro_rad_s[1], gyro.gyro_rad_s[2],
               (unsigned long long)snapshot.flow.timestamp_us, fv,
               (unsigned long long)snapshot.flow.range_timestamp_us, rv,
               snapshot.flow.distance_mm, snapshot.flight.gyro_valid);
        printf("%d,%d,%.6f,%.6f,%llu,%u,%u,%u,%u,%u,%lld,%lld,%lld,%lld,%llu,",
               snapshot.flow.flow_x, snapshot.flow.flow_y,
               snapshot.flow.flow_rate_x_rad_s, snapshot.flow.flow_rate_y_rad_s,
               (unsigned long long)snapshot.flow.flow_delta_us,
               snapshot.flow.flow_quality, snapshot.flow.range_quality,
               snapshot.flow.micolink, snapshot.flow.flow_status,
               snapshot.flow.tof_status,
               age_us(now, snapshot.flight.attitude_timestamp_us),
               age_us(now, gyro.received_us),
               age_us(now, snapshot.flow.timestamp_us),
               age_us(now, snapshot.flow.range_timestamp_us),
               (unsigned long long)(now - before));
        /* Signed receive skew, NOT sample skew. Blank if either stamp is
         * absent; never turn missing evidence into a zero/synchronized pair. */
        if (gyro.received_us && snapshot.flow.timestamp_us) {
            const uint64_t f = snapshot.flow.timestamp_us;
            const long long skew = gyro.received_us >= f
                ? (long long)(gyro.received_us - f)
                : -(long long)(f - gyro.received_us);
            printf("%lld", skew);
        }
        putchar(',');
        if (gv) printf("%llu", (unsigned long long)gyro.request_start_us);
        putchar(',');
        if (gv) printf("%llu", (unsigned long long)(gyro.received_us - gyro.request_start_us));
        putchar(',');
        /* Interval since the previous successful diagnostic receipt. A loss
         * extends this gap; no interpolation or history is manufactured. */
        if (gv) {
            if (previous_gyro_rx && gyro.received_us > previous_gyro_rx)
                printf("%llu", (unsigned long long)(gyro.received_us - previous_gyro_rx));
            previous_gyro_rx = gyro.received_us;
        }
        putchar('\n');
        fflush(stdout);
        if (violations) break;
        const struct timespec pause = {.tv_nsec = (long)pause_ms * 1000000L};
        nanosleep(&pause, NULL);
    }
    Mtf02 copy;
    mtf_link_read(&manager.mtf_link, &copy);
    sensor_manager_stop(&manager); msp_client_close(&client);
    printf("SUMMARY rows=%u attitude_valid=%u gyro_diag_valid=%u paired=%u control_violations=%u tx=%u rx=%u checksum_errors=%u timeouts=%u mtf_frames=%u mtf_checksum_errors=%u mtf_io_errors=%u\n",
           rows, att_count, gyro_count, paired, violations, client.stats.tx,
           client.stats.rx, client.stats.bad_frame, client.stats.timeout,
           copy.micolink_frames, copy.checksum_errors, copy.io_errors);
    return !paired || violations || client.stats.bad_frame || client.stats.timeout || copy.checksum_errors || copy.io_errors;
}
