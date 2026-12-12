#ifndef LUCKFOX_MTF02_H
#define LUCKFOX_MTF02_H

#include <stdint.h>

#define MSP2_SENSOR_RANGEFINDER 0x1F01
#define MSP2_SENSOR_OPTIC_FLOW 0x1F02
/* Flow scale is retained from the existing MSP/INAV setup. The 2026-12-07
 * Luckfox Micolink bench test identified raw +X as body-left and raw +Y as
 * body-forward. The position-hold equations expect +X left and -Y forward,
 * so use X'=X, Y'=-Y at the controller boundary. */
#define MTF02_CONFIGURED_FLOW_SCALE 4.0f
/* 2026-12-10 first flight: X'=X caused immediate right-roll positive feedback
 * (drone level at blind exit -> controller commanded right tilt -> drift right
 * -> worse). X axis polarity is inverted on this airframe: use X'=-X, Y'=-Y. */
#define MTF02_CONFIGURED_ALIGNMENT 3u /* X'=-X, Y'=-Y (flight-proven) */
#define MTF02_DEFAULT_FLOW_SCALE MTF02_CONFIGURED_FLOW_SCALE
#define MTF02_MAX_PAYLOAD_SIZE 64
#define MTF02_MAX_AGE_MS 100
#define MTF02_MICOLINK_RANGE_MSG 0x51
#define MTF02_MICOLINK_MIN_DISTANCE_MM 10

typedef struct {
    int32_t distance_mm;
    uint8_t range_quality;
    uint8_t tof_status;
    int32_t flow_x;
    int32_t flow_y;
    uint8_t flow_quality;
    uint8_t flow_status;
    uint64_t flow_delta_ms;
    uint64_t flow_delta_us;
    float flow_rate_x_rad_s, flow_rate_y_rad_s;
    uint8_t micolink;
    uint64_t range_received_ms;
    uint64_t range_received_us;
    uint64_t received_ms;
    uint64_t received_us;
    int range_valid;
    int valid;
} Mtf02Sample;

typedef struct {
    int fd;
    uint8_t frame[MTF02_MAX_PAYLOAD_SIZE + 9];
    unsigned frame_length;
    unsigned expected_length;
    uint64_t last_flow_received_ms, last_flow_received_us;
    uint64_t last_range_received_ms, last_range_received_us, last_byte_ms;
    float flow_scale;
    Mtf02Sample sample;
    unsigned frames, checksum_errors, malformed_frames;
    unsigned ignored_frames, io_errors, rx_bytes, range_frames, flow_frames;
    unsigned micolink_frames;
} Mtf02;

int mtf02_open(Mtf02 *sensor, const char *device);
void mtf02_close(Mtf02 *sensor);
int mtf02_feed(Mtf02 *sensor, uint8_t byte, uint64_t now_ms);
int mtf02_feed_us(Mtf02 *sensor, uint8_t byte, uint64_t now_us);
int mtf02_poll(Mtf02 *sensor, uint64_t now_ms);
int mtf02_poll_us(Mtf02 *sensor, uint64_t now_us);
int mtf02_read(const Mtf02 *sensor, uint64_t now_ms,
               uint64_t max_age_ms, Mtf02Sample *sample);

#endif
