#ifndef LUCKFOX_FLIGHT_INTERFACES_H
#define LUCKFOX_FLIGHT_INTERFACES_H

#include <stddef.h>
#include <stdint.h>
#include "target_search.h"
#include "midterm_assessment_types.h"
#include "vision_observation.h"
#include "startup_state.h"
#include "target_vision_context.h"

#define FLIGHT_GYRO_HISTORY_MAX 32u

typedef struct {
    uint64_t timestamp_us;
    float gyro_rad_s[3];
} GyroSample;

typedef struct {
    uint64_t timestamp_us;
    /* The provider owns this buffer. It must remain readable until the next
     * camera callback or until the consumer has finished this snapshot. */
    const uint8_t *data;
    size_t bytes;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t format;
    uint8_t valid;
    VisionSource source;
} CameraFrame;

typedef struct {
    uint64_t timestamp_us;
    int32_t flow_x;
    int32_t flow_y;
    float flow_rate_x_rad_s;
    float flow_rate_y_rad_s;
    uint64_t flow_delta_us;
    int32_t distance_mm;
    uint8_t flow_quality;
    uint8_t range_quality;
    uint8_t flow_valid;
    uint8_t range_valid;
} OpticalFlowSample;

typedef struct {
    uint64_t timestamp_us;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float gyro_dps[3];
    float gyro_rad_s[3];
    /* MSP_RAW_IMU acceleration in the FC's documented raw LSB units.
     * Keep the raw values until the active F722 firmware scale is verified;
     * collision detection can still use magnitude deltas in this space. */
    int16_t accel_raw_lsb[3];
    uint64_t accel_timestamp_us;
    uint8_t accel_valid;
    GyroSample gyro_history[FLIGHT_GYRO_HISTORY_MAX];
    size_t gyro_history_count;
    uint64_t attitude_timestamp_us;
    uint64_t gyro_timestamp_us;
    uint32_t gyro_fc_time_us;
    uint8_t attitude_valid;
    uint8_t gyro_valid;
} FlightState;

/* One time-aligned read of the sensors needed by navigation/control modules.
 * Drivers own the hardware; consumers only read this snapshot. */
typedef struct {
    uint64_t timestamp_us;
    CameraFrame camera;
    OpticalFlowSample flow;
    FlightState flight;
    /* Enriched by a shared context provider, never filled by sensor drivers. */
    TargetSearchContext search;
    TargetVisionResult vision;
    VisionObservation raw_vision;
    TargetMonitorReport target_observation;
    TargetSearchCoordination search_coordination;
    MidtermPublicState assessment;
    StartupReadiness startup;
    TargetVisionFrameContext vision_frame;
    TargetVisionAdapterIssue vision_issue;
} SensorSnapshot;

typedef struct {
    uint64_t timestamp_us;
    float vx_mps;
    float vy_mps;
    float x_m;
    float y_m;
    uint8_t valid;
} HorizontalEstimate;

typedef struct {
    uint64_t timestamp_us;
    /* The rate fields are canonical. The angle-like fields below are
     * transitional aliases retained while older adapters are migrated. */
    float roll;
    float pitch;
    float yaw;
    float roll_rate_rad_s;
    float pitch_rate_rad_s;
    float yaw_rate_rad_s;
    float thrust_n;
    uint8_t thrust_valid;
    uint8_t valid;
} ControlIntent;

#endif
