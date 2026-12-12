#ifndef LUCKFOX_FLIGHT_INTERFACES_H
#define LUCKFOX_FLIGHT_INTERFACES_H

#include <stddef.h>
#include <stdint.h>

#define FLIGHT_GYRO_HISTORY_MAX 32u

/* An impact shares the same safety/recovery pipeline regardless of source,
 * but the source is retained so policy can distinguish an expected doorframe
 * contact from an unknown external hit. */
typedef enum {
    IMPACT_SOURCE_NONE = 0,
    IMPACT_SOURCE_DOORFRAME,
    IMPACT_SOURCE_UNKNOWN_EXTERNAL,
} ImpactSource;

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
} CameraFrame;

typedef struct {
    /* Timestamp of the latest optic-flow sample. */
    uint64_t timestamp_us;
    /* Rangefinder packets arrive independently from optic-flow packets. */
    uint64_t range_timestamp_us;
    int32_t flow_x;
    int32_t flow_y;
    float flow_rate_x_rad_s;
    float flow_rate_y_rad_s;
    uint64_t flow_delta_us;
    /* Sensor-to-surface slant distance consumed by Z and flow scaling.
     * With explicit Micolink calibration this includes its range offset;
     * never the vehicle's height above its takeoff pose. Check validity. */
    int32_t distance_mm;
    int32_t raw_distance_mm; /* Unmodified protocol value, when provided. */
    uint8_t range_offset_applied;
    uint8_t flow_quality;
    uint8_t range_quality;
    /* Raw Micolink 0x51 fields; statuses are meaningful only for Micolink. */
    uint8_t micolink;
    uint8_t tof_status;
    uint8_t flow_status;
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
    /* Actual FC armed state, independent of RC AUX/host ARM command.
     * Timestamp is host reception, not the FC's physical transition time. */
    uint64_t arm_status_timestamp_us;
    uint8_t arm_status_valid;
    uint8_t armed;
} FlightState;

/* One time-aligned read of the sensors needed by navigation/control modules.
 * Drivers own the hardware; consumers only read this snapshot. */
typedef struct {
    uint64_t timestamp_us;
    CameraFrame camera;
    OpticalFlowSample flow;
    FlightState flight;
    /* Optional CLOCK_MONOTONIC completion after blocking sensor polls. Allows
     * checking receive stamps later than timestamp_us (call entry). Zero for
     * nonblocking/injected providers: consumers use their call-entry time. */
    uint64_t completed_timestamp_us;
} SensorSnapshot;

typedef struct {
    uint64_t timestamp_us;
    float vx_mps;
    float vy_mps;
    float x_m;
    float y_m;
    uint8_t valid;
} HorizontalEstimate;

typedef enum {
    CONTROL_ROLL_PITCH_RATE = 0, /* Legacy body-rate command. */
    CONTROL_ROLL_PITCH_ANGLE = 1, /* Absolute aircraft Euler tilt target. */
} ControlRollPitchMode;

typedef struct {
    uint64_t timestamp_us;
    /* Explicit semantics: never reinterpret a rate as a tilt angle. */
    ControlRollPitchMode roll_pitch_mode;
    float roll_target_rad;
    float pitch_target_rad;
    /* Legacy aliases retain rate semantics; ANGLE producers leave them zero. */
    float roll;
    float pitch;
    float yaw;
    float roll_rate_rad_s;
    float pitch_rate_rad_s;
    float yaw_rate_rad_s;
    float thrust_n;
    uint8_t thrust_valid;
    uint16_t throttle_us;
    uint8_t throttle_us_valid;
    /* Optional autonomous arm command.  The MSP output layer maps this to
     * AUX1 (channel 5) only when its configuration enables that channel. */
    uint8_t arm;
    uint8_t arm_valid;
    uint8_t valid;
} ControlIntent;

#endif
