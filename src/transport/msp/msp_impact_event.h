#ifndef MIROCFLY_MSP_IMPACT_EVENT_H
#define MIROCFLY_MSP_IMPACT_EVENT_H

#include <stddef.h>
#include <stdint.h>

#define MSP_IMPACT_EVENT_STATUS_V1_SIZE 40u

enum {
    MSP_IMPACT_EVENT_FLAG_PENDING = 1u << 0,
    MSP_IMPACT_EVENT_FLAG_ARMED = 1u << 1,
    MSP_IMPACT_EVENT_FLAG_ACCEL_VALID = 1u << 2,
    MSP_IMPACT_EVENT_FLAG_GYRO_VALID = 1u << 3,
};

typedef enum {
    MSP_IMPACT_DETECTOR_DISABLED = 0,
    MSP_IMPACT_DETECTOR_ARMED = 1,
    MSP_IMPACT_DETECTOR_CANDIDATE = 2,
    MSP_IMPACT_DETECTOR_LATCHED = 3,
} MspImpactDetectorState;

typedef struct {
    uint8_t flags;
    MspImpactDetectorState detector_state;
    uint32_t boot_id;
    uint32_t latch_id;
    uint32_t event_seq;
    uint32_t event_time_us;
    int16_t accel_peak[3];
    int16_t gyro_peak[3];
    uint32_t accel_norm_peak;
    uint16_t gyro_norm_peak;
    uint16_t missed_events;
} MspImpactEventStatus;

typedef struct {
    uint8_t initialized;
    uint32_t boot_id;
    uint32_t latch_id;
    uint32_t event_seq;
} MspImpactEventCursor;

typedef enum {
    MSP_IMPACT_OBSERVATION_NONE = 0,
    MSP_IMPACT_OBSERVATION_NEW_LATCH,
    MSP_IMPACT_OBSERVATION_UPDATED_LATCH,
    MSP_IMPACT_OBSERVATION_DUPLICATE,
} MspImpactObservation;

/* Decode only the v1 payload. MSP frame/CRC validation belongs to msp_proto. */
int msp_impact_event_status_decode(const uint8_t *payload,
                                   size_t payload_size,
                                   MspImpactEventStatus *status);

/* A new latch starts recovery once. A changed event sequence within the same
 * latch updates evidence without restarting the recovery state machine. */
MspImpactObservation msp_impact_event_cursor_observe(
    MspImpactEventCursor *cursor,
    const MspImpactEventStatus *status);

#endif
