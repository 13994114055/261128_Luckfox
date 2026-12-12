#include "msp_impact_event.h"

#include <limits.h>

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static int16_t read_i16_le(const uint8_t *data)
{
    const uint16_t raw = read_u16_le(data);
    const int32_t value = raw <= INT16_MAX ? (int32_t)raw :
                          (int32_t)raw - 0x10000;
    return (int16_t)value;
}

int msp_impact_event_status_decode(const uint8_t *payload,
                                   size_t payload_size,
                                   MspImpactEventStatus *status)
{
    if (!payload || !status || payload_size != MSP_IMPACT_EVENT_STATUS_V1_SIZE)
        return -1;
    if (payload[0] != 1 || payload[3] != 0 || (payload[1] & 0xF0u) != 0 ||
        payload[2] > MSP_IMPACT_DETECTOR_LATCHED)
        return -2;

    MspImpactEventStatus decoded = {0};
    decoded.flags = payload[1];
    decoded.detector_state = (MspImpactDetectorState)payload[2];
    decoded.boot_id = read_u32_le(&payload[4]);
    decoded.latch_id = read_u32_le(&payload[8]);
    decoded.event_seq = read_u32_le(&payload[12]);
    decoded.event_time_us = read_u32_le(&payload[16]);
    for (unsigned axis = 0; axis < 3; ++axis) {
        decoded.accel_peak[axis] = read_i16_le(&payload[20 + axis * 2]);
        decoded.gyro_peak[axis] = read_i16_le(&payload[26 + axis * 2]);
    }
    decoded.accel_norm_peak = read_u32_le(&payload[32]);
    decoded.gyro_norm_peak = read_u16_le(&payload[36]);
    decoded.missed_events = read_u16_le(&payload[38]);

    if ((decoded.flags & MSP_IMPACT_EVENT_FLAG_PENDING) != 0 &&
        (decoded.detector_state != MSP_IMPACT_DETECTOR_LATCHED ||
         decoded.latch_id == 0))
        return -2;

    *status = decoded;
    return 0;
}

MspImpactObservation msp_impact_event_cursor_observe(
    MspImpactEventCursor *cursor,
    const MspImpactEventStatus *status)
{
    if (!cursor || !status ||
        (status->flags & MSP_IMPACT_EVENT_FLAG_PENDING) == 0 ||
        status->detector_state != MSP_IMPACT_DETECTOR_LATCHED ||
        status->latch_id == 0)
        return MSP_IMPACT_OBSERVATION_NONE;

    if (!cursor->initialized || cursor->boot_id != status->boot_id ||
        cursor->latch_id != status->latch_id) {
        cursor->initialized = 1;
        cursor->boot_id = status->boot_id;
        cursor->latch_id = status->latch_id;
        cursor->event_seq = status->event_seq;
        return MSP_IMPACT_OBSERVATION_NEW_LATCH;
    }

    if (cursor->event_seq != status->event_seq) {
        cursor->event_seq = status->event_seq;
        return MSP_IMPACT_OBSERVATION_UPDATED_LATCH;
    }
    return MSP_IMPACT_OBSERVATION_DUPLICATE;
}
