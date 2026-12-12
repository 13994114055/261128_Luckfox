#include "msp_impact_event.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static void make_pending_payload(uint8_t payload[MSP_IMPACT_EVENT_STATUS_V1_SIZE])
{
    memset(payload, 0, MSP_IMPACT_EVENT_STATUS_V1_SIZE);
    payload[0] = 1;
    payload[1] = MSP_IMPACT_EVENT_FLAG_PENDING |
                 MSP_IMPACT_EVENT_FLAG_ARMED |
                 MSP_IMPACT_EVENT_FLAG_ACCEL_VALID |
                 MSP_IMPACT_EVENT_FLAG_GYRO_VALID;
    payload[2] = MSP_IMPACT_DETECTOR_LATCHED;
    write_u32_le(&payload[4], 0x12345678u);
    write_u32_le(&payload[8], 7u);
    write_u32_le(&payload[12], 0x10203040u);
    write_u32_le(&payload[16], 0xFFFFFFF0u);
    write_u16_le(&payload[20], (uint16_t)-1234);
    write_u16_le(&payload[22], 2345u);
    write_u16_le(&payload[24], (uint16_t)-32768);
    write_u16_le(&payload[26], 32767u);
    write_u16_le(&payload[28], (uint16_t)-2);
    write_u16_le(&payload[30], 3u);
    write_u32_le(&payload[32], 0xABCDEF01u);
    write_u16_le(&payload[36], 54321u);
    write_u16_le(&payload[38], 9u);
}

int main(void)
{
    uint8_t payload[MSP_IMPACT_EVENT_STATUS_V1_SIZE];
    make_pending_payload(payload);

    MspImpactEventStatus status;
    memset(&status, 0xA5, sizeof(status));
    assert(msp_impact_event_status_decode(payload, sizeof(payload), &status) == 0);
    assert(status.flags == payload[1]);
    assert(status.detector_state == MSP_IMPACT_DETECTOR_LATCHED);
    assert(status.boot_id == 0x12345678u);
    assert(status.latch_id == 7u);
    assert(status.event_seq == 0x10203040u);
    assert(status.event_time_us == 0xFFFFFFF0u);
    assert(status.accel_peak[0] == -1234);
    assert(status.accel_peak[1] == 2345);
    assert(status.accel_peak[2] == INT16_MIN);
    assert(status.gyro_peak[0] == INT16_MAX);
    assert(status.gyro_peak[1] == -2);
    assert(status.gyro_peak[2] == 3);
    assert(status.accel_norm_peak == 0xABCDEF01u);
    assert(status.gyro_norm_peak == 54321u);
    assert(status.missed_events == 9u);

    MspImpactEventStatus unchanged = status;
    assert(msp_impact_event_status_decode(payload, sizeof(payload) - 1,
                                          &status) == -1);
    assert(memcmp(&status, &unchanged, sizeof(status)) == 0);
    payload[0] = 2;
    assert(msp_impact_event_status_decode(payload, sizeof(payload),
                                          &status) == -2);
    payload[0] = 1;
    payload[1] |= 0x80u;
    assert(msp_impact_event_status_decode(payload, sizeof(payload),
                                          &status) == -2);
    payload[1] &= 0x0Fu;
    payload[2] = MSP_IMPACT_DETECTOR_CANDIDATE;
    assert(msp_impact_event_status_decode(payload, sizeof(payload),
                                          &status) == -2);
    make_pending_payload(payload);
    memset(&payload[8], 0, 4);
    assert(msp_impact_event_status_decode(payload, sizeof(payload),
                                          &status) == -2);

    make_pending_payload(payload);
    assert(msp_impact_event_status_decode(payload, sizeof(payload), &status) == 0);
    MspImpactEventCursor cursor = {0};
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_NEW_LATCH);
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_DUPLICATE);
    status.event_seq++;
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_UPDATED_LATCH);
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_DUPLICATE);
    status.latch_id++;
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_NEW_LATCH);
    status.boot_id++;
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_NEW_LATCH);
    status.flags &= (uint8_t)~MSP_IMPACT_EVENT_FLAG_PENDING;
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_NONE);
    status.flags |= MSP_IMPACT_EVENT_FLAG_PENDING;
    status.latch_id = 0;
    assert(msp_impact_event_cursor_observe(&cursor, &status) ==
           MSP_IMPACT_OBSERVATION_NONE);

    puts("MSP impact event payload decoding and latch deduplication PASS");
    return 0;
}
