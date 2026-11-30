#include "miromsp/msp_snapshot.h"

#include <math.h>
#include <string.h>

static uint16_t le_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t le_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t le_i32(const uint8_t *p)
{
    return (int32_t)le_u32(p);
}

void msp_snapshot_client_init(msp_snapshot_client_t *client)
{
    if (client) memset(client, 0, sizeof(*client));
}

int msp_snapshot_read(msp_client_t *transport,
                      msp_snapshot_client_t *client,
                      uint64_t now_us,
                      msp_snapshot_t *snapshot)
{
    if (!transport || !client || !snapshot) return -1;
    memset(snapshot, 0, sizeof(*snapshot));

    uint32_t id = ++client->next_request_id;
    if (!id) id = ++client->next_request_id;
    uint8_t request[4] = {
        (uint8_t)id, (uint8_t)(id >> 8),
        (uint8_t)(id >> 16), (uint8_t)(id >> 24)
    };
    msp2_frame_t reply;
    if (msp_client_request_v2(transport, MSP2_DRONE_STATE_SNAPSHOT,
                              request, sizeof(request), &reply) != 0)
        return -1;
    if (reply.len != MSP_SNAPSHOT_PAYLOAD_SIZE ||
        reply.data[0] != MSP_SNAPSHOT_VERSION ||
        le_u32(reply.data + 32) != id)
        return -1;

    snapshot->fc_time_us = le_u32(reply.data + 2);
    snapshot->attitude_age_us = le_u32(reply.data + 6);
    snapshot->gyro_age_us = le_u32(reply.data + 10);
    snapshot->received_us = now_us;
    snapshot->request_id = id;
    if (snapshot->attitude_age_us > 100000 || snapshot->gyro_age_us > 100000)
        return -1;

    for (int i = 0; i < 3; ++i) {
        snapshot->attitude_deg[i] = (int16_t)le_u16(reply.data + 14 + 2 * i) * 0.1f;
        snapshot->gyro_rad_s[i] = le_i32(reply.data + 20 + 4 * i) *
                                  0.00001745329251994329577f;
        if (!isfinite(snapshot->attitude_deg[i]) ||
            !isfinite(snapshot->gyro_rad_s[i]) ||
            fabsf(snapshot->gyro_rad_s[i]) > 30.0f)
            return -1;
    }
    snapshot->valid = 1;
    return 0;
}
