#ifndef MIROMSP_SNAPSHOT_H
#define MIROMSP_SNAPSHOT_H

#include <stdint.h>
#include "miromsp/msp_client.h"

#define MSP2_DRONE_STATE_SNAPSHOT 0x2F30u
#define MSP_SNAPSHOT_VERSION 2u
#define MSP_SNAPSHOT_PAYLOAD_SIZE 36u

typedef struct {
    uint32_t fc_time_us;
    uint32_t attitude_age_us;
    uint32_t gyro_age_us;
    float attitude_deg[3];
    float gyro_rad_s[3];
    uint32_t request_id;
    uint64_t received_us;
    uint8_t valid;
} msp_snapshot_t;

typedef struct {
    uint32_t next_request_id;
} msp_snapshot_client_t;

void msp_snapshot_client_init(msp_snapshot_client_t *client);
int msp_snapshot_read(msp_client_t *transport,
                      msp_snapshot_client_t *client,
                      uint64_t now_us,
                      msp_snapshot_t *snapshot);

#endif
