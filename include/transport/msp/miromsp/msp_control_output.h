#ifndef MIROMSP_CONTROL_OUTPUT_H
#define MIROMSP_CONTROL_OUTPUT_H

#include <stdint.h>

#include "flight_interfaces.h"
#include "miromsp/msp_client.h"

/* These values are flight-tuning choices, not protocol constants. */
typedef struct {
    uint16_t rc_min_us;
    uint16_t rc_mid_us;
    uint16_t rc_max_us;
    float rate_limit_rad_s[3]; /* roll, pitch, yaw */
    uint8_t include_throttle;
    float thrust_min_n;
    float thrust_max_n;
    uint16_t throttle_min_us;
    uint16_t throttle_max_us;
} MspControlOutputConfig;

/* AETR order: roll, pitch, yaw, throttle. */
typedef struct {
    uint16_t channels[4];
    uint8_t channel_count;
    /* Required FC-side msp_override_channels value; not transmitted in the
     * MSP frame itself. */
    uint8_t override_mask;
} MspRcCommand;

/* Pure conversion: no serial access and no global state. */
int msp_control_output_encode(const ControlIntent *intent,
                              const MspControlOutputConfig *config,
                              MspRcCommand *command);

/* Convenience wrapper for the transport layer. */
int msp_control_output_send(msp_client_t *client,
                            const ControlIntent *intent,
                            const MspControlOutputConfig *config);

#endif
