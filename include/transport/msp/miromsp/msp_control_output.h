#ifndef MIROMSP_CONTROL_OUTPUT_H
#define MIROMSP_CONTROL_OUTPUT_H

#include <stdint.h>

#include "flight_interfaces.h"
#include "miromsp/msp_client.h"

typedef enum {
    MSP_ANGLE_LINEAR_MOCK = 0,
    MSP_ANGLE_BF_ACTUAL_EXPO0 = 1
} MspAngleMapping;

/* Explicit static-model prerequisites, not automatic FC discovery. */
typedef struct {
    float center_dps[2];
    float max_dps[2];
    float rate_clip_dps[2];
    uint8_t expo[2]; /* Only zero is supported. */
    uint8_t deadband; /* Only zero is supported. */
} MspActualAngleConfig;

/* These values are flight-tuning choices, not protocol constants. */
typedef struct {
    uint16_t rc_min_us;
    uint16_t rc_mid_us;
    uint16_t rc_max_us;
    ControlRollPitchMode roll_pitch_mode;
    /* Explicit FC tilt at full stick; no flight default is assumed. */
    float angle_limit_rad[2];
    MspAngleMapping angle_mapping;
    /* ACTUAL requires 1000/1500/2000 endpoints, expo/deadband zero,
     * max >= center > 0 and no rate clipping. Static roll/pitch only;
     * excludes smoothing, feedforward, earth reference and yaw mapping. */
    MspActualAngleConfig actual_angle;
    float rate_limit_rad_s[3]; /* roll, pitch, yaw */
    uint8_t include_throttle; /* Required: legacy three-channel output rejected. */
    float thrust_min_n;
    float thrust_max_n;
    uint16_t throttle_min_us;
    uint16_t throttle_max_us;
    /* Optional initial RC estimate at the controller's nominal support force.
     * Offset the legacy linear map, retaining its local slope and RC limits.
     * Not a measured force curve. Zero/min force still maps to minimum.
     * Explicit RC intents bypass this map (ARM/phase/stop remain app-owned). */
    uint8_t hover_anchor_enabled;
    float hover_reference_n;
    uint16_t hover_reference_rc;
    /* Emit five channels, with low-active ARM on CH5/AUX1.
     * CH6 takeover and CH7 FAILSAFE remain receiver-owned. */
    uint8_t include_arm_aux1;
    uint16_t aux1_disarmed_us; /* CH5 high, 1700..2100 */
    uint16_t aux1_armed_us;    /* CH5 low, 900..1300 */
} MspControlOutputConfig;

/* AETR1234 contract: roll, pitch, throttle, yaw, optional CH5 ARM.
 * Requires matching FC RX map; changing map requires revalidation. */
typedef struct {
    uint16_t channels[16];
    uint8_t channel_count;
    /* Required FC-side override-channel mask; not transmitted in the MSP
     * frame itself. The historical 2026.6.1 dump names this setting
     * msp_override_channels_mask. This value does not configure or verify
     * the FC, and zero/no send is not a verified release mechanism. */
    uint8_t override_mask;
} MspRcCommand;

/* Pure conversion: no serial access and no global state. */
int msp_control_output_encode(const ControlIntent *intent,
                              const MspControlOutputConfig *config,
                              MspRcCommand *command);

/* Convenience wrapper for the transport layer. Returns 0 on a complete send,
 * negative on validation or transport failure; it normalizes the byte count
 * returned by msp_client_send_rc for use as a FlightRuntime callback.
 * Complete send is not FC acceptance, application, or release confirmation. */
int msp_control_output_send(msp_client_t *client,
                            const ControlIntent *intent,
                            const MspControlOutputConfig *config);

#endif
