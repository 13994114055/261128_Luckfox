#ifndef LUCKFOX_FLIGHT_ARM_H
#define LUCKFOX_FLIGHT_ARM_H

#include <stdint.h>

#include "flight_interfaces.h"

typedef enum {
    FLIGHT_ARM_DISARMED = 0,
    FLIGHT_ARMING_WAIT,
    FLIGHT_ARMED_IDLE,
} FlightArmState;

typedef struct {
    uint64_t arm_hold_us;
    uint16_t throttle_low_us;
    uint16_t aux1_disarmed_us; /* CH5 high, 1700..2100 */
    uint16_t aux1_armed_us;    /* CH5 low, 900..1300 */
} FlightArmConfig;

typedef struct {
    uint8_t sensors_ok;
    uint8_t msp_ok;
    uint8_t throttle_low;
    uint8_t manual_stop; /* Ground stop; FlightApp maps this to landing in flight. */
    /* Must be set by an explicit mission state before its throttle command
     * can pass through while armed. Zero-initialized input keeps throttle low. */
    uint8_t mission_throttle_authorized;
} FlightArmInput;

typedef struct {
    FlightArmState state;
    uint64_t safe_since_us;
    uint8_t arm;
    uint8_t arm_valid;
    uint16_t throttle_us;
    /* When true, flight_arm_apply_output replaces mission throttle with the
     * configured low value. Otherwise the armed mission command is preserved. */
    uint8_t force_low_throttle;
    uint16_t aux1_us;
} FlightArmOutput;

typedef struct {
    FlightArmConfig config;
    FlightArmState state;
    uint64_t safe_since_us;
} FlightArmController;

int flight_arm_init(FlightArmController *controller,
                    const FlightArmConfig *config);

/* Ground arming interlock, NOT an airborne failure policy. FlightApp bypasses
 * this low-throttle/DISARM decision once flight is authorized or observed. */
int flight_arm_step(FlightArmController *controller,
                    const FlightArmInput *input,
                    uint64_t now_us,
                    FlightArmOutput *output);

/* Apply ARM arbitration. Unless mission throttle was explicitly authorized,
 * the configured low throttle is forced; otherwise the mission throttle or
 * thrust is preserved. Attitude commands are never changed. */
int flight_arm_apply_output(const FlightArmOutput *output,
                            ControlIntent *intent);

#endif
