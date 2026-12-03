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
    uint16_t aux3_disarmed_us;
    uint16_t aux3_armed_us;
} FlightArmConfig;

typedef struct {
    uint8_t sensors_ok;
    uint8_t msp_ok;
    uint8_t throttle_low;
    uint8_t manual_stop;
} FlightArmInput;

typedef struct {
    FlightArmState state;
    uint64_t safe_since_us;
    uint8_t arm;
    uint8_t arm_valid;
    uint16_t throttle_us;
    uint16_t aux3_us;
} FlightArmOutput;

typedef struct {
    FlightArmConfig config;
    FlightArmState state;
    uint64_t safe_since_us;
} FlightArmController;

int flight_arm_init(FlightArmController *controller,
                    const FlightArmConfig *config);

int flight_arm_step(FlightArmController *controller,
                    const FlightArmInput *input,
                    uint64_t now_us,
                    FlightArmOutput *output);

/* Copy the safety decision into a control intent without changing attitude
 * commands.  The MSP layer will use the absolute throttle value when valid. */
int flight_arm_apply_output(const FlightArmOutput *output,
                            ControlIntent *intent);

#endif
