#include "flight_arm.h"

#include <string.h>

static int config_valid(const FlightArmConfig *config)
{
    return config && config->arm_hold_us > 0 &&
           config->throttle_low_us >= 900 &&
           config->throttle_low_us <= 1100 &&
           config->aux1_disarmed_us >= 1700 &&
           config->aux1_disarmed_us <= 2100 &&
           config->aux1_armed_us >= 900 &&
           config->aux1_armed_us <= 1300;
}

static int safe_to_arm(const FlightArmInput *input)
{
    return input && input->sensors_ok && input->msp_ok &&
           input->throttle_low && !input->manual_stop;
}

static void output_for_state(const FlightArmController *controller,
                             const FlightArmInput *input,
                             FlightArmOutput *output)
{
    memset(output, 0, sizeof(*output));
    output->state = controller->state;
    output->safe_since_us = controller->safe_since_us;
    output->arm_valid = 1;
    output->throttle_us = controller->config.throttle_low_us;
    output->force_low_throttle = 1;
    output->aux1_us = controller->config.aux1_disarmed_us;
    if (controller->state == FLIGHT_ARMED_IDLE) {
        output->arm = 1;
        output->aux1_us = controller->config.aux1_armed_us;
        if (input && input->mission_throttle_authorized)
            output->force_low_throttle = 0;
    }
}

int flight_arm_init(FlightArmController *controller,
                    const FlightArmConfig *config)
{
    if (!controller || !config_valid(config)) return -1;
    memset(controller, 0, sizeof(*controller));
    controller->config = *config;
    controller->state = FLIGHT_ARM_DISARMED;
    return 0;
}

int flight_arm_step(FlightArmController *controller,
                    const FlightArmInput *input,
                    uint64_t now_us,
                    FlightArmOutput *output)
{
    if (!controller || !input || !output) return -1;

    if (!safe_to_arm(input)) {
        controller->state = FLIGHT_ARM_DISARMED;
        controller->safe_since_us = 0;
        output_for_state(controller, input, output);
        return 0;
    }

    if (controller->state == FLIGHT_ARM_DISARMED) {
        controller->state = FLIGHT_ARMING_WAIT;
        controller->safe_since_us = now_us;
    }

    if (controller->state == FLIGHT_ARMING_WAIT &&
        now_us >= controller->safe_since_us &&
        now_us - controller->safe_since_us >= controller->config.arm_hold_us)
        controller->state = FLIGHT_ARMED_IDLE;

    output_for_state(controller, input, output);
    return 0;
}

int flight_arm_apply_output(const FlightArmOutput *output,
                            ControlIntent *intent)
{
    if (!output || !intent || !output->arm_valid) return -1;
    intent->arm = output->arm;
    intent->arm_valid = 1;
    if (output->force_low_throttle) {
        intent->throttle_us = output->throttle_us;
        intent->throttle_us_valid = 1;
        intent->thrust_valid = 0;
    }
    return 0;
}
