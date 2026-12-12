#include "impact_recovery.h"
#include "attitude_health.h"

#include <math.h>
#include <string.h>

static int impact_detected(const ImpactRecoveryConfig *config,
                           const ImpactRecoveryInput *input)
{
    return input->accel_delta >= config->impact_accel_delta &&
           input->gyro_delta_dps >= config->impact_gyro_delta_dps;
}

void impact_recovery_init(ImpactRecovery *recovery)
{
    memset(recovery, 0, sizeof(*recovery));
    recovery->state = IMPACT_RECOVERY_APPROACH;
}

void impact_recovery_step(ImpactRecovery *recovery,
                          const ImpactRecoveryConfig *config,
                          const ImpactRecoveryInput *input,
                          unsigned long long now_ms,
                          ImpactRecoveryOutput *output)
{
    memset(output, 0, sizeof(*output));

    if (recovery->state == IMPACT_RECOVERY_APPROACH &&
        impact_detected(config, input)) {
        recovery->state = IMPACT_RECOVERY_BRAKE;
        recovery->state_since_ms = now_ms;
        recovery->stable_cycles = 0;
    } else if (recovery->state == IMPACT_RECOVERY_BRAKE &&
               now_ms - recovery->state_since_ms >= config->brake_time_ms) {
        recovery->state = IMPACT_RECOVERY_ATTITUDE;
        recovery->state_since_ms = now_ms;
    } else if (recovery->state == IMPACT_RECOVERY_ATTITUDE) {
        const AttitudeHealthInput attitude = {
            .roll_deg = input->roll_deg,
            .pitch_deg = input->pitch_deg,
            .yaw_rate_dps = input->yaw_rate_dps,
            .roll_rate_dps = input->roll_rate_dps,
            .pitch_rate_dps = input->pitch_rate_dps,
            .valid = 1,
        };
        const AttitudeHealthPolicy policy = {
            .max_abs_angle_deg = config->recover_angle_deg,
            .max_abs_rate_dps = config->recover_rate_dps,
        };
        uint8_t stable = 0;
        (void)attitude_health_is_stable(&attitude, &policy,
                                        policy.max_abs_rate_dps, &stable);
        if (stable)
            recovery->stable_cycles++;
        else
            recovery->stable_cycles = 0;
        if (recovery->stable_cycles >= config->stable_cycles)
            recovery->state = IMPACT_RECOVERY_POSITION_HOLD;
    }

    output->state = recovery->state;
    output->cancel_forward = recovery->state == IMPACT_RECOVERY_BRAKE ||
                             recovery->state == IMPACT_RECOVERY_ATTITUDE;
    output->level_attitude = recovery->state == IMPACT_RECOVERY_ATTITUDE;
    output->position_hold = recovery->state == IMPACT_RECOVERY_POSITION_HOLD;
}
