#include "impact_recovery.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    const ImpactRecoveryConfig config = {
        .impact_accel_delta = 2.0f,
        .impact_gyro_delta_dps = 100.0f,
        .recover_angle_deg = 8.0f,
        .recover_rate_dps = 30.0f,
        .brake_time_ms = 100,
        .stable_cycles = 3,
    };
    ImpactRecoveryInput input = {0};
    ImpactRecovery recovery;
    ImpactRecoveryOutput output;

    impact_recovery_init(&recovery);
    impact_recovery_step(&recovery, &config, &input, 0, &output);
    assert(output.state == IMPACT_RECOVERY_APPROACH);

    input.accel_delta = 2.5f;
    input.gyro_delta_dps = 120.0f;
    impact_recovery_step(&recovery, &config, &input, 10, &output);
    assert(output.state == IMPACT_RECOVERY_BRAKE);
    assert(output.cancel_forward && !output.level_attitude);

    input.accel_delta = 0.0f;
    input.gyro_delta_dps = 0.0f;
    impact_recovery_step(&recovery, &config, &input, 110, &output);
    assert(output.state == IMPACT_RECOVERY_ATTITUDE);
    assert(output.cancel_forward && output.level_attitude);

    input.roll_deg = 5.0f;
    input.pitch_deg = -4.0f;
    input.roll_rate_dps = 10.0f;
    input.pitch_rate_dps = -8.0f;
    input.yaw_rate_dps = 12.0f;
    impact_recovery_step(&recovery, &config, &input, 120, &output);
    impact_recovery_step(&recovery, &config, &input, 130, &output);
    impact_recovery_step(&recovery, &config, &input, 140, &output);
    assert(output.state == IMPACT_RECOVERY_POSITION_HOLD);
    assert(output.position_hold && !output.level_attitude);
    puts("impact recovery state transitions PASS");
    return 0;
}
