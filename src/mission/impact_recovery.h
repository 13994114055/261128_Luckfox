#ifndef LUCKFOX_IMPACT_RECOVERY_H
#define LUCKFOX_IMPACT_RECOVERY_H

typedef enum {
    IMPACT_RECOVERY_APPROACH = 0,
    IMPACT_RECOVERY_BRAKE,
    IMPACT_RECOVERY_ATTITUDE,
    IMPACT_RECOVERY_POSITION_HOLD,
} ImpactRecoveryState;

typedef struct {
    float impact_accel_delta;
    float impact_gyro_delta_dps;
    float recover_angle_deg;
    float recover_rate_dps;
    unsigned brake_time_ms;
    unsigned stable_cycles;
} ImpactRecoveryConfig;

typedef struct {
    float accel_delta;
    float gyro_delta_dps;
    float roll_deg;
    float pitch_deg;
    float roll_rate_dps;
    float pitch_rate_dps;
    float yaw_rate_dps;
} ImpactRecoveryInput;

typedef struct {
    ImpactRecoveryState state;
    unsigned long long state_since_ms;
    unsigned stable_cycles;
} ImpactRecovery;

typedef struct {
    ImpactRecoveryState state;
    int cancel_forward;
    int level_attitude;
    int position_hold;
} ImpactRecoveryOutput;

void impact_recovery_init(ImpactRecovery *recovery);
void impact_recovery_step(ImpactRecovery *recovery,
                          const ImpactRecoveryConfig *config,
                          const ImpactRecoveryInput *input,
                          unsigned long long now_ms,
                          ImpactRecoveryOutput *output);

#endif
