#include "miromsp/msp_control_output.h"

#include <math.h>
#include <string.h>

static int valid_config(const MspControlOutputConfig *config)
{
    if (!config || config->rc_min_us >= config->rc_mid_us ||
        config->rc_mid_us >= config->rc_max_us)
        return 0;
    /* AETR puts throttle before yaw. The old three-channel path cannot
     * express all three axes safely; reject until a partial-mask contract
     * has been verified on this FC. */
    if (!config->include_throttle) return 0;
    if (config->roll_pitch_mode != CONTROL_ROLL_PITCH_RATE &&
        config->roll_pitch_mode != CONTROL_ROLL_PITCH_ANGLE) return 0;
    if (config->roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE) {
        if (config->angle_mapping != MSP_ANGLE_LINEAR_MOCK &&
            config->angle_mapping != MSP_ANGLE_BF_ACTUAL_EXPO0) return 0;
        for (int i = 0; i < 2; ++i)
            if (!isfinite(config->angle_limit_rad[i]) ||
                config->angle_limit_rad[i] <= 0.0f ||
                config->angle_limit_rad[i] >= 1.57079632679f) return 0;
        if (config->angle_mapping == MSP_ANGLE_BF_ACTUAL_EXPO0) {
            const MspActualAngleConfig *a = &config->actual_angle;
            if (config->rc_min_us != 1000 || config->rc_mid_us != 1500 ||
                config->rc_max_us != 2000 || a->deadband != 0) return 0;
            for (int i = 0; i < 2; ++i)
                if (!isfinite(a->center_dps[i]) || a->center_dps[i] <= 0 ||
                    !isfinite(a->max_dps[i]) || a->max_dps[i] < a->center_dps[i] ||
                    !isfinite(a->rate_clip_dps[i]) ||
                    a->rate_clip_dps[i] < a->max_dps[i] || a->expo[i] != 0)
                    return 0;
        }
    }
    for (int i = config->roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE ? 2 : 0;
         i < 3; ++i) {
        if (!isfinite(config->rate_limit_rad_s[i]) ||
            config->rate_limit_rad_s[i] <= 0.0f)
            return 0;
    }
    if (config->include_arm_aux1 && !config->include_throttle)
        return 0;
    if (!config->include_throttle) return 1;
    if (!isfinite(config->thrust_min_n) ||
        !isfinite(config->thrust_max_n)) return 0;
    if (!(config->thrust_min_n < config->thrust_max_n) ||
        config->throttle_min_us >= config->throttle_max_us)
        return 0;
    if (config->hover_anchor_enabled &&
        (!isfinite(config->hover_reference_n) ||
         config->hover_reference_n <= config->thrust_min_n ||
         config->hover_reference_n >= config->thrust_max_n ||
         config->hover_reference_rc <= config->throttle_min_us ||
         config->hover_reference_rc >= config->throttle_max_us)) return 0;
    if (!config->include_arm_aux1) return 1;
    return config->aux1_disarmed_us >= 1700 &&
           config->aux1_disarmed_us <= 2100 &&
           config->aux1_armed_us >= 900 &&
           config->aux1_armed_us <= 1300 &&
           config->aux1_disarmed_us > config->aux1_armed_us;
}

static uint16_t map_rate(float rate, float limit,
                         uint16_t rc_min, uint16_t rc_mid, uint16_t rc_max)
{
    if (rate > limit) rate = limit;
    if (rate < -limit) rate = -limit;
    float normalized = rate / limit;
    float value = (float)rc_mid + normalized *
                  (normalized >= 0.0f ?
                   (float)(rc_max - rc_mid) : (float)(rc_mid - rc_min));
    if (value <= (float)rc_min) return rc_min;
    if (value >= (float)rc_max) return rc_max;
    return (uint16_t)lroundf(value);
}

static uint16_t map_thrust(float thrust, const MspControlOutputConfig *config)
{
    if (thrust <= config->thrust_min_n) return config->throttle_min_us;
    if (config->hover_anchor_enabled) {
        float slope = (float)(config->throttle_max_us - config->throttle_min_us) /
                      (config->thrust_max_n - config->thrust_min_n);
        float value = config->hover_reference_rc +
                      (thrust - config->hover_reference_n) * slope;
        value = fminf(config->throttle_max_us, fmaxf(config->throttle_min_us, value));
        return (uint16_t)lroundf(value);
    }
    if (thrust >= config->thrust_max_n) return config->throttle_max_us;
    float fraction = (thrust - config->thrust_min_n) /
                     (config->thrust_max_n - config->thrust_min_n);
    float value = (float)config->throttle_min_us + fraction *
                  (float)(config->throttle_max_us - config->throttle_min_us);
    return (uint16_t)lroundf(value);
}

static uint16_t map_roll_pitch(float target, int axis,
                               const MspControlOutputConfig *config)
{
    const int angle = config->roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE;
    const float limit = angle ? config->angle_limit_rad[axis]
                              : config->rate_limit_rad_s[axis];
    if (!angle || config->angle_mapping == MSP_ANGLE_LINEAR_MOCK)
        return map_rate(target, limit, config->rc_min_us, config->rc_mid_us,
                         config->rc_max_us);

    /* Static BF ACTUAL/expo=0: r = C*x + (M-C)*x*abs(x),
     * angle/limit = r/M. Use double intermediates and the stable quadratic
     * root to avoid cancellation near zero. Validation ensures C>0, M>=C. */
    const double fraction = fmin(fabs((double)target / limit), 1.0);
    const double c = config->actual_angle.center_dps[axis];
    const double m = config->actual_angle.max_dps[axis];
    const double r = fraction * m;
    const double x = 2.0 * r / (c + sqrt(c * c + 4.0 * (m - c) * r));
    return (uint16_t)lround(1500.0 + copysign(500.0 * x, target));
}

int msp_control_output_encode(const ControlIntent *intent,
                              const MspControlOutputConfig *config,
                              MspRcCommand *command)
{
    if (!intent || !valid_config(config) || !command || !intent->valid)
        return -1;
    if (intent->roll_pitch_mode != config->roll_pitch_mode ||
        !isfinite(intent->yaw_rate_rad_s))
        return -1;
    const int angle = intent->roll_pitch_mode == CONTROL_ROLL_PITCH_ANGLE;
    const float roll = angle ? intent->roll_target_rad : intent->roll_rate_rad_s;
    const float pitch = angle ? intent->pitch_target_rad : intent->pitch_rate_rad_s;
    if (!isfinite(roll) || !isfinite(pitch)) return -1;
    if (config->include_throttle && !intent->throttle_us_valid &&
        (!intent->thrust_valid || !isfinite(intent->thrust_n)))
        return -1;
    if (config->include_arm_aux1 && !intent->arm_valid)
        return -1;

    memset(command, 0, sizeof(*command));
    command->channels[0] = map_roll_pitch(roll, 0, config);
    command->channels[1] = map_roll_pitch(pitch, 1, config);
    command->channels[3] = map_rate(intent->yaw_rate_rad_s,
                                    config->rate_limit_rad_s[2],
                                    config->rc_min_us, config->rc_mid_us,
                                    config->rc_max_us);
    command->channel_count = config->include_throttle ? 4 : 3;
    command->override_mask = config->include_throttle ? 0x0Fu : 0x07u;
    if (config->include_throttle) {
        command->channels[2] = intent->throttle_us_valid
                                   ? intent->throttle_us
                                   : map_thrust(intent->thrust_n, config);
    }
    if (config->include_arm_aux1) {
        /* Emit only through CH5: receiver-owned CH6/CH7 are not sent. */
        command->channels[4] = intent->arm ? config->aux1_armed_us
                                           : config->aux1_disarmed_us;
        command->channel_count = 5;
        command->override_mask = 0x1Fu; /* first four channels + CH5 */
    }
    return 0;
}

int msp_control_output_send(msp_client_t *client,
                            const ControlIntent *intent,
                            const MspControlOutputConfig *config)
{
    MspRcCommand command;
    if (!client || msp_control_output_encode(intent, config, &command) != 0)
        return -1;
    return msp_client_send_rc(client, command.channels,
                              command.channel_count) < 0 ? -1 : 0;
}
