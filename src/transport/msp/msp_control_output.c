#include "miromsp/msp_control_output.h"

#include <math.h>
#include <string.h>

static int valid_config(const MspControlOutputConfig *config)
{
    if (!config || config->rc_min_us >= config->rc_mid_us ||
        config->rc_mid_us >= config->rc_max_us)
        return 0;
    for (int i = 0; i < 3; ++i) {
        if (!isfinite(config->rate_limit_rad_s[i]) ||
            config->rate_limit_rad_s[i] <= 0.0f)
            return 0;
    }
    if (!config->include_throttle) return 1;
    return isfinite(config->thrust_min_n) &&
           isfinite(config->thrust_max_n) &&
           config->thrust_min_n < config->thrust_max_n &&
           config->throttle_min_us < config->throttle_max_us;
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
    if (thrust >= config->thrust_max_n) return config->throttle_max_us;
    float fraction = (thrust - config->thrust_min_n) /
                     (config->thrust_max_n - config->thrust_min_n);
    float value = (float)config->throttle_min_us + fraction *
                  (float)(config->throttle_max_us - config->throttle_min_us);
    return (uint16_t)lroundf(value);
}

int msp_control_output_encode(const ControlIntent *intent,
                              const MspControlOutputConfig *config,
                              MspRcCommand *command)
{
    if (!intent || !valid_config(config) || !command || !intent->valid)
        return -1;
    if (!isfinite(intent->roll_rate_rad_s) ||
        !isfinite(intent->pitch_rate_rad_s) ||
        !isfinite(intent->yaw_rate_rad_s))
        return -1;
    if (config->include_throttle &&
        (!intent->thrust_valid || !isfinite(intent->thrust_n)))
        return -1;

    memset(command, 0, sizeof(*command));
    command->channels[0] = map_rate(intent->roll_rate_rad_s,
                                    config->rate_limit_rad_s[0],
                                    config->rc_min_us, config->rc_mid_us,
                                    config->rc_max_us);
    command->channels[1] = map_rate(intent->pitch_rate_rad_s,
                                    config->rate_limit_rad_s[1],
                                    config->rc_min_us, config->rc_mid_us,
                                    config->rc_max_us);
    command->channels[2] = map_rate(intent->yaw_rate_rad_s,
                                    config->rate_limit_rad_s[2],
                                    config->rc_min_us, config->rc_mid_us,
                                    config->rc_max_us);
    command->channel_count = config->include_throttle ? 4 : 3;
    command->override_mask = config->include_throttle ? 0x0Fu : 0x07u;
    if (config->include_throttle)
        command->channels[3] = map_thrust(intent->thrust_n, config);
    return 0;
}

int msp_control_output_send(msp_client_t *client,
                            const ControlIntent *intent,
                            const MspControlOutputConfig *config)
{
    MspRcCommand command;
    if (!client || msp_control_output_encode(intent, config, &command) != 0)
        return -1;
    return msp_client_send_rc(client, command.channels, command.channel_count);
}
