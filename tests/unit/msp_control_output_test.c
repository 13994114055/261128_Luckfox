#include "miromsp/msp_control_output.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MspControlOutputConfig config(int include_throttle)
{
    MspControlOutputConfig c;
    memset(&c, 0, sizeof(c));
    c.rc_min_us = 1000;
    c.rc_mid_us = 1500;
    c.rc_max_us = 2000;
    c.rate_limit_rad_s[0] = 2.0f;
    c.rate_limit_rad_s[1] = 2.0f;
    c.rate_limit_rad_s[2] = 4.0f;
    c.include_throttle = (uint8_t)include_throttle;
    c.thrust_min_n = 0.0f;
    c.thrust_max_n = 4.0f;
    c.throttle_min_us = 1100;
    c.throttle_max_us = 1900;
    return c;
}

int main(void)
{
    ControlIntent intent;
    MspRcCommand command;
    MspControlOutputConfig c = config(0);
    memset(&intent, 0, sizeof(intent));
    intent.valid = 1;

    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channel_count == 3 && command.override_mask == 0x07);
    assert(command.channels[0] == 1500 && command.channels[1] == 1500);

    intent.roll_rate_rad_s = 3.0f;
    intent.pitch_rate_rad_s = -3.0f;
    intent.yaw_rate_rad_s = 8.0f;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channels[0] == 2000);
    assert(command.channels[1] == 1000);
    assert(command.channels[2] == 2000);

    c = config(1);
    intent.thrust_valid = 1;
    intent.thrust_n = 2.0f;
    assert(msp_control_output_encode(&intent, &c, &command) == 0);
    assert(command.channel_count == 4 && command.override_mask == 0x0F);
    assert(command.channels[3] == 1500);

    intent.thrust_valid = 0;
    assert(msp_control_output_encode(&intent, &c, &command) != 0);
    intent.thrust_valid = 1;
    intent.roll_rate_rad_s = NAN;
    assert(msp_control_output_encode(&intent, &c, &command) != 0);

    puts("MSP control output mapping and takeover mask PASS");
    return 0;
}
