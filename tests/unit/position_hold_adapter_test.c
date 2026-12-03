#include "position_hold_adapter.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static SensorSnapshot snapshot(uint64_t now_us)
{
    SensorSnapshot s;
    memset(&s, 0, sizeof(s));
    s.timestamp_us = now_us;
    s.flow.timestamp_us = now_us;
    s.flow.range_timestamp_us = now_us;
    s.flow.flow_delta_us = 20000;
    s.flow.distance_mm = 1000;
    s.flow.flow_quality = 120;
    s.flow.range_quality = 255;
    s.flow.flow_valid = 1;
    s.flow.range_valid = 1;
    s.flight.timestamp_us = now_us;
    s.flight.attitude_valid = 1;
    s.flight.gyro_valid = 1;
    return s;
}

int main(void)
{
    PositionHoldController controller;
    ControlIntent intent;
    position_hold_controller_reset(&controller);

    SensorSnapshot s = snapshot(1000000);
    assert(position_hold_controller_step(&controller, &s, s.timestamp_us, &intent) == 0);
    assert(intent.valid && intent.thrust_valid);
    assert(isfinite(intent.roll_rate_rad_s));
    assert(isfinite(intent.pitch_rate_rad_s));
    assert(isfinite(intent.yaw_rate_rad_s));
    assert(intent.thrust_n > 0.0f);
    assert(position_hold_controller_state(&controller)->active);

    /* A short flow-quality loss keeps the controller alive and bounded. */
    for (uint64_t t = 1020000; t <= 1120000; t += 20000) {
        s = snapshot(t);
        s.flow.flow_quality = 89;
        assert(position_hold_controller_step(&controller, &s, t, &intent) == 0);
        assert(intent.valid && intent.thrust_n > 0.0f);
    }

    /* The original core's independent height-fault path must eventually latch
     * landing instead of silently returning to manual control. */
    for (uint64_t t = 1140000; t <= 2200000; t += 20000) {
        s = snapshot(t);
        s.flow.distance_mm = 79;
        assert(position_hold_controller_step(&controller, &s, t, &intent) == 0);
        assert(intent.valid && intent.thrust_n >= 0.0f);
    }
    assert(position_hold_controller_state(&controller)->landing_active);

    puts("position_hold adapter/core PASS");
    return 0;
}
