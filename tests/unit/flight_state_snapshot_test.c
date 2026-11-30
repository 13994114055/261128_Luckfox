#include "flight_state.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static msp_snapshot_t sample(uint32_t fc, uint64_t host, float rate)
{
    msp_snapshot_t s;
    memset(&s, 0, sizeof(s));
    s.valid = 1;
    s.fc_time_us = fc;
    s.received_us = host;
    s.attitude_age_us = 2000;
    s.gyro_age_us = 3000;
    s.gyro_rad_s[0] = rate;
    return s;
}

int main(void)
{
    FlightState state;
    memset(&state, 0, sizeof(state));
    msp_snapshot_t a = sample(100000, 5000000, 0.1f);
    msp_snapshot_t b = sample(110000, 5017000, 0.2f);
    assert(flight_state_from_snapshot(&a, &state) == 0);
    assert(flight_state_from_snapshot(&b, &state) == 0);
    assert(state.gyro_history_count == 2);
    assert(state.gyro_history[1].timestamp_us - state.gyro_history[0].timestamp_us == 10000);
    assert(state.gyro_valid && state.attitude_valid);
    puts("flight snapshot history timing PASS");
    return 0;
}
