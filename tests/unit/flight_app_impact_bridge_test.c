#include "flight_app.h"

#include <assert.h>
#include <stdio.h>

static SafetyRuntimeConfig safety_config(void)
{
    return (SafetyRuntimeConfig){
        .health_policy = {
            .camera = {.max_age_us = 100000},
            .flow = {.max_age_us = 100000},
            .range = {.max_age_us = 100000},
            .attitude = {.max_age_us = 100000},
            .gyro = {.max_age_us = 100000},
            .accel = {.max_age_us = 100000},
            .msp = {.max_age_us = 100000},
        },
        .evidence_policy = {.flow_quality_min = 20,
                            .range_quality_min = 20},
        .attitude_policy = {.max_abs_angle_deg = 8.0f,
                            .max_abs_rate_dps = 30.0f},
        .msp_health = {.timestamp_us = 1,
                       .observed = 1,
                       .valid = 1},
        .airborne = 1,
        .position_hold_available = 1,
    };
}

int main(void)
{
    FlightApp app = {0};
    const SafetyRuntimeConfig config = safety_config();
    assert(flight_app_enable_safety(&app, &config) == 0);
    assert(app.airborne && app.flight_protection_latched);

    FlightImpactObservation observation;
    assert(flight_app_report_impact_event(
               &app, 1, 1, 10, 1, 1, IMPACT_SOURCE_UNKNOWN_EXTERNAL,
               &observation) == 0);
    assert(observation == FLIGHT_IMPACT_OBSERVATION_NEW_LATCH);
    assert(app.safety.pending_impact_source ==
           IMPACT_SOURCE_UNKNOWN_EXTERNAL);

    assert(flight_app_report_impact_event(
               &app, 1, 1, 10, 1, 1, IMPACT_SOURCE_UNKNOWN_EXTERNAL,
               &observation) == 0);
    assert(observation == FLIGHT_IMPACT_OBSERVATION_DUPLICATE);

    assert(flight_app_report_impact_event(
               &app, 1, 1, 10, 1, 2, IMPACT_SOURCE_UNKNOWN_EXTERNAL,
               &observation) == 0);
    assert(observation == FLIGHT_IMPACT_OBSERVATION_UPDATED_LATCH);

    assert(flight_app_report_impact_event(
               &app, 1, 1, 10, 2, 1, IMPACT_SOURCE_DOORFRAME,
               &observation) == 0);
    assert(observation == FLIGHT_IMPACT_OBSERVATION_NEW_LATCH);

    assert(flight_app_report_impact_event(
               &app, 0, 1, 10, 3, 1, IMPACT_SOURCE_DOORFRAME,
               &observation) == 0);
    assert(observation == FLIGHT_IMPACT_OBSERVATION_NONE);

    assert(flight_app_report_impact_event(
               &app, 1, 1, 10, 3, 1, IMPACT_SOURCE_NONE,
               &observation) == -1);

    puts("flight app impact latch bridge and deduplication PASS");
    return 0;
}
