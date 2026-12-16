#ifndef LUCKFOX_FLIGHT_PLATFORM_H
#define LUCKFOX_FLIGHT_PLATFORM_H
#include "application_supervisor.h"
/* Board integration supplies this assembly without opening devices in bind.
 * sample incrementally initializes/observes dependencies without blocking the
 * event clock. It may attach its own event receiver and public round manager. */
typedef struct {
    FlightRuntime runtime;
    ApplicationServices services;
    StartupConfig startup;
    MidtermAssessmentConfig assessment;
    TargetSearchConfig search;
} FlightPlatform;
int flight_platform_bind(FlightPlatform *);
#endif
