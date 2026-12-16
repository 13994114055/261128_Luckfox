#ifndef LUCKFOX_APPLICATION_SUPERVISOR_H
#define LUCKFOX_APPLICATION_SUPERVISOR_H
#include "flight_runtime.h"
#include "mission_startup.h"
#include "midterm_assessment.h"
typedef struct {
    int code;
    uint64_t now_us, last_success_us;
    uint8_t possibly_sent;
    StartupReport session;
} ApplicationFault;
typedef struct {
    uint8_t valid, normal_available, resume_allowed;
    uint64_t timestamp_us, resume_version;
    StartupToken boot, process;
    StartupInput startup;
    ExitReadiness exit;
} ApplicationInput;
/* These callbacks belong to the shared public integration. sample/initializers
 * must be nonblocking; fault uses the same sole output service as the runtime. */
typedef struct {
    void *context;
    int (*sample)(void *, uint64_t, ApplicationInput *);
    int (*fault_step)(void *, const ApplicationFault *);
    int (*stop_step)(void *); /* 0 pending, 1 all workers/devices stopped, -1 failure */
} ApplicationServices;
typedef struct {
    FlightRuntime runtime, public_runtime;
    StartupSession *startup;
    MidtermAssessment *assessment;
    ApplicationServices services;
    ApplicationInput input;
    StartupReport startup_report;
    ApplicationFault fault;
    uint64_t last_now_us, blocked_resume, exit_revision, resume_seen;
    uint8_t fault_latched, exit_requested, stopping, stopped, initialized;
} ApplicationSupervisor;
/* The caller holds the process lock before any device initialization. Public
 * observe must contain health observation only, not the assessment observer. */
int application_supervisor_init(ApplicationSupervisor *, const FlightRuntime *,
                                 StartupSession *, MidtermAssessment *, const ApplicationServices *);
void application_supervisor_request_exit(ApplicationSupervisor *);
void application_supervisor_clock_failed(ApplicationSupervisor *);
/* Startup clock and public fault handling remain active after runtime failure. */
int application_supervisor_step(ApplicationSupervisor *, uint64_t, MissionStepOutput *);
#endif
