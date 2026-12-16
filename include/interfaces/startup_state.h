#ifndef LUCKFOX_STARTUP_STATE_H
#define LUCKFOX_STARTUP_STATE_H
#include "target_search.h"

typedef struct { uint64_t hi, lo; } StartupToken;
typedef enum { APP_MODE_OBSERVE, APP_MODE_MIDTERM } AppBootMode;
typedef enum { APP_START_WHEN_READY, APP_START_EXTERNAL } AppStartPolicy;
typedef enum { STARTUP_NOT_STARTED, STARTUP_CONSUMED, STARTUP_COMPLETE, STARTUP_FAILED } StartupRecordStatus;
typedef enum {
    STARTUP_WAIT, STARTUP_COMMITTING, STARTUP_DISPATCHED, STARTUP_CLOSED,
    STARTUP_STORAGE_FAULT, STARTUP_CONFLICT, STARTUP_MODE_DISABLED
} StartupState;
typedef struct {
    uint8_t valid, ready;
    uint64_t timestamp_us, revision, config_version, scene_reference, missing_reasons;
    StartupToken system_boot_id;
    TargetSearchEpoch reserved_epoch;
} StartupReadiness;
typedef struct {
    uint8_t valid, initialize_round, restart_adjudicated, event_ground_confirmed;
    uint64_t permit_id, round_id, issued_us, expires_us, config_version, scene_reference;
    StartupToken boot, process;
    AppBootMode mode;
    unsigned scene;
} StartupPermit;
typedef struct {
    uint8_t valid, airborne_known, airborne;
    uint64_t round_id, source_id, source_session_id, start_id, start_us;
    uint64_t config_version, scene_reference;
    StartupToken boot;
} StartupEvent;
typedef struct {
    uint32_t format_version;
    StartupRecordStatus status;
    uint64_t round_id, config_version, scene_reference, permit_id;
    unsigned scene;
    StartupToken boot, process;
    StartupEvent event;
    TargetSearchEpoch epoch;
} StartupRecord;
typedef struct {
    StartupReadiness readiness;
    StartupPermit permit;
    StartupEvent event;
    TargetSearchEpoch current_epoch;
    uint8_t cancel, exit_requested;
} StartupInput;
typedef struct {
    StartupState state;
    StartupEvent event;
    uint64_t deadline_us;
    uint8_t dispatch, scoring_closed, request_cleanup;
} StartupReport;
/* Public exit permission is independent of task completion and internal owner. */
typedef struct {
    uint8_t valid, allowed, grounded_disarmed_idle, independent_takeover;
    uint64_t timestamp_us, revision;
    StartupToken boot, process;
} ExitReadiness;
#endif
