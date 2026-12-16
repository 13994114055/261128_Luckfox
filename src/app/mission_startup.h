#ifndef LUCKFOX_MISSION_STARTUP_H
#define LUCKFOX_MISSION_STARTUP_H
#include "startup_state.h"
/* Store jobs are asynchronous. Poll: 0 pending, 1 success, -1 uncertain/failure.
 * Loading a NOT_STARTED/new-round record is performed only under public permit. */
typedef struct {
    void *context;
    int (*submit)(void *, const StartupRecord *, uint64_t);
    int (*poll)(void *, uint64_t);
    uint64_t (*allocate_job)(void *); /* optional; shared file worker owns ticket space */
} StartupStore;
typedef struct {
    AppBootMode mode;
    AppStartPolicy policy;
    unsigned scene;
    uint64_t config_version, scene_reference, age_us, cleanup_reserve_us;
    StartupToken boot, process;
} StartupConfig;
typedef struct {
    StartupConfig config;
    StartupStore store;
    StartupRecord record;
    StartupReport report;
    uint64_t last_now_us, last_revision, job_id, permit_id;
    uint8_t initialized, record_valid, event_locked, dispatched, fault_latched;
} StartupSession;
int startup_token_equal(StartupToken, StartupToken);
int startup_record_valid(const StartupRecord *);
/* No device access; record_valid=0 blocks starts until an explicitly permitted
 * new NOT_STARTED record has been durably provisioned by the public manager. */
int mission_startup_init(StartupSession *, const StartupConfig *, const StartupStore *, const StartupRecord *, int);
int mission_startup_step(StartupSession *, const StartupInput *, uint64_t, StartupReport *);
#endif
