#ifndef STARTUP_TEST_FIXTURE_H
#define STARTUP_TEST_FIXTURE_H
#include "mission_startup.h"
#include <assert.h>
#include <string.h>
#define ST_TIME(ms) (1000000ULL+(uint64_t)(ms)*1000)
typedef struct { StartupRecord disk, pending; uint64_t job; int submits, result, fail; } MockStore;
/* A mock commit has no file or flight output; completion is a separate event. */
static int mock_submit(void *context, const StartupRecord *r, uint64_t job)
{
    MockStore *m=context; ++m->submits;
    if (m->fail) return -1;
    m->pending=*r;m->job=job;m->result=0;return 0;
}
/* Only the matching job may observe this synthetic durable acknowledgement. */
static int mock_poll(void *context, uint64_t job)
{
    MockStore *m=context;if(job!=m->job)return -1;
    if(m->result==1)m->disk=m->pending;
    return m->result;
}
/* Set up an instance-bound public permission, valid disk record and ground
 * admission. These are test facts, not airframe readiness defaults. */
static void startup_fixture(StartupSession *s, MockStore *m, StartupInput *in,
                             AppBootMode mode, AppStartPolicy policy)
{
    memset(m,0,sizeof(*m));memset(in,0,sizeof(*in));
    StartupConfig c;memset(&c,0,sizeof(c));c.mode=mode;c.policy=policy;c.scene=1;
    c.config_version=1;c.scene_reference=9;c.age_us=200000;c.boot.lo=1;c.process.lo=2;
    m->disk.format_version=1;m->disk.round_id=7;m->disk.config_version=1;
    m->disk.scene_reference=9;m->disk.scene=1;m->disk.boot=c.boot;m->disk.process=c.process;
    StartupStore io={m,mock_submit,mock_poll,NULL};
    assert(mission_startup_init(s,&c,&io,&m->disk,1)==0);
    in->permit.valid=1;in->permit.permit_id=11;in->permit.round_id=7;
    in->permit.issued_us=ST_TIME(0);in->permit.expires_us=ST_TIME(120000);
    in->permit.config_version=1;in->permit.scene_reference=9;in->permit.scene=1;
    in->permit.boot=c.boot;in->permit.process=c.process;in->permit.mode=mode;
    in->readiness.valid=in->readiness.ready=1;in->readiness.timestamp_us=ST_TIME(0);
    in->readiness.revision=1;in->readiness.system_boot_id=c.boot;
    in->readiness.config_version=1;in->readiness.scene_reference=9;
    in->readiness.reserved_epoch.flight=in->readiness.reserved_epoch.mission=in->readiness.reserved_epoch.target=1;
    in->current_epoch=in->readiness.reserved_epoch;
    in->event.valid=in->event.airborne_known=1;in->event.round_id=7;in->event.source_id=33;
    in->event.source_session_id=44;in->event.start_id=55;in->event.start_us=ST_TIME(0);
    in->event.config_version=1;in->event.scene_reference=9;in->event.boot=c.boot;
}
#endif
