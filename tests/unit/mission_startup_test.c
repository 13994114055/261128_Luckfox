#include "startup_fixture.h"
#include "startup_store_file.h"
#include <stdio.h>

/* Automatic publication waits for durability and rechecks current conditions. */
static void test_auto(void)
{
    StartupSession s;MockStore m;StartupInput in;StartupReport out;
    startup_fixture(&s,&m,&in,APP_MODE_MIDTERM,APP_START_WHEN_READY);
    mission_startup_step(&s,&in,ST_TIME(0),&out);
    assert(out.state==STARTUP_COMMITTING && !out.dispatch && m.submits==1);
    in.readiness.ready=0;m.result=1;
    mission_startup_step(&s,&in,ST_TIME(10),&out);assert(!out.dispatch);
    in.readiness.ready=1;in.readiness.timestamp_us=ST_TIME(20);
    mission_startup_step(&s,&in,ST_TIME(20),&out);
    assert(out.dispatch && out.event.start_id==7 && out.event.start_us==ST_TIME(0));
    mission_startup_step(&s,&in,ST_TIME(30),&out);assert(!out.dispatch && m.submits==1);
    in.cancel=1;mission_startup_step(&s,&in,ST_TIME(40),&out);assert(out.scoring_closed);
    in.cancel=0;mission_startup_step(&s,&in,ST_TIME(50),&out);assert(!out.dispatch);
}

/* External time starts before flight readiness/epoch; late preallocation needs
 * its own durable update, without replacing the authoritative event number. */
static void test_external(void)
{
    StartupSession s;MockStore m;StartupInput in;StartupReport out;
    startup_fixture(&s,&m,&in,APP_MODE_MIDTERM,APP_START_EXTERNAL);
    in.readiness.ready=0;memset(&in.readiness.reserved_epoch,0,sizeof(in.readiness.reserved_epoch));
    mission_startup_step(&s,&in,ST_TIME(100),&out);
    assert(s.event_locked && out.deadline_us==ST_TIME(60000) && m.submits==1);
    m.result=1;mission_startup_step(&s,&in,ST_TIME(200),&out);assert(!out.dispatch);
    in.readiness.ready=1;in.readiness.timestamp_us=ST_TIME(500);in.readiness.reserved_epoch=in.current_epoch;
    mission_startup_step(&s,&in,ST_TIME(500),&out);assert(m.submits==2 && !out.dispatch);
    m.result=1;in.readiness.timestamp_us=ST_TIME(600);
    mission_startup_step(&s,&in,ST_TIME(600),&out);
    assert(out.dispatch && out.event.start_id==55 && out.event.start_us==ST_TIME(0));
    ++in.event.start_id;mission_startup_step(&s,&in,ST_TIME(610),&out);
    assert(out.state==STARTUP_CONFLICT && !out.dispatch);
}

/* Timeout/cancellation is independent of stuck writes, absent frames and
 * readiness. Neither a later healthy store nor a repeated event reopens it. */
static void test_deadlines_and_faults(void)
{
    for(unsigned variant=0;variant<4;++variant){
        StartupSession s;MockStore m;StartupInput in;StartupReport out;
        startup_fixture(&s,&m,&in,APP_MODE_MIDTERM,APP_START_EXTERNAL);
        in.readiness.ready=0;
        if(variant==1)m.fail=1;
        if(variant==2)s.record_valid=0;
        if(variant==3)in.event.airborne=1;
        mission_startup_step(&s,&in,ST_TIME(0),&out);
        assert(s.event_locked && !out.dispatch);
        mission_startup_step(&s,&in,ST_TIME(60000),&out);assert(out.scoring_closed);
        in.readiness.ready=1;in.readiness.timestamp_us=ST_TIME(60001);m.result=1;m.fail=0;
        mission_startup_step(&s,&in,ST_TIME(60001),&out);assert(!out.dispatch);
    }
}

/* New process identity cannot use an unexpired old permit, including a crash
 * before START_CONSUMED reached disk. Ground readiness is not reauthorization. */
static void test_restart_and_modes(void)
{
    StartupSession s;MockStore m;StartupInput in;StartupReport out;
    startup_fixture(&s,&m,&in,APP_MODE_MIDTERM,APP_START_WHEN_READY);
    s.config.process.lo=3;
    mission_startup_step(&s,&in,ST_TIME(0),&out);assert(!s.event_locked);
    in.permit.process=s.config.process;
    mission_startup_step(&s,&in,ST_TIME(10),&out);assert(!s.event_locked);
    in.permit.restart_adjudicated=1;
    mission_startup_step(&s,&in,ST_TIME(20),&out);assert(s.event_locked && m.submits==1);
    StartupSession restored;
    assert(mission_startup_init(&restored,&s.config,&s.store,&s.record,1)==0);
    mission_startup_step(&restored,&in,ST_TIME(30),&out);assert(out.scoring_closed && !out.dispatch);
    startup_fixture(&s,&m,&in,APP_MODE_OBSERVE,APP_START_EXTERNAL);
    mission_startup_step(&s,&in,ST_TIME(0),&out);
    assert(out.state==STARTUP_MODE_DISABLED && !s.event_locked && !m.submits);
    assert(s.record.status==STARTUP_NOT_STARTED);
}

/* New revisions do not make mismatched frames/epochs or unknown event-time
 * airborne state acceptable. The original clock remains the dispatch cap. */
static void test_admission_and_wire(void)
{
    StartupSession s;MockStore m;StartupInput in;StartupReport out;
    startup_fixture(&s,&m,&in,APP_MODE_MIDTERM,APP_START_EXTERNAL);
    in.event.airborne_known=0;
    mission_startup_step(&s,&in,ST_TIME(0),&out);m.result=1;
    mission_startup_step(&s,&in,ST_TIME(10),&out);assert(!out.dispatch);
    in.permit.event_ground_confirmed=1;
    ++in.current_epoch.target;
    mission_startup_step(&s,&in,ST_TIME(20),&out);assert(!out.dispatch);
    --in.current_epoch.target;
    mission_startup_step(&s,&in,ST_TIME(30),&out);assert(out.dispatch);
    unsigned char b[STARTUP_RECORD_BYTES];StartupRecord decoded;
    assert(startup_record_encode(&s.record,b)==0);
    assert(startup_record_decode(b,&decoded)==0 && decoded.event.start_id==55);
    b[50]^=1;assert(startup_record_decode(b,&decoded)==-1);
}

/* Run clock, publication, crash and wire-format contracts without file I/O. */
int main(void)
{
    test_auto();test_external();test_deadlines_and_faults();test_restart_and_modes();test_admission_and_wire();
    puts("startup: once-only dispatch, external clock, durable jobs, identity and CRC PASS");return 0;
}
