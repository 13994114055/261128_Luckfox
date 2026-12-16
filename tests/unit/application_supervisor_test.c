#include "application_supervisor.h"
#include "target_vision_adapter.h"
#include "startup_fixture.h"
#include "target_search_fixture.h"
#include <stdio.h>

typedef struct {
    StartupSession startup;
    MockStore store;
    StartupInput startup_input;
    MidtermAssessment assessment;
    ApplicationSupervisor app;
    TargetVisionAdapter adapter;
    ApplicationInput input;
    ApplicationFault last_fault;
    unsigned order;
    int snapshots, raw, associations, observations, resolves, sends, faults, stops, legacy_tasks;
    int fail_snapshot, fail_sample, send_enabled, fail_send, stop_done;
} Fixture;

/* Sample public facts independently of the sensor read, with current identity. */
static int sample(void *context,uint64_t now,ApplicationInput *out)
{
    Fixture *f=context;if(f->fail_sample)return -1;
    *out=f->input;out->valid=1;out->timestamp_us=now;
    out->boot=f->startup.config.boot;out->process=f->startup.config.process;
    out->startup=f->startup_input;out->startup.readiness.timestamp_us=now;
    out->exit.timestamp_us=now;out->exit.boot=out->boot;out->exit.process=out->process;
    return 0;
}
/* Camera/serial failure cannot prevent the separate session clock from running. */
static int read_snapshot(void *context,SensorSnapshot *s,uint64_t now)
{
    Fixture *f=context;++f->snapshots;f->order=0;
    if(f->fail_snapshot)return -1;
    *s=test_snapshot((unsigned)((now-ST_TIME(0))/1000),0,0);
    s->search.airborne=0;s->search.takeoff_us=0;return 0;
}
/* Seed an unwanted start to prove the mode wrapper filters actual input. */
static int update(void *context,SensorSnapshot *s,uint64_t now)
{
    Fixture *f=context;assert(++f->order==1);
    s->assessment.start_id=999;s->assessment.start_us=now;
    s->assessment.timestamp_us=now;s->assessment.scene_reference=9;
    s->assessment.preflight_ready=s->assessment.scene_ready=s->assessment.power_allows_task=1;
    s->vision_frame.valid=1;s->vision_frame.capture_us=s->camera.timestamp_us;
    s->vision_frame.epoch=s->search.epoch;return 0;
}
/* Synthetic TEST frames cannot be presented as a real LIVE detector. */
static int raw(void *context,SensorSnapshot *s,uint64_t now)
{
    Fixture *f=context;assert(++f->order==2);++f->raw;
    s->raw_vision.state=VISION_OBSERVATION_READY;s->raw_vision.capture_us=now;
    s->raw_vision.source=VISION_SOURCE_TEST;s->raw_vision.new_result=1;return 0;
}
/* The associated observation is built after raw detection and before observe. */
static int adapt(void *context,SensorSnapshot *s,uint64_t now)
{
    Fixture *f=context;assert(++f->order==3);++f->associations;
    return target_vision_adapter_update(&f->adapter,s,now);
}
/* Common observer contains no assessment calls; the supervisor adds them only
 * for MIDTERM. Both raw and search evidence remain independently readable. */
static int observe(void *context,SensorSnapshot *s,uint64_t now)
{
    Fixture *f=context;(void)now;assert(++f->order==4);++f->observations;
    assert(s->raw_vision.state==VISION_OBSERVATION_READY);
    assert(s->vision.processing==TS_VISION_READY);return 0;
}
/* Final policy output is synthetic and invalid unless a send-error test asks
 * for a public-approved test intent. Physical MSP is never linked. */
static int resolve(void *context,const SensorSnapshot *s,const MissionStepOutput *o,
                     uint64_t now,ControlIntent *out)
{
    Fixture *f=context;(void)s;assert(++f->order==5);++f->resolves;
    if(f->startup.config.mode==APP_MODE_OBSERVE)assert(!o->assessment.assessment_id && !o->search_motion.valid);
    if(f->send_enabled){out->valid=1;out->timestamp_us=now;}
    return 0;
}
/* Count only resolved test sends, allowing an ambiguous/partial-send failure. */
static int send_control(void *context,const ControlIntent *out)
{ Fixture *f=context;assert(out->valid);++f->sends;return f->fail_send ? -1 : 0; }
/* Independent public failure handling receives no failed task's raw output. */
static int fault(void *context,const ApplicationFault *e)
{ Fixture *f=context;++f->faults;f->last_fault=*e;return 0; }
/* A pending shutdown keeps the process lock's owner alive until completion. */
static int stop(void *context)
{ Fixture *f=context;++f->stops;return f->stop_done; }
/* A legacy task supplied by another caller must not leak into OBSERVE mode. */
static int unwanted_task(void *context,const SensorSnapshot *s,uint64_t now,MissionStepOutput *out)
{ Fixture *f=context;(void)s;(void)now;(void)out;++f->legacy_tasks;return 0; }

/* Assemble real protocol implementations around test-only public providers. */
static void initialize(Fixture *f,AppBootMode mode,AppStartPolicy policy)
{
    memset(f,0,sizeof(*f));startup_fixture(&f->startup,&f->store,&f->startup_input,mode,policy);
    MidtermAssessmentConfig c;TargetSearchConfig sc=test_config();
    assert(midterm_assessment_config_default(&c,MA_SCENE_ONE,1.5f)==0);
    assert(midterm_assessment_init(&f->assessment,&c,&sc,NULL,NULL)==0);
    assert(target_vision_adapter_init(&f->adapter,200000,NULL,NULL)==0);
    FlightRuntime r;memset(&r,0,sizeof(r));r.sensor_context=r.control_context=f;
    r.read_snapshot=read_snapshot;r.send_control=send_control;
    r.task.context=f;r.task.step=unwanted_task;
    flight_runtime_set_policy(&r,f,update,observe,resolve);
    flight_runtime_set_vision_provider(&r,f,raw);flight_runtime_set_target_vision_adapter(&r,f,adapt);
    ApplicationServices p={f,sample,fault,stop};f->input.normal_available=1;f->input.resume_version=5;
    assert(application_supervisor_init(&f->app,&r,&f->startup,&f->assessment,&p)==0);
}

/* OBSERVE never calls the scoring observer, consumes an event or commits a
 * record, but common observations and final safety policy still run. */
static void test_observe(void)
{
    Fixture f;initialize(&f,APP_MODE_OBSERVE,APP_START_EXTERNAL);MissionStepOutput out;
    assert(application_supervisor_step(&f.app,ST_TIME(0),&out)==0);
    assert(!f.store.submits && !f.startup.event_locked && f.assessment.last_now_us==0);
    assert(f.raw==1 && f.associations==1 && f.observations==1 && f.resolves==1 && !f.legacy_tasks && !f.sends);
}

/* Sensor errors retain the original session deadline and latch normal output
 * off until a newer public permit, even after the next read would succeed. */
static void test_runtime_fault_and_clock(void)
{
    Fixture f;initialize(&f,APP_MODE_MIDTERM,APP_START_WHEN_READY);MissionStepOutput out;
    application_supervisor_step(&f.app,ST_TIME(0),&out);
    f.store.result=1;application_supervisor_step(&f.app,ST_TIME(10),&out);
    assert(f.startup.dispatched && f.assessment.report.assessment_id==7);
    f.fail_snapshot=1;application_supervisor_step(&f.app,ST_TIME(20),&out);
    assert(f.app.fault_latched && f.last_fault.code==-2 && !out.control_valid);
    int reads=f.snapshots;f.fail_snapshot=0;f.input.resume_allowed=1;
    application_supervisor_step(&f.app,ST_TIME(30),&out);assert(f.snapshots==reads);
    application_supervisor_step(&f.app,ST_TIME(60000),&out);
    assert(f.app.startup_report.scoring_closed && f.last_fault.session.scoring_closed);
    assert(f.app.startup_report.deadline_us==ST_TIME(60000));
    ++f.input.resume_version;application_supervisor_step(&f.app,ST_TIME(60010),&out);
    assert(!f.app.fault_latched && f.snapshots==reads+1);
    assert(f.assessment.report.deadline_us==ST_TIME(60000));
}

/* Unready external sessions still close and notify public cleanup before any
 * assessment is dispatched; a later healthy dependency cannot reopen them. */
static void test_unready_expiry(void)
{
    Fixture f;initialize(&f,APP_MODE_MIDTERM,APP_START_EXTERNAL);MissionStepOutput out;
    f.startup_input.readiness.ready=0;
    application_supervisor_step(&f.app,ST_TIME(100),&out);f.store.result=1;
    application_supervisor_step(&f.app,ST_TIME(60000),&out);
    assert(!f.startup.dispatched && f.last_fault.code==-21 && f.last_fault.session.request_cleanup);
    assert(!f.assessment.report.assessment_id);
    f.startup_input.readiness.ready=1;
    application_supervisor_step(&f.app,ST_TIME(60010),&out);assert(!f.startup.dispatched);
}

/* Partial-send failures are not blindly retried; task termination and a signal
 * do not stop services without fresh physical/independent exit proof. */
static void test_send_and_exit(void)
{
    Fixture f;initialize(&f,APP_MODE_OBSERVE,APP_START_EXTERNAL);MissionStepOutput out;
    f.send_enabled=f.fail_send=1;
    application_supervisor_step(&f.app,ST_TIME(0),&out);
    assert(f.sends==1 && f.last_fault.possibly_sent && f.app.fault_latched);
    application_supervisor_request_exit(&f.app);
    application_supervisor_step(&f.app,ST_TIME(10),&out);assert(f.sends==1 && !f.stops);
    f.input.exit.valid=f.input.exit.allowed=1;f.input.exit.revision=1;
    application_supervisor_step(&f.app,ST_TIME(20),&out);assert(!f.stops);
    f.input.exit.grounded_disarmed_idle=1;
    application_supervisor_step(&f.app,ST_TIME(30),&out);assert(f.stops==1 && !f.app.stopped);
    f.stop_done=1;
    assert(application_supervisor_step(&f.app,ST_TIME(40),&out)==1 && f.app.stopped);
}

/* A later revocation prevents an older, still-fresh approval from replaying. */
static void test_permission_replay(void)
{
    Fixture f;initialize(&f,APP_MODE_OBSERVE,APP_START_EXTERNAL);MissionStepOutput out;
    f.fail_snapshot=1;application_supervisor_step(&f.app,ST_TIME(0),&out);
    int reads=f.snapshots;f.fail_snapshot=0;
    f.input.resume_version=7;f.input.resume_allowed=0;
    application_supervisor_step(&f.app,ST_TIME(10),&out);
    f.input.resume_version=6;f.input.resume_allowed=1;
    application_supervisor_step(&f.app,ST_TIME(20),&out);
    assert(f.app.fault_latched && f.snapshots==reads);
    application_supervisor_request_exit(&f.app);
    f.input.exit.valid=1;f.input.exit.revision=3;f.input.exit.allowed=0;
    f.input.exit.grounded_disarmed_idle=1;
    application_supervisor_step(&f.app,ST_TIME(30),&out);
    f.input.exit.revision=2;f.input.exit.allowed=1;
    application_supervisor_step(&f.app,ST_TIME(40),&out);assert(!f.stops);
    f.input.exit.revision=4;f.stop_done=1;
    assert(application_supervisor_step(&f.app,ST_TIME(50),&out)==1);
}

/* Exercise startup/runtime sequencing without devices, telemetry or MSP. */
int main(void)
{
    test_observe();test_runtime_fault_and_clock();test_unready_expiry();test_send_and_exit();test_permission_replay();
    puts("application supervisor: mode isolation, fault latching, independent clock and exit PASS");return 0;
}
