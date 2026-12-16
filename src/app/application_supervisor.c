#include "application_supervisor.h"
#include "target_search_common.h"
#include <string.h>

/* Public context remains authoritative. Only the original dispatched start is
 * injected; OBSERVE clears it and never instantiates a scoring session. */
static int update_context(void *context, SensorSnapshot *s, uint64_t now)
{
    ApplicationSupervisor *a=context;
    if (a->public_runtime.update_context(a->public_runtime.policy_context,s,now)) return -1;
    s->assessment.start_id=s->assessment.start_us=0;
    if (a->startup->config.mode==APP_MODE_MIDTERM && a->startup->dispatched) {
        if (!a->assessment->report.assessment_id &&
            (!ts_epoch_equal(s->search.epoch,a->startup->record.epoch) ||
             s->assessment.scene_reference!=a->startup->config.scene_reference)) return -1;
        s->assessment.start_id=a->startup_report.event.start_id;
        s->assessment.start_us=a->startup_report.event.start_us;
        if (a->startup_report.scoring_closed) s->assessment.cancel=1;
    }
    if (a->startup->config.mode==APP_MODE_OBSERVE) {
        s->search.session_managed=1;s->search.session_enabled=0;s->search.search_allowed=0;
    }
    return 0;
}

/* Resident health is common. Only MIDTERM may invoke the scoring observer. */
static int observe(void *context, SensorSnapshot *s, uint64_t now)
{
    ApplicationSupervisor *a=context;
    if (a->public_runtime.observe(a->public_runtime.policy_context,s,now)) return -1;
    if (a->startup->config.mode==APP_MODE_MIDTERM)
        return midterm_assessment_observe(a->assessment,s,now);
    return 0;
}

/* Actual control always passes the shared final arbiter, in both modes. */
static int resolve(void *context, const SensorSnapshot *s, const MissionStepOutput *o,
                     uint64_t now, ControlIntent *out)
{
    ApplicationSupervisor *a=context;
    return a->public_runtime.resolve_output(a->public_runtime.policy_context,s,o,now,out);
}

/* Bind assembly only. Devices and the unique output service stay public; an
 * incomplete assembly cannot claim an executable startup path. */
int application_supervisor_init(ApplicationSupervisor *a, const FlightRuntime *r,
                                 StartupSession *s, MidtermAssessment *m, const ApplicationServices *p)
{
    if (!a || !r || !s || !s->initialized || !p || !p->sample || !p->fault_step || !p->stop_step ||
        !r->read_snapshot || !r->update_context || !r->observe || !r->resolve_output || !r->send_control ||
        r->observe==midterm_assessment_observe ||
        (s->config.mode==APP_MODE_MIDTERM && (!m || !m->initialized || !r->update_vision || !r->update_target_vision))) return -1;
    memset(a,0,sizeof(*a));a->runtime=a->public_runtime=*r;a->startup=s;a->assessment=m;a->services=*p;
    memset(&a->runtime.task,0,sizeof(a->runtime.task));
    if (s->config.mode==APP_MODE_MIDTERM) a->runtime.task=midterm_assessment_mission_task(m);
    flight_runtime_set_policy(&a->runtime,a,update_context,observe,resolve);
    a->initialized=1;return 0;
}

/* Exit is a persistent request, never a command to close the serial port now. */
void application_supervisor_request_exit(ApplicationSupervisor *a)
{ if (a) a->exit_requested=1; }

/* Faults are latched until an explicit newer public recovery permission. */
static void latch_fault(ApplicationSupervisor *a, int code, uint64_t now)
{
    a->fault.code=code;a->fault.now_us=now;a->fault.possibly_sent=code==-5;
    if (!a->fault_latched) a->blocked_resume=a->resume_seen;
    a->fault_latched=1;
}

/* Unknown current time is explicit to the independent public fault handler. */
void application_supervisor_clock_failed(ApplicationSupervisor *a)
{
    if (!a || !a->initialized) return;
    latch_fault(a,-11,0);a->exit_requested=1;
    a->services.fault_step(a->services.context,&a->fault);
}

/* Exit proof is instance-scoped and source-fresh, and requires physical ground
 * evidence or a verified independent takeover, not a task's FAILED flag. */
static int may_exit(ApplicationSupervisor *a, uint64_t now)
{
    const ExitReadiness *e=&a->input.exit;
    if (!e->valid || !e->revision || e->revision<a->exit_revision ||
        !ts_fresh(e->timestamp_us,now,a->startup->config.age_us) ||
        !startup_token_equal(e->boot,a->startup->config.boot) ||
        !startup_token_equal(e->process,a->startup->config.process)) return 0;
    a->exit_revision=e->revision;
    return e->allowed && (e->grounded_disarmed_idle || e->independent_takeover);
}

/* Never make session progress conditional on camera/runtime success. Every
 * failed runtime tick enters the public fault path without reusing its output. */
int application_supervisor_step(ApplicationSupervisor *a, uint64_t now, MissionStepOutput *out)
{
    if (!a || !a->initialized || !out || !now) return -1;
    mission_step_output_reset(out,now);
    if (a->stopped) return 1;
    memset(&a->input,0,sizeof(a->input));
    int sampled=a->services.sample(a->services.context,now,&a->input)==0 && a->input.valid &&
        ts_fresh(a->input.timestamp_us,now,a->startup->config.age_us) &&
        startup_token_equal(a->input.boot,a->startup->config.boot) &&
        startup_token_equal(a->input.process,a->startup->config.process);
    if (sampled && a->input.resume_version>a->resume_seen) a->resume_seen=a->input.resume_version;
    if (!sampled) { memset(&a->input,0,sizeof(a->input)); latch_fault(a,-20,now); }
    if (a->last_now_us && now<a->last_now_us) latch_fault(a,-11,now);
    a->last_now_us=now;
    if (a->exit_requested) a->input.startup.exit_requested=1;
    if (mission_startup_step(a->startup,&a->input.startup,now,&a->startup_report)) latch_fault(a,-13,now);
    a->fault.session=a->startup_report;
    int startup_cleanup=a->startup_report.request_cleanup && !a->startup->dispatched;
    if (a->fault_latched && sampled && a->input.resume_allowed &&
        a->input.resume_version==a->resume_seen &&
        a->input.resume_version>a->blocked_resume && !a->stopping) a->fault_latched=0;
    int code=0;
    if (!a->stopping && !a->fault_latched && sampled && a->input.normal_available && !startup_cleanup) {
        code=flight_runtime_step(&a->runtime,now,out);
        if (code) { mission_step_output_reset(out,now);latch_fault(a,code,now); }
        else a->fault.last_success_us=now;
    }
    if (a->fault_latched || !sampled || !a->input.normal_available || startup_cleanup) {
        ApplicationFault f=a->fault; f.now_us=now;
        if (!a->fault_latched) { f.code=startup_cleanup ? -21 : -14;f.possibly_sent=0; }
        if (a->services.fault_step(a->services.context,&f)) latch_fault(a,-15,now);
    }
    if (a->exit_requested && sampled && may_exit(a,now)) a->stopping=1;
    if (a->stopping) {
        int stop=a->services.stop_step(a->services.context);
        if (stop>0) { a->stopped=1;return 1; }
        if (stop<0) latch_fault(a,-16,now);
    }
    return 0;
}
