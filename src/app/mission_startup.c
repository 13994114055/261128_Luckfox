#include "mission_startup.h"
#include "target_search_common.h"
#include <stdint.h>
#include <string.h>

/* Exact boot/process identities are distinct from PID and from epoch counters. */
int startup_token_equal(StartupToken a, StartupToken b) { return a.hi==b.hi && a.lo==b.lo; }
/* Zero is reserved for unknown identity. */
static int token_valid(StartupToken t) { return t.hi || t.lo; }
/* Reject uncertain records before any generated event or time comparison. */
int startup_record_valid(const StartupRecord *r)
{
    return r && r->format_version==1 && r->round_id && r->config_version && r->scene_reference &&
        (r->scene==1 || r->scene==2) && r->status<=STARTUP_FAILED && token_valid(r->boot) && token_valid(r->process) &&
        (r->status==STARTUP_NOT_STARTED || (r->permit_id && r->event.valid && r->event.start_id &&
         r->event.round_id==r->round_id && r->event.config_version==r->config_version &&
         r->event.scene_reference==r->scene_reference && startup_token_equal(r->event.boot,r->boot) &&
         r->event.start_us && r->event.source_id && r->event.source_session_id));
}
/* A mode instance consumes at most one event; restarting never reconstructs an
 * active assessment from a persisted timestamp. Missing storage stays blocked. */
int mission_startup_init(StartupSession *s, const StartupConfig *c, const StartupStore *io,
                         const StartupRecord *r, int valid)
{
    if (!s || !c || !io || !io->submit || !io->poll || c->mode>APP_MODE_MIDTERM ||
        c->policy>APP_START_EXTERNAL || (c->scene!=1 && c->scene!=2) || !c->age_us ||
        !c->config_version || !c->scene_reference || !token_valid(c->boot) || !token_valid(c->process) ||
        c->cleanup_reserve_us>=60000000ULL) return -1;
    memset(s,0,sizeof(*s)); s->config=*c; s->store=*io; s->initialized=1;
    if (r) s->record=*r;
    s->record_valid=valid && startup_record_valid(r) && r->scene==c->scene &&
        r->config_version==c->config_version && r->scene_reference==c->scene_reference;
    s->report.state=c->mode==APP_MODE_OBSERVE ? STARTUP_MODE_DISABLED : STARTUP_WAIT;
    if (c->mode==APP_MODE_MIDTERM && s->record_valid && r->status!=STARTUP_NOT_STARTED) {
        s->report.state=STARTUP_CLOSED; s->report.scoring_closed=1; s->report.request_cleanup=1;
    }
    return 0;
}
/* Public permission is instance-bound; a fresh readiness result cannot replace
 * a new process's explicit restart adjudication for a NOT_STARTED disk record. */
static int permit_scope(const StartupSession *s, const StartupPermit *p, uint64_t now)
{
    const StartupConfig *c=&s->config;
    return p->valid && p->permit_id && p->round_id &&
        p->mode==c->mode && p->scene==c->scene && p->config_version==c->config_version &&
        p->scene_reference==c->scene_reference && p->issued_us && p->issued_us<=now && now<p->expires_us &&
        startup_token_equal(p->boot,c->boot) && startup_token_equal(p->process,c->process);
}
/* Disk record and restart adjudication are independent of event-source validity. */
static int permit_ready(const StartupSession *s, const StartupPermit *p, uint64_t now)
{
    return permit_scope(s,p,now) && s->record_valid && p->round_id==s->record.round_id &&
        (startup_token_equal(s->record.boot,s->config.boot) && startup_token_equal(s->record.process,s->config.process) ? 1 : p->restart_adjudicated);
}
/* Epoch preallocation admits preflight only; it never fabricates takeoff time. */
static int readiness(const StartupSession *s, const StartupInput *in, uint64_t now)
{
    const StartupReadiness *r=&in->readiness;
    return r->valid && r->ready && !r->missing_reasons && r->revision &&
        r->revision>=s->last_revision && ts_fresh(r->timestamp_us,now,s->config.age_us) &&
        startup_token_equal(r->system_boot_id,s->config.boot) &&
        r->config_version==s->config.config_version && r->scene_reference==s->config.scene_reference &&
        r->reserved_epoch.flight && r->reserved_epoch.mission && r->reserved_epoch.target &&
        ts_epoch_equal(r->reserved_epoch,in->current_epoch);
}
/* Compare the entire immutable event so a duplicate cannot change its clock. */
static int same_event(const StartupEvent *a, const StartupEvent *b)
{
    return a->round_id==b->round_id && a->source_id==b->source_id &&
        a->source_session_id==b->source_session_id && a->start_id==b->start_id &&
        a->start_us==b->start_us && a->config_version==b->config_version &&
        a->scene_reference==b->scene_reference && startup_token_equal(a->boot,b->boot);
}
/* Closing scoring does not stop independent public recovery or its clock. */
static void close_session(StartupSession *s, StartupState state)
{
    s->report.state=state; s->report.scoring_closed=1; s->report.request_cleanup=1;
}
/* Independent of camera reads, this clock runs before task dispatch and store
 * completion. Publication requires durable commit and fresh current admission. */
int mission_startup_step(StartupSession *s, const StartupInput *in, uint64_t now, StartupReport *out)
{
    if (!s || !s->initialized || !in || !out || !now) return -1;
    s->report.dispatch=0;
    if (s->config.mode==APP_MODE_OBSERVE) { *out=s->report; return 0; }
    if (s->last_now_us && now<s->last_now_us) { close_session(s,STARTUP_CLOSED); goto done; }
    s->last_now_us=now;
    if (in->readiness.revision>s->last_revision && in->readiness.valid &&
        ts_fresh(in->readiness.timestamp_us,now,s->config.age_us) &&
        startup_token_equal(in->readiness.system_boot_id,s->config.boot))
        s->last_revision=in->readiness.revision;
    if (in->cancel || in->exit_requested) { close_session(s,STARTUP_CLOSED); goto done; }
    if (s->report.scoring_closed) goto done;
    if (s->event_locked && s->config.policy==APP_START_EXTERNAL && in->event.valid &&
        !same_event(&s->report.event,&in->event)) { close_session(s,STARTUP_CONFLICT); goto done; }
    if (!s->event_locked) {
        if (s->config.policy==APP_START_WHEN_READY &&
            (!permit_ready(s,&in->permit,now) || s->record.status!=STARTUP_NOT_STARTED)) goto done;
        if (s->config.policy==APP_START_EXTERNAL && !permit_scope(s,&in->permit,now)) goto done;
        StartupEvent e; memset(&e,0,sizeof(e));
        if (s->config.policy==APP_START_EXTERNAL) {
            e=in->event;
            if (!e.valid || !e.source_id || !e.source_session_id || !e.start_id || !e.start_us || e.start_us>now ||
                e.round_id!=in->permit.round_id || e.config_version!=s->config.config_version ||
                e.scene_reference!=s->config.scene_reference || !startup_token_equal(e.boot,s->config.boot)) goto done;
        } else {
            if (!readiness(s,in,now)) goto done;
            e.valid=1; e.round_id=e.start_id=in->permit.round_id;
            e.airborne_known=1;
            e.source_id=1; e.source_session_id=s->config.process.lo ? s->config.process.lo : s->config.process.hi;
            e.start_us=now; e.config_version=s->config.config_version;
            e.scene_reference=s->config.scene_reference; e.boot=s->config.boot;
        }
        if (e.start_us>UINT64_MAX-60000000ULL) { close_session(s,STARTUP_CONFLICT); goto done; }
        s->event_locked=1; s->permit_id=in->permit.permit_id;
        s->report.event=e; s->report.deadline_us=e.start_us+60000000ULL;
        if (!permit_ready(s,&in->permit,now) || s->record.status!=STARTUP_NOT_STARTED) {
            close_session(s,STARTUP_STORAGE_FAULT);goto done;
        }
        if (e.airborne_known && e.airborne) { close_session(s,STARTUP_CLOSED); goto done; }
        s->record.status=STARTUP_CONSUMED; s->record.event=e; s->record.permit_id=s->permit_id;
        s->record.boot=s->config.boot; s->record.process=s->config.process;
        memset(&s->record.epoch,0,sizeof(s->record.epoch));
        if (readiness(s,in,now)) s->record.epoch=in->readiness.reserved_epoch;
        s->job_id=s->store.allocate_job ? s->store.allocate_job(s->store.context) : 1;
        if (!s->job_id) { close_session(s,STARTUP_STORAGE_FAULT);goto done; }
        if (s->store.submit(s->store.context,&s->record,s->job_id)) {
            s->fault_latched=1; close_session(s,STARTUP_STORAGE_FAULT); goto done;
        }
        s->report.state=STARTUP_COMMITTING;
    }
    if (now>=s->report.deadline_us || s->report.deadline_us-now<=s->config.cleanup_reserve_us) {
        close_session(s,STARTUP_CLOSED); goto done;
    }
    if (s->report.state==STARTUP_COMMITTING) {
        int result=s->store.poll(s->store.context,s->job_id);
        if (result<0) { s->fault_latched=1; close_session(s,STARTUP_STORAGE_FAULT); goto done; }
        if (!result) goto done;
        s->report.state=STARTUP_WAIT;
    }
    if (!s->dispatched && permit_ready(s,&in->permit,now) && in->permit.permit_id==s->permit_id &&
        readiness(s,in,now) &&
        (s->report.event.airborne_known || in->permit.event_ground_confirmed)) {
        if (!ts_epoch_equal(s->record.epoch,in->readiness.reserved_epoch)) {
            s->record.epoch=in->readiness.reserved_epoch;
            s->job_id=s->store.allocate_job ? s->store.allocate_job(s->store.context) : s->job_id+1;
            if (!s->job_id || s->store.submit(s->store.context,&s->record,s->job_id))
                close_session(s,STARTUP_STORAGE_FAULT);
            else s->report.state=STARTUP_COMMITTING;
            goto done;
        }
        s->dispatched=1; s->report.dispatch=1; s->report.state=STARTUP_DISPATCHED;
    }
done:
    *out=s->report; return 0;
}
