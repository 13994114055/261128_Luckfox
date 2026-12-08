#include "target_monitor.h"
#include <math.h>
#include <string.h>

/* Clear only consecutive fragments, retaining memory and latched loss. A
 * processing outage cannot silently count toward a visual absence interval. */
static void clear_fragments(TargetMonitor *m)
{
    m->report.missing_count = m->report.reconfirm_count = 0;
    m->report.missing_first_us = m->report.missing_last_us = 0;
    m->confirm_first_us = m->confirm_last_us = 0;
    m->report.demand_active = 0;
    if (!m->report.loss_latched) m->report.demand_id = 0;
}

/* Construct a hardware-free monitor using an explicit, validated configuration. */
int target_monitor_init(TargetMonitor *m, const TargetSearchConfig *c)
{
    if (!m || !ts_config_valid(c)) return -1;
    TargetSearchConfig copy = *c;
    memset(m, 0, sizeof(*m));
    m->config = copy;
    m->initialized = 1;
    return 0;
}

/* Consume newer source images once; pending and out-of-order results may reuse
 * a still-fresh cache, but never create evidence. Explicit errors break it. */
static int update_vision(TargetMonitor *m, const SensorSnapshot *s, uint64_t now)
{
    const TargetVisionResult *v = &s->vision;
    m->report.new_result = 0;
    if (!s->camera.valid || !ts_fresh(s->camera.timestamp_us, now, m->config.camera_age_us) ||
        v->processing == TS_VISION_ERROR ||
        (s->search.require_live_vision && v->source != TS_VISION_SOURCE_LIVE)) return 0;
    if (v->processing == TS_VISION_READY) {
        if (!ts_epoch_equal(v->epoch, s->search.epoch) || !v->capture_us || v->capture_us > now ||
            v->capture_us > s->camera.timestamp_us || v->count > TARGET_SEARCH_CANDIDATES_MAX)
            return 0;
        if (v->capture_us > m->last_capture_us) {
            if (!ts_fresh(v->capture_us, now, m->config.vision_age_us)) return 0;
            if (m->last_capture_us &&
                v->capture_us - m->last_capture_us > m->config.max_evidence_gap_us)
                clear_fragments(m);
            m->cached = *v;
            m->last_capture_us = v->capture_us;
            m->report.new_result = 1;
            m->interrupted = 0;
        }
    }
    if (m->interrupted || (s->search.require_live_vision &&
        m->cached.source != TS_VISION_SOURCE_LIVE) ||
        (s->search.sector.enabled && (!m->cached.capture_yaw_valid ||
         !isfinite(m->cached.capture_yaw_deg) ||
         m->cached.yaw_reference != s->search.yaw_reference)) ||
        !ts_epoch_equal(m->cached.epoch, s->search.epoch) ||
        !ts_fresh(m->last_capture_us, now, m->config.vision_age_us)) return 0;
    m->report.vision = m->cached;
    return 1;
}

/* Update original-target evidence on a single valid new inference. Other
 * candidates stay separate and can request C before formal loss, never select it. */
static void consume(TargetMonitor *m, const TargetSearchContext *ctx)
{
    TargetMonitorReport *r = &m->report;
    uint64_t time = r->vision.capture_us;
    const TargetCandidate *original = ts_find(r, ctx->original_id, m->config.min_confidence);
    if (r->vision.original_relation == TS_MATCH_ORIGINAL && original) {
        r->missing_count = 0;
        r->missing_first_us = r->missing_last_us = 0;
        r->demand_active = 0;
        r->last_seen_us = time;
        r->memory = *original;
        if (!r->loss_latched) {
            r->demand_id = 0;
            r->status = TS_OBS_VISIBLE;
            return;
        }
        if (!r->reconfirm_count) m->confirm_first_us = time;
        ++r->reconfirm_count;
        m->confirm_last_us = time;
        r->status = TS_OBS_RECONFIRMING;
        if (r->reconfirm_count >= m->config.confirm_samples &&
            time - m->confirm_first_us >= m->config.reconfirm_span_us) {
            r->restored_loss_id = r->loss_event_id;
            r->restored_event_id = ++m->event_sequence;
            r->loss_latched = 0;
            r->demand_id = 0;
            r->status = TS_OBS_VISIBLE;
        }
        return;
    }
    r->reconfirm_count = 0;
    m->confirm_first_us = m->confirm_last_us = 0;
    if (!r->missing_count) r->missing_first_us = time;
    r->missing_last_us = time;
    ++r->missing_count;
    if (!r->demand_id) r->demand_id = ++m->event_sequence;
    r->demand_active = 1;
    r->demand_reason = r->vision.original_relation == TS_MATCH_ORIGINAL ?
                       TS_MATCH_UNCERTAIN : r->vision.original_relation;
    if (!r->loss_latched && r->missing_count >= m->config.loss_samples &&
        time - r->missing_first_us >= m->config.loss_span_us) {
        r->loss_latched = 1;
        r->loss_event_id = ++m->event_sequence;
    }
    r->status = r->loss_latched ? TS_OBS_LOST :
        r->demand_reason == TS_MATCH_UNCERTAIN ? TS_OBS_UNCERTAIN : TS_OBS_SHORT_MISSING;
}

/* Resident tick is deliberately independent of control ownership. It validates
 * context versions, reports unavailable vision, and never requests motion. */
int target_monitor_step(TargetMonitor *m, const SensorSnapshot *s, uint64_t now,
                         TargetMonitorReport *out)
{
    if (!m || !m->initialized || !s || !out || !now) return -1;
    int reversed = m->last_now_us && now < m->last_now_us;
    m->last_now_us = now;
    if (m->have_epoch && ts_epoch_older(s->search.epoch, m->epoch)) {
        clear_fragments(m);
        m->interrupted = 1;
        m->report.vision_available = m->report.new_result = 0;
        m->report.status = TS_OBS_UNAVAILABLE;
        *out = m->report;
        return 0;
    }
    if (!m->have_epoch || !ts_epoch_equal(m->epoch, s->search.epoch)) {
        if (!m->have_epoch || m->epoch.flight != s->search.epoch.flight) {
            m->last_capture_us = 0;
            memset(&m->cached, 0, sizeof(m->cached));
        }
        memset(&m->report, 0, sizeof(m->report));
        m->epoch = s->search.epoch;
        m->report.epoch = m->epoch;
        m->have_epoch = 1;
        clear_fragments(m);
    }
    m->report.vision_available = !reversed && update_vision(m, s, now);
    if (!m->report.vision_available) {
        m->interrupted = 1;
        clear_fragments(m);
        m->report.new_result = 0;
        m->report.status = TS_OBS_UNAVAILABLE;
    } else if (!s->search.airborne || !s->search.monitor_enabled ||
               !s->search.original_id || !ts_fresh(s->search.timestamp_us, now, m->config.context_age_us)) {
        clear_fragments(m);
        m->report.status = TS_OBS_NO_TARGET;
    } else if (m->report.new_result) {
        consume(m, &s->search);
    }
    m->report.memory_valid = m->report.memory.id == s->search.original_id &&
        ts_fresh(m->report.last_seen_us, now, m->config.memory_us);
    *out = m->report;
    return 0;
}
