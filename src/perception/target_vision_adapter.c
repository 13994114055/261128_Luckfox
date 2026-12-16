#include "target_vision_adapter.h"
#include "target_search_common.h"
#include <math.h>
#include <string.h>

/* A missing provider is supported as an explicit unavailable dependency. */
int target_vision_adapter_init(TargetVisionAdapter *a, uint64_t age, target_association_read_fn f, void *c)
{ if (!a || !age) return -1; a->max_age_us=age; a->read=f; a->context=c; return 0; }

/* Map provenance explicitly; raw score, geometry and target identity are never
 * promoted into confidence or a trusted cross-frame match by this adapter. */
int target_vision_adapter_update(void *context, SensorSnapshot *s, uint64_t now)
{
    TargetVisionAdapter *a=context;
    if (!a || !s || !now) return -1;
    const VisionObservation *r=&s->raw_vision;
    const TargetVisionFrameContext *f=&s->vision_frame;
    TargetVisionResult *out=&s->vision;
    memset(out,0,sizeof(*out)); out->epoch=s->search.epoch;
    s->vision_issue=TV_ADAPTER_UNAVAILABLE;
    if (r->state==VISION_OBSERVATION_ERROR) { out->processing=TS_VISION_ERROR; s->vision_issue=TV_ADAPTER_ERROR; return 0; }
    if (r->state!=VISION_OBSERVATION_READY || !ts_fresh(r->capture_us,now,a->max_age_us)) return 0;
    if (!f->valid || f->capture_us!=r->capture_us || !ts_epoch_equal(f->epoch,s->search.epoch)) {
        s->vision_issue=TV_ADAPTER_CONTEXT; return 0;
    }
    out->capture_us=r->capture_us;
    switch (r->source) {
    case VISION_SOURCE_LIVE: out->source=TS_VISION_SOURCE_LIVE; break;
    case VISION_SOURCE_TEST: out->source=TS_VISION_SOURCE_TEST; break;
    case VISION_SOURCE_REPLAY: out->source=TS_VISION_SOURCE_REPLAY; break;
    default: out->source=TS_VISION_SOURCE_UNSPECIFIED; break;
    }
    out->capture_yaw_valid=f->yaw_valid && isfinite(f->capture_yaw_deg);
    out->capture_yaw_deg=f->capture_yaw_deg; out->yaw_reference=f->yaw_reference;
    if (!r->target_detected) {
        out->processing=TS_VISION_READY; out->original_relation=TS_MATCH_NONE;
        s->vision_issue=TV_ADAPTER_OK; return 0;
    }
    out->processing=TS_VISION_PENDING;
    s->vision_issue=TV_ADAPTER_WAIT_ASSOCIATION;
    if (!a->read) return 0;
    TargetAssociationEvidence e; memset(&e,0,sizeof(e));
    if (a->read(a->context,s,&e)) { out->processing=TS_VISION_ERROR; s->vision_issue=TV_ADAPTER_ERROR; return -1; }
    if (!e.ready) return 0;
    if (e.capture_us!=r->capture_us || !ts_epoch_equal(e.epoch,f->epoch)) {
        s->vision_issue=TV_ADAPTER_CONTEXT; return 0;
    }
    if (!e.quality_ready || e.count>1 || e.relation>TS_MATCH_UNCERTAIN) {
        s->vision_issue=TV_ADAPTER_QUALITY; return 0;
    }
    for (unsigned i=0;i<e.count;++i) {
        if (!isfinite(e.candidates[i].confidence) || e.candidates[i].confidence<0 ||
            e.candidates[i].confidence>1 || (e.candidates[i].identity_trusted && !e.candidates[i].id)) {
            s->vision_issue=TV_ADAPTER_QUALITY; return 0;
        }
    }
    out->count=e.count; memcpy(out->candidates,e.candidates,e.count*sizeof(e.candidates[0]));
    out->original_relation=e.relation; out->processing=TS_VISION_READY;
    s->vision_issue=TV_ADAPTER_OK; return 0;
}
