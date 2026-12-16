#include "target_vision_adapter.h"
#include "target_search_fixture.h"
#include <stdio.h>

/* Mock association supplies an explicitly calibrated quality contract; it does
 * not derive confidence from the raw detector ranking. */
static int associated(void *context,const SensorSnapshot *s,TargetAssociationEvidence *e)
{ (void)s;*e=*(TargetAssociationEvidence *)context;return 0; }

/* Verify empty/error/pending distinctions, provenance, epochs and missing
 * capture yaw without inventing identity or changing an old frame's timestamp. */
int main(void)
{
    TargetSearchConfig unused=test_config();assert(unused.confirm_samples>1);
    SensorSnapshot s=test_snapshot(0,42,0);
    s.raw_vision.state=VISION_OBSERVATION_READY;s.raw_vision.capture_us=TEST_TIME(0);
    s.raw_vision.new_result=1;s.raw_vision.source=VISION_SOURCE_TEST;
    s.vision_frame.valid=1;s.vision_frame.capture_us=TEST_TIME(0);s.vision_frame.epoch=s.search.epoch;
    TargetVisionAdapter a;assert(target_vision_adapter_init(&a,200000,NULL,NULL)==0);
    assert(target_vision_adapter_update(&a,&s,TEST_TIME(0))==0);
    assert(s.vision.processing==TS_VISION_READY && !s.vision.count && s.vision.source==TS_VISION_SOURCE_TEST);
    assert(!s.vision.capture_yaw_valid);
    s.raw_vision.target_detected=1;s.raw_vision.detection.score=10000;
    target_vision_adapter_update(&a,&s,TEST_TIME(0));assert(s.vision.processing==TS_VISION_PENDING);
    TargetAssociationEvidence e;memset(&e,0,sizeof(e));e.ready=e.quality_ready=1;
    e.epoch=s.search.epoch;e.capture_us=TEST_TIME(0);e.relation=TS_MATCH_UNCERTAIN;
    e.count=1;e.candidates[0].id=42;e.candidates[0].confidence=.8f;
    target_vision_adapter_init(&a,200000,associated,&e);
    target_vision_adapter_update(&a,&s,TEST_TIME(0));
    assert(s.vision.processing==TS_VISION_READY && s.vision.original_relation==TS_MATCH_UNCERTAIN);
    assert(!s.vision.candidates[0].identity_trusted && s.vision.candidates[0].confidence==.8f);
    e.candidates[0].confidence=10000;
    target_vision_adapter_update(&a,&s,TEST_TIME(0));assert(s.vision.processing==TS_VISION_PENDING && !s.vision.count);
    e.candidates[0].confidence=.8f;++e.epoch.target;
    target_vision_adapter_update(&a,&s,TEST_TIME(0));assert(s.vision_issue==TV_ADAPTER_CONTEXT);
    s.raw_vision.state=VISION_OBSERVATION_ERROR;
    target_vision_adapter_update(&a,&s,TEST_TIME(0));assert(s.vision.processing==TS_VISION_ERROR);
    s.raw_vision.state=VISION_OBSERVATION_READY;
    target_vision_adapter_update(&a,&s,TEST_TIME(1000));assert(s.vision.processing==TS_VISION_NONE);
    puts("raw/search vision separation, empty/error, association and quality gates PASS");return 0;
}
