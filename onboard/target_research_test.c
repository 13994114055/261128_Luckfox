#include "target_research.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void check_heading(float actual, float expected)
{
    assert(fabsf(target_research_angle_difference(actual,expected))<.01f);
}

int main(void)
{
    TargetResearch state={0};
    target_research_track(&state,177);
    assert(state.have_previous && !state.active && !state.locked);
    target_research_begin(&state,170);
    assert(state.active && !state.done);

    check_heading(target_research_step(&state,1000,0,170,0),170);
    check_heading(target_research_step(&state,1100,1,170,0),170);
    target_research_step(&state,1350,1,170,.2f);
    assert(!state.settled_since_ms);
    target_research_step(&state,1400,1,170,0);
    target_research_step(&state,1749,1,170,0);
    assert(state.sector==0);
    target_research_step(&state,1750,1,170,0);
    assert(state.sector==1);
    check_heading(target_research_step(&state,1760,1,170,0),-166);

    check_heading(target_research_step(&state,1800,0,179,0),179);
    assert(!state.settled_since_ms && state.sector==1);
    check_heading(target_research_step(&state,1850,0,178,0),179);
    check_heading(target_research_step(&state,1900,1,178,0),179);

    for(unsigned sector=1;sector<15;++sector) {
        uint64_t now=2200+sector*500;
        float heading=170.0f+sector*24.0f;
        check_heading(target_research_step(&state,now,1,heading,0),heading);
        target_research_step(&state,now+350,1,heading,0);
    }
    assert(state.done && state.sector==14);
    check_heading(target_research_step(&state,12000,1,0,0),146);

    assert(target_research_observe(&state,-179));
    assert(!target_research_observe(&state,178));
    assert(target_research_observe(&state,150));
    target_research_track(&state,150);
    assert(!state.active && state.locked && state.previous_bearing_deg==150);

    target_research_begin(&state,40);
    target_research_step(&state,13000,1,15,0);
    target_research_step(&state,13250,1,15,0);
    check_heading(target_research_step(&state,17250,1,15,0),15);
    assert(state.done);
    puts("target research: PASS");
    return 0;
}
