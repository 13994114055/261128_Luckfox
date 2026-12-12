#include "height_reference.h"

#include <math.h>
#include <string.h>

void height_reference_reset(HeightReference *reference)
{
    if (reference) memset(reference, 0, sizeof(*reference));
}

int height_reference_start(HeightReference *reference, float start_m,
                            float target_m, float rate_m_s, uint64_t now_us)
{
    if (!reference || !isfinite(start_m) || start_m < 0.08f || start_m > 5.8f ||
        !isfinite(target_m) || target_m < start_m || target_m > 5.8f ||
        !isfinite(rate_m_s) || rate_m_s <= 0.0f ||
        (reference->initialized && now_us < reference->last_step_us))
        return -1;
    *reference = (HeightReference){
        .start_m = start_m, .target_m = target_m, .rate_m_s = rate_m_s,
        .current_m = start_m, .started_us = now_us, .last_step_us = now_us,
        .initialized = 1, .active = target_m > start_m,
    };
    return 0;
}

int height_reference_step(HeightReference *reference, uint64_t now_us,
                           float *height_m)
{
    if (!reference || !height_m || !reference->initialized) return -1;
    if (now_us < reference->last_step_us) {
        height_reference_cancel(reference);
        return -1;
    }
    if (reference->active) {
        const double elapsed_s = (now_us - reference->started_us) * 1e-6;
        reference->current_m = (float)fmin(reference->target_m,
            reference->start_m + reference->rate_m_s * elapsed_s);
        if (reference->current_m == reference->target_m)
            height_reference_cancel(reference);
    }
    reference->last_step_us = now_us;
    *height_m = reference->current_m;
    return 0;
}

void height_reference_cancel(HeightReference *reference)
{
    if (reference) reference->active = 0;
}
