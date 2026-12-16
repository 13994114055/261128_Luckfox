#ifndef DRONE_VISION_H
#define DRONE_VISION_H

#include <stdint.h>
#include "vision_observation.h"

#ifndef VISION_WIDTH
#define VISION_WIDTH 640
#endif
#ifndef VISION_HEIGHT
#define VISION_HEIGHT 480
#endif
/* RAW640 integration uses square-pixel geometry. Override consistently in all
 * translation units when the measured sensor mode has another sampling ratio. */
#ifndef VISION_Y_SCALE
#define VISION_Y_SCALE 1.0f
#endif

/* lamp_pair describes the evidence, not a boolean. POINT_PAIR has centres
 * only: its zero quads/length must never be used as measured endpoints. */

typedef RedLampDetection VisionDetection;

typedef struct {
    uint8_t dark_y_max;
    uint8_t yellow_y_min;
    uint8_t yellow_u_max;
    uint8_t yellow_v_min;
    int min_area;
    int max_area;
    float min_aspect;
    float max_aspect;
    float min_fill;
    float min_yellow_ratio;
    float min_contrast;
    int require_lamps;
    float board_width_m;
    float board_height_m;
    float lamp_length_m;
} VisionConfig;

void vision_default_config(VisionConfig *cfg);
int vision_detect_nv12(const uint8_t *nv12, int width, int height,
                       const VisionConfig *cfg, VisionDetection *out);

#endif
