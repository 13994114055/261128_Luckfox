#include "altitude_controller.h"
#include "drone_flight_constants.h"

#include <math.h>
#include <string.h>

#define DEG_TO_RAD 0.01745329251994329577f

static int fresh(uint64_t stamp, uint64_t now, uint64_t max_age)
{
    return stamp && stamp <= now && now - stamp <= max_age;
}

void altitude_controller_reset(AltitudeController *controller)
{
    if (controller) memset(controller, 0, sizeof(*controller));
}

int altitude_controller_set_takeoff_reference(AltitudeController *controller,
                                              float clearance_m)
{
    if (!controller || controller->active || controller->reference_set ||
        !isfinite(clearance_m) || clearance_m < 0 || clearance_m > 5.8f) return -1;
    controller->takeoff_clearance_m = clearance_m;
    controller->reference_set = 1;
    return 0;
}

int altitude_controller_set_height_target(AltitudeController *controller,
                                          float above_takeoff_m)
{
    if (!controller || !controller->active || !controller->reference_set ||
        controller->vertical.mode == VERTICAL_UNCERTAIN ||
        !isfinite(above_takeoff_m)) return -1;
    const float target = above_takeoff_m + controller->takeoff_clearance_m;
    if (!isfinite(target) || target < 0.08f || target > 5.8f) return -1;
    controller->target_height_m = target;
    return 0;
}

int altitude_controller_step(AltitudeController *controller,
                              const SensorSnapshot *snapshot, uint64_t now_us,
                              AltitudeControlOutput *output)
{
    if (!output) return -1;
    memset(output, 0, sizeof(*output));
    if (!controller || !snapshot || !controller->reference_set || now_us < 1000) return -1;
    const FlightState *flight = &snapshot->flight;
    if (!flight->attitude_valid ||
        !fresh(flight->attitude_timestamp_us, now_us, 200000) ||
        !isfinite(flight->roll_deg) || !isfinite(flight->pitch_deg) ||
        fabsf(flight->roll_deg) > 60 || fabsf(flight->pitch_deg) > 60) return -1;
    const float vertical_cos = cosf(flight->roll_deg * DEG_TO_RAD) *
                               cosf(flight->pitch_deg * DEG_TO_RAD);
    if (vertical_cos < cosf(25.0f * DEG_TO_RAD)) return -1;
    if (controller->active && (now_us < controller->last_step_us ||
        now_us - controller->last_step_us > 100000)) return -1;

    const OpticalFlowSample *range = &snapshot->flow;
    const int range_valid = range->range_valid && range->range_quality &&
        fresh(range->range_timestamp_us, now_us, 100000) &&
        range->distance_mm >= 80 && range->distance_mm <= 6000;
    if (!controller->active && !range_valid) return -1;
    const float clearance = range->distance_mm * 0.001f * vertical_cos;
    const float dt = controller->active ? (now_us - controller->last_step_us) * 1e-6f : 0;
    if (vertical_estimator_update_range(&controller->vertical, now_us / 1000,
            clearance, range->range_timestamp_us / 1000, range_valid)) return -1;
    controller->last_step_us = now_us;
    if (!controller->active) {
        controller->target_height_m = controller->vertical.altitude_m;
        controller->feedback.thrust_n = FLIGHT_MASS_KG * 9.81f / vertical_cos;
        controller->active = 1;
    }
    if (controller->vertical.mode == VERTICAL_UNCERTAIN) return -1;
    const int predicting = controller->vertical.mode != VERTICAL_TRACKING;
    if (predicting && !controller->predicting) {
        controller->recovery_force_n = fminf(controller->feedback.thrust_n * vertical_cos,
            fmaxf(0, FLIGHT_MASS_KG * (9.81f + controller->feedback.integral_m_s2)));
    }
    controller->predicting = predicting;
    const AltitudeFeedbackInput input = {
        .target_height_m = controller->target_height_m,
        .height_m = controller->vertical.altitude_m,
        .speed_m_s = controller->vertical.velocity_m_s,
        .vertical_cos = vertical_cos, .step_dt_s = dt,
        .correction_dt_s = controller->vertical.fresh_correction ?
                           controller->vertical.correction_dt_s : 0,
        .predicting = predicting, .recovery_force_n = controller->recovery_force_n,
    };
    altitude_feedback_step(&controller->feedback, &input);
    *output = (AltitudeControlOutput){
        .timestamp_us = now_us, .thrust_n = controller->feedback.thrust_n, .valid = 1,
    };
    return 0;
}

int altitude_control_compose(const AltitudeControlOutput *altitude,
                              const ControlIntent *attitude, uint64_t now_us,
                              ControlIntent *output)
{
    if (!output || output == attitude || (const void *)output == (const void *)altitude)
        return -1;
    memset(output, 0, sizeof(*output));
    if (!altitude || !attitude || !altitude->valid || !attitude->valid || !now_us ||
        altitude->timestamp_us != now_us || attitude->timestamp_us != now_us ||
        attitude->roll_pitch_mode != CONTROL_ROLL_PITCH_ANGLE ||
        attitude->thrust_valid || attitude->throttle_us_valid || attitude->arm_valid ||
        attitude->thrust_n != 0 || attitude->throttle_us != 0 || attitude->arm != 0 ||
        attitude->roll != 0 || attitude->pitch != 0 ||
        attitude->roll_rate_rad_s != 0 || attitude->pitch_rate_rad_s != 0 ||
        !isfinite(altitude->thrust_n) || altitude->thrust_n < 0 ||
        altitude->thrust_n > FLIGHT_MAX_THRUST_N ||
        !isfinite(attitude->roll_target_rad) || !isfinite(attitude->pitch_target_rad) ||
        fabsf(attitude->roll_target_rad) > 10 * DEG_TO_RAD ||
        fabsf(attitude->pitch_target_rad) > 10 * DEG_TO_RAD ||
        !isfinite(attitude->yaw_rate_rad_s) || fabsf(attitude->yaw_rate_rad_s) > 0.5f)
        return -1;
    *output = (ControlIntent){
        .timestamp_us = now_us, .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .roll_target_rad = attitude->roll_target_rad,
        .pitch_target_rad = attitude->pitch_target_rad,
        .yaw_rate_rad_s = attitude->yaw_rate_rad_s, .yaw = attitude->yaw_rate_rad_s,
        .thrust_n = altitude->thrust_n, .thrust_valid = 1, .valid = 1,
    };
    return 0;
}
