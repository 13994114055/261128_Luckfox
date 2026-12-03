#include "position_hold_adapter.h"

#include <math.h>
#include <string.h>

static void convert_flow(const OpticalFlowSample *in, Mtf02Sample *out)
{
    memset(out, 0, sizeof(*out));
    out->flow_x = in->flow_x;
    out->flow_y = in->flow_y;
    out->flow_rate_x_rad_s = in->flow_rate_x_rad_s;
    out->flow_rate_y_rad_s = in->flow_rate_y_rad_s;
    out->flow_delta_us = in->flow_delta_us;
    out->flow_delta_ms = in->flow_delta_us / 1000ULL;
    out->distance_mm = in->distance_mm;
    out->flow_quality = in->flow_quality;
    out->range_quality = in->range_quality;
    out->received_us = in->timestamp_us;
    out->received_ms = in->timestamp_us / 1000ULL;
    out->range_received_us = in->range_timestamp_us;
    out->range_received_ms = in->range_timestamp_us / 1000ULL;
    out->valid = in->flow_valid != 0;
    out->range_valid = in->range_valid != 0;
}

static void convert_flight(const FlightState *in, MspClient *out)
{
    memset(out, 0, sizeof(*out));
    out->attitude_valid = in->attitude_valid != 0;
    out->imu_valid = in->gyro_valid != 0;
    out->last_attitude_ms = (in->attitude_timestamp_us ?
                             in->attitude_timestamp_us : in->timestamp_us) / 1000ULL;
    out->last_imu_ms = (in->gyro_timestamp_us ?
                        in->gyro_timestamp_us : in->timestamp_us) / 1000ULL;
    out->roll_deg = in->roll_deg;
    out->pitch_deg = in->pitch_deg;
    out->yaw_deg = in->yaw_deg;
    for (int i = 0; i < 3; ++i) {
        out->rates_rad_s[i] = in->gyro_rad_s[i];
        /* gyro_rad_s is canonical; fall back to the legacy dps field when a
         * producer has not populated the new field yet. */
        if (!isfinite(out->rates_rad_s[i]) ||
            (out->rates_rad_s[i] == 0.0f && in->gyro_dps[i] != 0.0f))
            out->rates_rad_s[i] = in->gyro_dps[i] * 0.01745329251994329577f;
    }
    out->attitude_sample_ms = (double)out->last_attitude_ms;
    out->gyro_sample_ms = in->gyro_timestamp_us ? in->gyro_timestamp_us * 0.001 :
                          (double)out->last_imu_ms;
    unsigned n = (unsigned)in->gyro_history_count;
    if (n > MSP_GYRO_HISTORY) n = MSP_GYRO_HISTORY;
    for (unsigned i = 0; i < n; ++i) {
        out->gyro_history[i].time_ms = in->gyro_history[i].timestamp_us * 0.001;
        memcpy(out->gyro_history[i].rates, in->gyro_history[i].gyro_rad_s,
               sizeof(out->gyro_history[i].rates));
    }
    out->gyro_history_count = n;
}

void position_hold_controller_reset(PositionHoldController *controller)
{
    if (!controller) return;
    memset(controller, 0, sizeof(*controller));
    position_hold_reset(&controller->core);
}

int position_hold_controller_step(PositionHoldController *controller,
                                  const SensorSnapshot *snapshot,
                                  uint64_t now_us,
                                  ControlIntent *intent)
{
    if (!controller || !snapshot || !intent) return -1;
    memset(intent, 0, sizeof(*intent));

    Mtf02Sample flow;
    MspClient flight;
    convert_flow(&snapshot->flow, &flow);
    convert_flight(&snapshot->flight, &flight);

    float rates[3] = {0.0f, 0.0f, 0.0f};
    int rc = position_hold_step(&controller->core, &flow,
                                now_us / 1000ULL, &flight,
                                MTF02_CONFIGURED_ALIGNMENT, 0.0f, rates);
    if (rc != 0) return rc;

    controller->initialized = controller->core.active;
    intent->timestamp_us = now_us;
    intent->roll_rate_rad_s = rates[0];
    intent->pitch_rate_rad_s = rates[1];
    intent->yaw_rate_rad_s = rates[2];
    intent->thrust_n = controller->core.thrust_n;
    intent->thrust_valid = 1;
    /* Transitional aliases: until the MSP output adapter is finalized, roll,
     * pitch and yaw carry the same rate commands. */
    intent->roll = rates[0];
    intent->pitch = rates[1];
    intent->yaw = rates[2];
    intent->valid = 1;
    return 0;
}

void position_hold_controller_request_landing(PositionHoldController *controller,
                                              uint64_t now_us,
                                              const char *reason)
{
    if (!controller) return;
    position_hold_request_landing(&controller->core, now_us / 1000ULL, reason);
}

const PositionHold *position_hold_controller_state(
    const PositionHoldController *controller)
{
    return controller ? &controller->core : NULL;
}
