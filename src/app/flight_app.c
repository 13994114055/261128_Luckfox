#include "flight_app.h"

#include <string.h>
#include <math.h>

#include "../mission/position_hold_task.h"
#include "../transport/msp/msp_impact_event.h"
#include "../control/position_hold/drone_flight_constants.h"

static int hover_rc_usable(const FlightApp *app, uint16_t rc)
{
    /* Use signed arithmetic: never wrap or silently clamp to motor stop. */
    return app->output_config.include_throttle &&
        (int)rc - FLIGHT_LANDING_RC_OFFSET >
            app->output_config.throttle_min_us &&
        (int)rc + FLIGHT_TAKEOFF_RC_OFFSET <=
            app->output_config.throttle_max_us;
}

static int blind_entry_wait(const FlightApp *app, const MissionStepOutput *output)
{
    if (!app->blind_takeoff_enabled || app->blind_takeoff_consumed ||
        app->landing_requested || app->inverted_fall_disarm_latched ||
        app->throttle_phase != FLIGHT_THROTTLE_TAKEOFF ||
        (app->flight_protection_latched && !app->blind_takeoff_started) ||
        !output->waiting_for_position_entry || output->control_valid ||
        output->control.valid || output->state != MISSION_STATE_IDLE ||
        output->fault_code || output->request_landing || output->committed_segment)
        return 0;
    const PositionHoldTask *task = app->runtime.task.context;
    return task && task->wait_for_entry && !task->controller.initialized &&
        !task->controller.core.active && !task->controller.core.range_fault &&
        !task->controller.core.landing_active && !task->controller.core.landed;
}

static const PositionHold *bound_hold_state(const FlightApp *app)
{
    if (!app->position_hold_recovery_enabled) return NULL;
    const PositionHoldTask *task = app->runtime.task.context;
    return &task->controller.core;
}

int flight_app_configure_landing(FlightApp *app, const FlightLandingConfig *c)
{
    if (!app || !c || app->flight_protection_latched || app->landing_requested)
        return -1;
    if (!c->enabled) {
        app->normal_landing = (FlightLanding){0};
        return 0;
    }
    const float values[] = {c->minimum_descent_m, c->near_clearance_m,
        c->max_angle_deg, c->angle_change_deg, c->max_rate_rad_s,
        c->accel_one_g_lsb, c->accel_norm_tolerance_lsb, c->accel_change_lsb,
        c->height_tolerance_m, c->vertical_speed_tolerance_m_s,
        c->position_tolerance_m, c->horizontal_speed_tolerance_m_s};
    for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
        if (!isfinite(values[i]) || values[i] <= 0) return -1;
    if (!app->safety_enabled || !app->arm_enabled ||
        !app->position_hold_recovery_enabled || !app->inverted_fall_enabled ||
        !app->sensors->arm_feedback_enabled ||
        app->runtime.task.step != position_hold_task_step ||
        app->output_config.roll_pitch_mode != CONTROL_ROLL_PITCH_ANGLE ||
        !app->output_config.include_arm_aux1 ||
        app->output_config.throttle_min_us != FLIGHT_LANDING_STOP_RC ||
        app->arm_controller.config.throttle_low_us != FLIGHT_LANDING_STOP_RC ||
        app->sensors->micolink_range_offset_mm != SENSOR_MICOLINK_RANGE_OFFSET_MM ||
        app->sensors->micolink_min_raw_range_mm != SENSOR_MICOLINK_MIN_RAW_RANGE_MM ||
        !c->max_sample_gap_us || c->max_sample_gap_us > 100000 ||
        c->descent_confirm_us < c->max_sample_gap_us ||
        c->stable_confirm_us < c->max_sample_gap_us ||
        c->stable_confirm_us > FLIGHT_LANDING_BLIND_WAIT_US ||
        !c->retry_timeout_us || c->near_clearance_m < 0.082f ||
        !isfinite(c->range_increase_tolerance_m) || c->range_increase_tolerance_m < 0 ||
        c->range_increase_tolerance_m >= c->minimum_descent_m ||
        c->near_clearance_m > 0.20f || c->max_angle_deg > 25 ||
        c->max_rate_rad_s > 30 || c->accel_norm_tolerance_lsb >= c->accel_one_g_lsb ||
        c->height_tolerance_m >= FLIGHT_LANDING_RETRY_HEIGHT_M) return -1;
    app->normal_landing = (FlightLanding){.config = *c};
    return 0;
}

static int landing_stamp_fresh(uint64_t stamp, uint64_t now, uint64_t gap)
{
    return stamp && stamp <= now && now - stamp <= gap;
}

static void landing_retry(FlightApp *app, uint64_t now)
{
    FlightLanding *l = &app->normal_landing;
    if (l->stop_latched || l->state == FLIGHT_LANDING_RETRY_BLOCKED) return;
    if (l->state != FLIGHT_LANDING_RETRY_WAIT &&
        l->state != FLIGHT_LANDING_RETRY_CLIMB) l->retry_since_us = now;
    l->state = FLIGHT_LANDING_RETRY_WAIT;
    l->stable_candidate = l->tick_authorized = l->descent_seen = 0;
    l->ramp_sent = 0;
    l->retry_range_us = l->retry_flow_us = 0;
    app->landing_hold_confirmed = 0;
    /* Persistent safety descent remains intact until real Z/XY is available.
     * No blind boost, cached recovery, new takeoff origin, or blanket reset. */
}

static int landing_imu_stable(FlightApp *app, const SensorSnapshot *s,
                               uint64_t now)
{
    FlightLanding *l = &app->normal_landing;
    const FlightLandingConfig *c = &l->config;
    const FlightState *f = &s->flight;
    const float angles[] = {f->roll_deg, f->pitch_deg, f->yaw_deg};
    int good = f->accel_valid && f->gyro_valid && f->attitude_valid &&
        landing_stamp_fresh(f->attitude_timestamp_us, now, c->max_sample_gap_us) &&
        landing_stamp_fresh(f->gyro_timestamp_us, now, c->max_sample_gap_us) &&
        landing_stamp_fresh(f->accel_timestamp_us, now, c->max_sample_gap_us) &&
        f->attitude_timestamp_us >= l->attitude_us &&
        f->gyro_timestamp_us >= l->gyro_us && f->accel_timestamp_us >= l->accel_us;
    float norm2 = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const float a = f->accel_raw_lsb[i];
        norm2 += a * a;
        if (!isfinite(angles[i]) || !isfinite(f->gyro_rad_s[i]) ||
            fabsf(f->gyro_rad_s[i]) > c->max_rate_rad_s ||
            (i < 2 && fabsf(angles[i]) > c->max_angle_deg)) good = 0;
        if (l->stable_candidate &&
            (fabsf(remainderf(angles[i] - l->stable_attitude_deg[i], 360)) >
                c->angle_change_deg ||
             fabsf(a - l->stable_accel_lsb[i]) > c->accel_change_lsb)) good = 0;
    }
    if (fabsf(sqrtf(norm2) - c->accel_one_g_lsb) >
        c->accel_norm_tolerance_lsb) good = 0;
    if (!good) {
        l->stable_candidate = 0;
        return 0;
    }
    /* Every stream must ADVANCE to build evidence, not merely look fresh.
     * Bound consecutive source gaps as well as source age. */
    if (l->attitude_us &&
        (f->attitude_timestamp_us - l->attitude_us > c->max_sample_gap_us ||
         f->gyro_timestamp_us - l->gyro_us > c->max_sample_gap_us ||
         f->accel_timestamp_us - l->accel_us > c->max_sample_gap_us))
        l->stable_candidate = 0;
    if (f->attitude_timestamp_us == l->attitude_us ||
        f->gyro_timestamp_us == l->gyro_us || f->accel_timestamp_us == l->accel_us)
        return 0;
    l->attitude_us = f->attitude_timestamp_us;
    l->gyro_us = f->gyro_timestamp_us;
    l->accel_us = f->accel_timestamp_us;
    if (!l->stable_candidate) {
        l->stable_candidate = 1;
        l->stable_since_us = now;
        for (unsigned i = 0; i < 3; ++i) {
            l->stable_attitude_deg[i] = angles[i];
            l->stable_accel_lsb[i] = f->accel_raw_lsb[i];
        }
    }
    return now - l->stable_since_us >= c->stable_confirm_us;
}

static int landing_range_fresh(const FlightApp *app, const SensorSnapshot *s,
                                uint64_t now)
{
    return landing_stamp_fresh(s->flow.range_timestamp_us, now,
        app->normal_landing.config.max_sample_gap_us) &&
        s->flow.range_quality && s->flow.range_quality >=
            app->safety.config.evidence_policy.range_quality_min;
}

static int landing_blind_sample(const FlightApp *app, const SensorSnapshot *s,
                                 uint64_t now)
{
    return landing_range_fresh(app, s, now) && s->flow.micolink &&
        !s->flow.range_valid && !s->flow.flow_valid &&
        s->flow.raw_distance_mm >= 20 && s->flow.raw_distance_mm < 22;
}

/* Run before generic safety; it may request a narrow retry window but NEVER
 * replaces impact/attitude arbitration or runs another feedback iteration. */
static void landing_observe(FlightApp *app, const SensorSnapshot *s,
                             uint64_t now, const MissionStepOutput *out)
{
    FlightLanding *l = &app->normal_landing;
    const FlightLandingConfig *c = &l->config;
    app->safety.landing_retry_window = 0;
    if (!c->enabled || !app->landing_requested || l->stop_latched ||
        app->inverted_fall_disarm_latched) return;
    PositionHoldTask *task = app->runtime.task.context;
    PositionHold *h = &task->controller.core;
    const int bad_tick = l->last_tick_us && (now <= l->last_tick_us ||
        now - l->last_tick_us > c->max_sample_gap_us);
    l->last_tick_us = now;
    if ((l->state == FLIGHT_LANDING_RETRY_WAIT ||
         l->state == FLIGHT_LANDING_RETRY_CLIMB) &&
        (now < l->retry_since_us || now - l->retry_since_us >= c->retry_timeout_us)) {
        l->state = FLIGHT_LANDING_RETRY_BLOCKED;
        return;
    }
    const int usable = !bad_tick && app->flight_protection_latched &&
        app->arm_feedback_confirmed &&
        app->arm_input.sensors_ok && app->arm_input.msp_ok &&
        app->arm_input.mission_throttle_authorized && !app->arm_input.manual_stop &&
        app->phase_throttle_valid &&
        app->throttle_phase == FLIGHT_THROTTLE_LANDING &&
        out->state == MISSION_STATE_RUNNING && !out->fault_code &&
        out->control_valid && out->control.valid && !out->impact_detected &&
        out->impact_source == IMPACT_SOURCE_NONE &&
        app->safety.pending_impact_source == IMPACT_SOURCE_NONE;
    if (!usable) { landing_retry(app, now); return; }
    if (l->state == FLIGHT_LANDING_OFF) l->state = FLIGHT_LANDING_DESCENT;
    if (l->state == FLIGHT_LANDING_RETRY_BLOCKED) return;
    if (l->state == FLIGHT_LANDING_RETRY_WAIT ||
        l->state == FLIGHT_LANDING_RETRY_CLIMB) {
        if (!position_hold_controller_entry_ready(s, now) ||
            h->vertical.mode != VERTICAL_TRACKING || h->vertical.in_jump ||
            h->vertical.candidate_count || !h->vertical.ground_locked) {
            l->stable_candidate = 0;
            return;
        }
        if (l->state == FLIGHT_LANDING_RETRY_WAIT) {
            if (position_hold_controller_retry_landing(&task->controller, s, now,
                    FLIGHT_LANDING_RETRY_HEIGHT_M) != 0) return;
            l->retry_north_m = h->horizontal.target.north;
            l->retry_east_m = h->horizontal.target.east;
            l->state = FLIGHT_LANDING_RETRY_CLIMB;
            return; /* This tick's control predates the target change. */
        }
        if (h->landing_active || h->range_fault || h->horizontal_latched ||
            h->horizontal_mode != HOLD_HORIZONTAL_POSITION ||
            h->horizontal.target.mode != HORIZONTAL_TARGET_POSITION ||
            h->horizontal.target.north != l->retry_north_m ||
            h->horizontal.target.east != l->retry_east_m ||
            fabsf(h->height_target_m - task->controller.takeoff_clearance_m -
                FLIGHT_LANDING_RETRY_HEIGHT_M) > 0.00001f) {
            l->state = FLIGHT_LANDING_RETRY_BLOCKED;
            return;
        }
        app->safety.landing_retry_window = 1;
        return;
    }
    const int fresh = landing_range_fresh(app, s, now);
    const int blind = landing_blind_sample(app, s, now);
    if (l->state == FLIGHT_LANDING_DESCENT) {
        if (fresh && s->flow.range_valid && s->flow.range_offset_applied &&
            s->flow.range_timestamp_us > l->range_us &&
            h->vertical.mode == VERTICAL_TRACKING && h->vertical.fresh_correction &&
            !h->vertical.in_jump && !h->vertical.candidate_count && !h->landing_active) {
            const float clearance = s->flow.distance_mm * 0.001f *
                cosf(s->flight.roll_deg * 0.01745329252f) *
                cosf(s->flight.pitch_deg * 0.01745329252f);
            if (!l->descent_since_us || !l->range_us ||
                s->flow.range_timestamp_us - l->range_us > c->max_sample_gap_us ||
                clearance > l->last_clearance_m + c->range_increase_tolerance_m ||
                h->height_m > l->last_height_m + c->range_increase_tolerance_m) {
                l->descent_since_us = now;
                l->descent_start_m = clearance;
                l->descent_start_height_m = h->height_m;
            }
            if (l->range_us && clearance < l->last_clearance_m -
                    c->range_increase_tolerance_m && h->height_m < l->last_height_m)
                l->last_descent_us = now;
            l->range_us = s->flow.range_timestamp_us;
            l->last_clearance_m = clearance;
            l->last_height_m = h->height_m;
            l->descent_seen = (uint8_t)(now - l->descent_since_us >=
                c->descent_confirm_us && l->descent_start_m - clearance >=
                c->minimum_descent_m && l->descent_start_height_m - h->height_m >=
                c->minimum_descent_m);
        } else if (blind) {
            if (!l->descent_seen || now < l->range_us ||
                now - l->range_us > c->max_sample_gap_us ||
                !landing_stamp_fresh(l->last_descent_us, now, c->max_sample_gap_us) ||
                l->last_clearance_m > c->near_clearance_m) {
                landing_retry(app, now);
                return;
            }
            l->blind_since_us = now;
            l->range_us = s->flow.range_timestamp_us;
            l->state = FLIGHT_LANDING_BLIND_WAIT;
            l->stable_candidate = 0;
        } else if (!fresh || !s->flow.range_valid || h->vertical.in_jump ||
                   h->vertical.candidate_count) {
            landing_retry(app, now);
            return;
        }
    }
    if (l->state == FLIGHT_LANDING_BLIND_WAIT || l->state == FLIGHT_LANDING_RAMP) {
        if (!blind || (s->flow.range_timestamp_us <= l->range_us &&
            now != l->blind_since_us) || !landing_stamp_fresh(l->range_us, now,
                c->max_sample_gap_us)) {
            landing_retry(app, now);
            return;
        }
        l->range_us = s->flow.range_timestamp_us;
        const int stable = landing_imu_stable(app, s, now);
        if (l->state == FLIGHT_LANDING_BLIND_WAIT &&
            now - l->blind_since_us >= FLIGHT_LANDING_BLIND_WAIT_US) {
            if (!stable) { landing_retry(app, now); return; }
            l->state = FLIGHT_LANDING_RAMP;
            l->ramp_rc = app->phase_throttle_rc;
            l->ramp_sent_us = now; /* First decrement after a full 100ms. */
            l->ramp_sent = 1;
        }
        if (l->state == FLIGHT_LANDING_RAMP) {
            if (!stable) { landing_retry(app, now); return; }
            l->tick_authorized = 1;
        }
    }
}

static void landing_apply(FlightApp *app, const SensorSnapshot *s,
                           uint64_t now, MissionStepOutput *out)
{
    FlightLanding *l = &app->normal_landing;
    if (!l->config.enabled || app->inverted_fall_disarm_latched) return;
    if (l->stop_latched) {
        out->control = (ControlIntent){.timestamp_us = now, .valid = 1,
            .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
            .throttle_us_valid = 1, .throttle_us = FLIGHT_LANDING_STOP_RC,
            .arm_valid = 1, .arm = 0};
        out->control_valid = 1;
        const uint64_t observed = s->completed_timestamp_us ? s->completed_timestamp_us : now;
        if (l->stop_sent && observed >= now &&
            s->flight.arm_status_valid && !s->flight.armed &&
            s->flight.arm_status_timestamp_us > l->stop_sent_us &&
            landing_stamp_fresh(s->flight.arm_status_timestamp_us, observed,
                l->config.max_sample_gap_us)) l->disarmed_confirmed = 1;
        return;
    }
    if (!app->safety.pipeline.last_decision.attitude_stable ||
        app->safety.pipeline.last_decision.impact_source != IMPACT_SOURCE_NONE ||
        app->safety.health.attitude.state != HEALTH_SOURCE_FRESH ||
        app->safety.health.gyro.state != HEALTH_SOURCE_FRESH ||
        app->safety.health.msp.state != HEALTH_SOURCE_FRESH ||
        app->safety.recovery.state == RECOVERY_STATE_ATTITUDE) {
        if (l->state != FLIGHT_LANDING_OFF) landing_retry(app, now);
        return;
    }
    if (l->state != FLIGHT_LANDING_RAMP || !l->tick_authorized ||
        !out->control_valid || app->safety.recovery.state != RECOVERY_STATE_LANDING)
        return;
    uint16_t rc = l->ramp_rc;
    if (l->ramp_sent && now >= l->ramp_sent_us &&
        now - l->ramp_sent_us >= FLIGHT_LANDING_RAMP_INTERVAL_US)
        rc = (uint16_t)(rc > FLIGHT_LANDING_STOP_RC + FLIGHT_LANDING_RC_OFFSET ?
            rc - FLIGHT_LANDING_RC_OFFSET : FLIGHT_LANDING_STOP_RC);
    out->control.throttle_us_valid = 1;
    out->control.throttle_us = rc;
    l->selected_rc = rc;
    l->output_selected = 1;
}

static void landing_note_sent(FlightApp *app, uint16_t rc, int disarm)
{
    FlightLanding *l = &app->normal_landing;
    if (l->stop_latched && disarm) {
        if (!l->stop_sent) l->stop_sent_us = app->step_timestamp_us;
        l->stop_sent = 1;
        l->state = FLIGHT_LANDING_STOPPED;
    } else if (l->state == FLIGHT_LANDING_RAMP && l->tick_authorized &&
               l->output_selected) {
        if (rc != l->ramp_rc) l->ramp_sent_us = app->step_timestamp_us;
        l->ramp_rc = rc;
        l->ramp_sent = 1;
        if (rc == FLIGHT_LANDING_STOP_RC) {
            l->stop_latched = 1;
            l->state = FLIGHT_LANDING_DISARM;
        }
    }
}

static int landing_hold_usable(const FlightApp *app)
{
    const PositionHold *hold = bound_hold_state(app);
    return hold && app->landing_hold_confirmed && hold->active &&
        !hold->landing_active && !hold->range_fault && !hold->landed &&
        !hold->horizontal_latched &&
        hold->horizontal.target.mode == HORIZONTAL_TARGET_POSITION &&
        hold->horizontal.target.north == app->landing_hold_north_m &&
        hold->horizontal.target.east == app->landing_hold_east_m;
}

static int read_snapshot(void *context, SensorSnapshot *snapshot,
                         uint64_t now_us)
{
    FlightApp *app = context;
    int rc = sensor_manager_snapshot(app->sensors, snapshot, now_us);
    const uint64_t observed_us = snapshot->completed_timestamp_us ?
        snapshot->completed_timestamp_us : now_us;
    if (rc == 0 && (!observed_us || observed_us < now_us ||
        (app->runtime.last_observation_us &&
         (now_us < app->runtime.last_observation_us ||
          observed_us <= app->runtime.last_observation_us)))) rc = -1;
    if (rc != 0) {
        if (app->inverted_fall_enabled) {
            const InvertedFallInput unavailable = {
                .flight_active = app->flight_protection_latched,
            };
            (void)inverted_fall_detector_step(&app->inverted_fall_detector,
                &unavailable, now_us, &app->inverted_fall_output);
        }
        return rc;
    }

    /* One validated completion clock for guards, task, safety and transmission.
     * Keep snapshot entry/source stamps unchanged; no future-data exemption. */
    app->step_timestamp_us = observed_us;
    const FlightAppStepLimits *limits = &app->step_limits;
    if ((limits->max_gap_us &&
         (observed_us - now_us > limits->max_gap_us ||
          (limits->has_previous_step &&
           (observed_us <= limits->previous_step_us ||
            observed_us - limits->previous_step_us > limits->max_gap_us)))) ||
        (limits->deadline_timeout_us &&
         (observed_us <= limits->deadline_since_us ||
          observed_us - limits->deadline_since_us >= limits->deadline_timeout_us))) {
        app->step_limit_violated = 1;
        flight_app_request_landing(app);
    }
    now_us = observed_us;
    if (app->arm_enabled && !app->flight_protection_latched &&
        flight_arm_step(&app->arm_controller, &app->arm_input, now_us,
                        &app->arm_output) != 0) return -1;
    const uint64_t arm_stamp = snapshot->flight.arm_status_timestamp_us;
    app->arm_feedback_confirmed = (uint8_t)(app->safety_enabled &&
        app->safety.config.health_policy.msp.max_age_us &&
        observed_us >= now_us && snapshot->flight.arm_status_valid &&
        snapshot->flight.armed && arm_stamp && arm_stamp <= observed_us &&
        observed_us - arm_stamp <= app->safety.config.health_policy.msp.max_age_us);
    const uint64_t heading_stamp = snapshot->flight.attitude_timestamp_us;
    app->step_heading_valid = (uint8_t)(app->safety_enabled &&
        snapshot->flight.attitude_valid && isfinite(snapshot->flight.yaw_deg) &&
        heading_stamp && heading_stamp <= now_us &&
        now_us - heading_stamp <= app->safety.config.health_policy.attitude.max_age_us);
    if (app->step_heading_valid) app->step_heading_deg = snapshot->flight.yaw_deg;
    /* Observe the two flight guards before task/generic safety can fail. */
    if (app->airborne_detection_enabled) {
        const uint64_t stamp = snapshot->flow.range_timestamp_us;
        const AirborneInput input = {
            .range_mm = snapshot->flow.distance_mm,
            .range_timestamp_us = stamp,
            .range_usable = (uint8_t)(snapshot->flow.range_valid && stamp &&
                stamp <= now_us && now_us - stamp <=
                    app->safety.config.health_policy.range.max_age_us &&
                snapshot->flow.range_quality >=
                    app->safety.config.evidence_policy.range_quality_min),
        };
        if (airborne_detector_step(&app->airborne_detector,
                                   &app->airborne_config, &input, now_us,
                                   &app->airborne_output) != 0) return -1;
        if (app->airborne_output.airborne)
            flight_app_set_aircraft_state(app, 1,
                app->safety.config.position_hold_available);
    }
    if (app->arm_enabled && app->flight_protection_latched &&
        !app->arm_feedback_confirmed && !app->inverted_fall_disarm_latched)
        flight_app_request_landing(app);
    if (app->inverted_fall_enabled) {
        const uint64_t stamp = snapshot->flight.attitude_timestamp_us;
        const InvertedFallInput input = {
            .roll_deg = snapshot->flight.roll_deg,
            .pitch_deg = snapshot->flight.pitch_deg,
            .attitude_valid = (uint8_t)(snapshot->flight.attitude_valid &&
                stamp && stamp <= now_us && now_us - stamp <=
                    app->safety.config.health_policy.attitude.max_age_us),
            .flight_active = app->flight_protection_latched,
        };
        if (inverted_fall_detector_step(&app->inverted_fall_detector,
                                        &input, now_us,
                                        &app->inverted_fall_output) != 0)
            return -1;
        if (app->inverted_fall_output.request_disarm)
            app->inverted_fall_disarm_latched = 1;
    }
    return 0;
}

static int send_control_with_arm_output(FlightApp *app,
                                        const ControlIntent *control,
                                        const FlightArmOutput *arm_output)
{
    ControlIntent merged = *control;
    MspControlOutputConfig config = app->output_config;
    FlightLanding *landing = &app->normal_landing;
    const int landing_stop = landing->config.enabled && landing->stop_latched &&
        !app->inverted_fall_disarm_latched;
    const int landing_ramp = landing->config.enabled && landing->tick_authorized &&
        landing->output_selected && landing->state == FLIGHT_LANDING_RAMP &&
        app->safety.recovery.state == RECOVERY_STATE_LANDING &&
        control->throttle_us_valid && control->throttle_us == landing->selected_rc;
    if (app->inverted_fall_disarm_latched) {
        /* The host INVERTED in-flight motor-stop exception. Do not let invalid
         * attitude/control fields prevent the already-latched stop command. */
        merged = (ControlIntent){
            .timestamp_us = control->timestamp_us,
            .roll_pitch_mode = config.roll_pitch_mode,
            .valid = 1, .arm_valid = 1, .arm = 0,
            .throttle_us_valid = 1,
            .throttle_us = app->arm_controller.config.throttle_low_us,
        };
        config.include_arm_aux1 = 1;
    } else if (landing_stop) {
        merged = (ControlIntent){.timestamp_us = control->timestamp_us,
            .roll_pitch_mode = config.roll_pitch_mode, .valid = 1,
            .arm_valid = 1, .arm = 0, .throttle_us_valid = 1,
            .throttle_us = FLIGHT_LANDING_STOP_RC};
        config.include_arm_aux1 = 1;
    } else if (app->flight_protection_latched) {
        /* Outside the explicit normal-landing stop latch, no ordinary
         * mission/safety/ARM-health path may emit DISARM or
         * reassert ARM over the receiver. Omission is not proof of FC release. */
        if (control->arm_valid && !control->arm) return -1;
        merged.arm = 0;
        merged.arm_valid = 0;
        config.include_arm_aux1 = 0;
    } else if (app->arm_enabled) {
        /* Never overwrite a fresh receiver/manual ARM with ground DISARM.
         * This refuses the frame; it does not adopt a manual flight. */
        if (app->takeoff_ramp_enabled && app->arm_feedback_confirmed &&
            !arm_output->arm) return -1;
        FlightArmOutput gated = *arm_output;
        if (!app->arm_feedback_confirmed || app->landing_requested) {
            gated.force_low_throttle = 1;
            gated.throttle_us = app->arm_controller.config.throttle_low_us;
        }
        if (flight_arm_apply_output(&gated, &merged) != 0) return -1;
    }

    const uint8_t throttle_authorized = (uint8_t)(
        app->flight_protection_latched || (app->arm_enabled &&
        !app->landing_requested &&
        app->arm_feedback_confirmed && arm_output->arm &&
        !arm_output->force_low_throttle &&
        app->arm_input.mission_throttle_authorized));
    const uint8_t phase_override = (uint8_t)(
        !app->inverted_fall_disarm_latched && !landing_stop && !landing_ramp &&
        throttle_authorized &&
        ((app->throttle_phase == FLIGHT_THROTTLE_TAKEOFF &&
          app->arm_feedback_confirmed &&
          !app->landing_requested &&
          app->safety.recovery.state == RECOVERY_STATE_IDLE) ||
         (app->throttle_phase == FLIGHT_THROTTLE_LANDING &&
          app->safety.recovery.state == RECOVERY_STATE_LANDING)));
    MspRcCommand encoded;
    /* Validate the admitted control before any RC override can mask a bad
     * thrust or explicit stop command. ARM's ground-low output stays intact. */
    if (msp_control_output_encode(&merged, &config, &encoded) != 0) return -1;
    if (app->flight_protection_latched &&
        !app->inverted_fall_disarm_latched && !landing_stop && !landing_ramp &&
        control->throttle_us_valid &&
        control->throttle_us <= config.throttle_min_us) return -1;
    if (phase_override) {
        if (!app->phase_throttle_valid ||
            app->phase_throttle_rc <= config.throttle_min_us ||
            app->phase_throttle_rc > config.throttle_max_us) return -1;
        merged.throttle_us_valid = 1;
        merged.throttle_us = app->phase_throttle_rc;
        if (app->takeoff_ramp_enabled &&
            app->throttle_phase == FLIGHT_THROTTLE_TAKEOFF) {
            uint16_t next = app->takeoff_ramp_sent ?
                app->takeoff_ramp_rc : app->arm_controller.config.throttle_low_us;
            if (app->takeoff_ramp_sent &&
                app->step_timestamp_us >= app->takeoff_ramp_sent_us &&
                app->step_timestamp_us - app->takeoff_ramp_sent_us >= 100000)
                next = (uint16_t)(next + 50);
            if (next > app->phase_throttle_rc) next = app->phase_throttle_rc;
            merged.throttle_us = next;
        }
        encoded.channels[2] = merged.throttle_us;
    }
    float feedback_rc = encoded.channels[2];
    if (config.hover_anchor_enabled && throttle_authorized &&
        !app->inverted_fall_disarm_latched && !phase_override &&
        !landing_stop && !landing_ramp &&
        !merged.throttle_us_valid) {
        /* Never use slew to hide a requested minimum/stop. The existing
         * feedback force slew is also retained; this bounds phase handoff. */
        if (encoded.channels[2] <= config.throttle_min_us) return -1;
        if (app->feedback_throttle_initialized) {
            if (app->step_timestamp_us <= app->last_sent_throttle_timestamp_us)
                return -1;
            const float dt = fminf(0.1f,
                (app->step_timestamp_us - app->last_sent_throttle_timestamp_us) * 1e-6f);
            const float slope = (config.throttle_max_us - config.throttle_min_us) /
                                (config.thrust_max_n - config.thrust_min_n);
            /* Reuse inherited Z force slew: -2.5/+3.5 N/s in RC units.
             * Fractional state prevents quantization from freezing fast ticks. */
            feedback_rc = fminf(app->feedback_throttle_rc +
                ALTITUDE_THRUST_SLEW_UP_N_S * slope * dt,
                fmaxf(app->feedback_throttle_rc -
                    ALTITUDE_THRUST_SLEW_DOWN_N_S * slope * dt, feedback_rc));
        }
        merged.throttle_us_valid = 1;
        merged.throttle_us = (uint16_t)lroundf(feedback_rc);
        encoded.channels[2] = merged.throttle_us;
    }
    if (app->flight_protection_latched &&
        !app->inverted_fall_disarm_latched && !landing_stop && !landing_ramp &&
        encoded.channels[2] <= config.throttle_min_us) return -1;
    /* Protect even a failed/partially written first flight frame. Never go
     * back to ground DISARM merely because transport reports an error. */
    if (app->arm_enabled && !app->inverted_fall_disarm_latched &&
        throttle_authorized && encoded.channels[2] > config.throttle_min_us) {
        if (app->throttle_phase == FLIGHT_THROTTLE_TAKEOFF &&
            !app->takeoff_heading_sampled) {
            app->takeoff_heading_sampled = 1;
            app->takeoff_heading_valid = app->step_heading_valid;
            if (app->step_heading_valid)
                app->takeoff_heading_deg = app->step_heading_deg;
        }
        if (app->blind_takeoff_enabled && !app->blind_takeoff_consumed &&
            !app->blind_takeoff_started &&
            app->throttle_phase == FLIGHT_THROTTLE_TAKEOFF) {
            app->blind_takeoff_started = 1;
            app->blind_takeoff_since_us = app->step_timestamp_us;
        }
        app->flight_protection_latched = 1;
    }
    landing->attempted_this_tick = 1;
    const int rc = msp_control_output_send(app->msp, &merged, &config);
    if (rc == 0) {
        if (phase_override && app->takeoff_ramp_enabled &&
            app->throttle_phase == FLIGHT_THROTTLE_TAKEOFF) {
            if (!app->takeoff_ramp_sent ||
                app->takeoff_ramp_rc != encoded.channels[2])
                app->takeoff_ramp_sent_us = app->step_timestamp_us;
            app->takeoff_ramp_rc = encoded.channels[2];
            app->takeoff_ramp_sent = 1;
        }
        app->last_sent_throttle_rc = encoded.channels[2];
        app->last_sent_throttle_timestamp_us = app->step_timestamp_us;
        app->feedback_throttle_rc = feedback_rc;
        app->feedback_throttle_initialized = 1;
        app->hover_sample_available = (uint8_t)(
            app->throttle_phase == FLIGHT_THROTTLE_FEEDBACK &&
            throttle_authorized && !app->landing_requested &&
            !app->inverted_fall_disarm_latched);
        if (!app->inverted_fall_disarm_latched)
            landing_note_sent(app, encoded.channels[2], landing_stop);
    }
    if (rc == 0 && app->inverted_fall_disarm_latched)
        inverted_fall_detector_note_stop_sent(&app->inverted_fall_detector,
                                              app->step_timestamp_us);
    return rc;
}

static void request_landing(FlightApp *app, MissionStepOutput *output)
{
    flight_app_request_landing(app);
    output->request_landing = 1;
    output->cancel_forward = 1;
}

static int blind_posture_usable(const FlightApp *app, const SensorSnapshot *snapshot)
{
    if (!app->safety.pipeline.last_decision.attitude_stable ||
        app->safety.health.attitude.state != HEALTH_SOURCE_FRESH ||
        app->safety.health.gyro.state != HEALTH_SOURCE_FRESH ||
        app->safety.health.msp.state != HEALTH_SOURCE_FRESH ||
        !snapshot->flight.attitude_valid || !snapshot->flight.gyro_valid) return 0;
    const float roll = snapshot->flight.roll_deg, pitch = snapshot->flight.pitch_deg;
    if (!isfinite(roll) || !isfinite(pitch) || fabsf(roll) > 60 || fabsf(pitch) > 60 ||
        cosf(roll * 0.01745329252f) * cosf(pitch * 0.01745329252f) <
            cosf(25.0f * 0.01745329252f)) return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(snapshot->flight.gyro_rad_s[i]) ||
            fabsf(snapshot->flight.gyro_rad_s[i]) > 30.0f) return 0;
    return 1;
}

static int blind_clearance_ceiling(const FlightApp *app,
                                    const SensorSnapshot *snapshot, uint64_t now_us)
{
    /* Range may recover before XY. Do not keep climbing through the target
     * while waiting for flow. This is a ceiling check, not a second Z loop. */
    const OpticalFlowSample *flow = &snapshot->flow;
    const uint64_t stamp = flow->range_timestamp_us;
    if (flow->range_valid && flow->range_quality &&
        flow->range_quality >= app->safety.config.evidence_policy.range_quality_min &&
        stamp && stamp <= now_us && now_us - stamp <=
            app->safety.config.health_policy.range.max_age_us &&
        flow->distance_mm >= 80 && flow->distance_mm <= 6000) {
        const float vertical = flow->distance_mm * 0.001f *
            cosf(snapshot->flight.roll_deg * 0.01745329252f) *
            cosf(snapshot->flight.pitch_deg * 0.01745329252f);
        return isfinite(vertical) && vertical >= app->blind_takeoff_max_clearance_m;
    }
    return 0;
}

static void supply_blind_takeoff(FlightApp *app, const SensorSnapshot *snapshot,
                                 uint64_t now_us, MissionStepOutput *output)
{
    if (!app->safety.takeoff_entry_window || !blind_entry_wait(app, output) ||
        app->safety.recovery.state != RECOVERY_STATE_IDLE || !now_us ||
        !blind_posture_usable(app, snapshot)) return;
    const int authorized = app->arm_feedback_confirmed && app->arm_output.arm &&
        !app->arm_output.force_low_throttle && app->arm_input.sensors_ok &&
        app->arm_input.msp_ok && !app->arm_input.manual_stop &&
        app->arm_input.mission_throttle_authorized;
    if (app->flight_protection_latched && !authorized) {
        request_landing(app, output);
        return; /* Never introduce a ground-low frame into protected flight. */
    }
    output->control = (ControlIntent){
        .timestamp_us = now_us, .valid = 1,
        .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .throttle_us_valid = 1,
        .throttle_us = authorized ? app->phase_throttle_rc :
                                   app->arm_controller.config.throttle_low_us,
    };
    output->control_valid = 1;
    output->state = MISSION_STATE_RUNNING;
    output->waiting_for_position_entry = 0;
    output->request_position_hold = 0; /* No XY observation/anchor claim. */
}

static void supply_unobserved_landing(FlightApp *app,
                                      const SensorSnapshot *snapshot,
                                      uint64_t now_us,
                                      MissionStepOutput *output)
{
    /* A fresh safety-selected command, not replay of a failed task or a
     * fictitious range/XY estimate. Level ANGLE + zero yaw + frozen hover-70
     * is only an open-loop descent attempt, with no touchdown claim. */
    if (!app->flight_protection_latched || app->inverted_fall_disarm_latched ||
        !app->arm_feedback_confirmed ||
        !app->position_hold_recovery_enabled || !app->landing_requested ||
        app->safety.recovery.state != RECOVERY_STATE_LANDING ||
        !app->safety.pipeline.last_decision.attitude_stable ||
        output->control_valid || !app->phase_throttle_valid ||
        app->throttle_phase != FLIGHT_THROTTLE_LANDING ||
        !app->hover_throttle_valid ||
        app->output_config.roll_pitch_mode != CONTROL_ROLL_PITCH_ANGLE ||
        app->phase_throttle_rc <= app->output_config.throttle_min_us ||
        app->phase_throttle_rc > app->output_config.throttle_max_us ||
        app->safety.health.attitude.state != HEALTH_SOURCE_FRESH ||
        app->safety.health.gyro.state != HEALTH_SOURCE_FRESH ||
        app->safety.health.msp.state != HEALTH_SOURCE_FRESH ||
        !snapshot->flight.attitude_valid || !snapshot->flight.gyro_valid ||
        !now_us) return;

    const float roll = snapshot->flight.roll_deg;
    const float pitch = snapshot->flight.pitch_deg;
    if (!isfinite(roll) || !isfinite(pitch) || fabsf(roll) > 60 || fabsf(pitch) > 60 ||
        cosf(roll * 0.01745329252f) * cosf(pitch * 0.01745329252f) <
            cosf(25.0f * 0.01745329252f)) return;

    const ControlIntent descent = {
        .timestamp_us = now_us, .valid = 1,
        .roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE,
        .throttle_us_valid = 1, .throttle_us = app->phase_throttle_rc,
    };
    app->safety.recovery.control = descent;
    app->safety.recovery.control_valid = 1;
    output->control = descent;
    output->control_valid = 1;
    output->request_landing = 1;
    output->cancel_forward = 1;
    output->request_position_hold = 0; /* No fictitious horizontal hold. */
    output->waiting_for_position_entry = 0;
}

static int apply_safety(void *context,
                        const SensorSnapshot *snapshot,
                        uint64_t now_us,
                        MissionStepOutput *task_output)
{
    FlightApp *app = context;
    if (!app || !snapshot || !task_output) return -1;

    landing_observe(app, snapshot, now_us, task_output);

    /* Deadline is checked before the output of even the first usable control
     * tick. A late packet cannot extend/restart an already expired launch. */
    if (app->blind_takeoff_enabled && !app->blind_takeoff_consumed &&
        app->blind_takeoff_started &&
        (now_us <= app->blind_takeoff_since_us ||
         now_us - app->blind_takeoff_since_us >= app->blind_takeoff_timeout_us))
        request_landing(app, task_output);
    if (blind_entry_wait(app, task_output) &&
        blind_clearance_ceiling(app, snapshot, now_us))
        request_landing(app, task_output);
    const uint8_t entry_wait = (uint8_t)blind_entry_wait(app, task_output);
    app->safety.takeoff_entry_window = entry_wait;
    if (app->blind_takeoff_enabled && !entry_wait &&
        bound_hold_state(app) && bound_hold_state(app)->active)
        app->blind_takeoff_consumed = 1;

    if (app->flight_protection_latched &&
        !app->inverted_fall_disarm_latched &&
        (app->landing_requested || (!task_output->control_valid && !entry_wait) ||
         task_output->state == MISSION_STATE_FAILED ||
         (task_output->waiting_for_position_entry && !entry_wait) ||
         task_output->state == MISSION_STATE_ABORTED || task_output->fault_code ||
         (app->arm_enabled && (!app->arm_input.sensors_ok ||
          !app->arm_input.msp_ok || app->arm_input.manual_stop ||
          !app->arm_input.mission_throttle_authorized))))
        request_landing(app, task_output);

    /* The task has already consumed this snapshot. Degraded XY cannot be a
     * fresh forward command, including short grace before a generic fault.
     * Request before classification so qualified level descent can be selected
     * on the SAME tick without calling the safety pipeline twice. */
    if (app->horizontal_motion_active &&
        (!bound_hold_state(app) ||
         bound_hold_state(app)->horizontal_mode != HOLD_HORIZONTAL_POSITION))
        request_landing(app, task_output);

    /* Preserve the real position-hold controller result before the generic
     * safety override pauses mission output. It is eligible only when the
     * bound task is the known PositionHoldTask and emitted a complete control. */
    uint8_t hold_control_available = (uint8_t)(
        app->position_hold_recovery_enabled && app->airborne &&
        (app->runtime.task.capabilities &
         MISSION_TASK_CAPABILITY_POSITION_HOLD) != 0 &&
        task_output->request_position_hold && task_output->control_valid &&
        task_output->control.valid && task_output->control.thrust_valid);
    const ControlIntent hold_control = task_output->control;

    int rc = safety_runtime_apply(&app->safety, snapshot, now_us,
                                  task_output);
    if (rc != 0) return rc;
    /* A controller's fixed source-age limit can be looser than this app's
     * explicit health policy. Acquisition time counts for both: stale posture
     * must not regain permission through the recovery forwarding path. */
    hold_control_available = (uint8_t)(hold_control_available &&
        app->safety.health.attitude.state == HEALTH_SOURCE_FRESH &&
        app->safety.health.gyro.state == HEALTH_SOURCE_FRESH);
    if (task_output->request_landing || app->safety.landing_requested)
        request_landing(app, task_output);

    /* The computed hold_control still pursues the pre-safety moving target.
     * Never forward it as recovery/landing control on this cancellation tick.
     * No second task/PID/sensor pass: subsequent ticks compute zero-velocity
     * braking; this tick may use the existing qualified level descent only. */
    if (app->horizontal_motion_active &&
        (app->safety.recovery.state != RECOVERY_STATE_IDLE ||
         task_output->cancel_forward ||
         app->safety.health.range.state != HEALTH_SOURCE_FRESH ||
         app->safety.health.flow.state != HEALTH_SOURCE_FRESH ||
         app->safety.health.gyro.state != HEALTH_SOURCE_FRESH ||
         app->safety.health.attitude.state != HEALTH_SOURCE_FRESH ||
         app->safety.health.msp.state != HEALTH_SOURCE_FRESH ||
         !bound_hold_state(app) ||
         bound_hold_state(app)->horizontal_mode != HOLD_HORIZONTAL_POSITION))
        request_landing(app, task_output);
    if (app->horizontal_motion_cancel_pending) {
        hold_control_available = 0;
        task_output->control_valid = 0;
        memset(&task_output->control, 0, sizeof(task_output->control));
        app->horizontal_motion_cancel_pending = 0;
    }

    if (hold_control_available &&
        (app->safety.recovery.state == RECOVERY_STATE_ATTITUDE ||
         app->safety.recovery.state == RECOVERY_STATE_POSITION_HOLD ||
         (app->safety.recovery.state == RECOVERY_STATE_LANDING &&
          app->phase_throttle_valid && landing_hold_usable(app)))) {
        app->safety.recovery.control = hold_control;
        app->safety.recovery.control_valid = 1;
        task_output->control = hold_control;
        task_output->control_valid = 1;
    }
    supply_blind_takeoff(app, snapshot, now_us, task_output);
    supply_unobserved_landing(app, snapshot, now_us, task_output);
    landing_apply(app, snapshot, now_us, task_output);
    return 0;
}

static int send_control(void *context, const ControlIntent *control)
{
    FlightApp *app = context;
    return send_control_with_arm_output(app, control, &app->arm_output);
}

static int send_ground_disarm_or_inverted_stop(FlightApp *app, uint64_t now_us)
{
    if (app->flight_protection_latched &&
        !app->inverted_fall_disarm_latched) return -1;
    ControlIntent safe = {0};
    safe.timestamp_us = now_us;
    safe.roll_pitch_mode = app->output_config.roll_pitch_mode;
    FlightArmOutput disarmed = app->arm_output;
    safe.valid = 1;
    disarmed.arm = 0;
    disarmed.throttle_us = app->arm_controller.config.throttle_low_us;
    disarmed.arm_valid = 1;
    disarmed.force_low_throttle = 1;
    return send_control_with_arm_output(app, &safe, &disarmed);
}

static int reopen_sensor_flow_serial(void *context)
{
    return sensor_manager_reopen_flow_serial((SensorManager *)context);
}

int flight_app_init(FlightApp *app,
                    SensorManager *sensors,
                    msp_client_t *msp,
                    const MissionTask *task,
                    const MspControlOutputConfig *output_config)
{
    if (!app || !sensors || !msp || !task || !task->step || !output_config)
        return -1;
    memset(app, 0, sizeof(*app));
    app->sensors = sensors;
    app->msp = msp;
    app->output_config = *output_config;
    app->runtime.sensor_context = app;
    app->runtime.read_snapshot = read_snapshot;
    app->runtime.task = *task;
    app->runtime.control_context = app;
    app->runtime.send_control = send_control;
    return 0;
}

int flight_app_step_with_limits(FlightApp *app, uint64_t now_us,
                                const FlightAppStepLimits *limits,
                                MissionStepOutput *output)
{
    if (!app || !output) return -1;
    app->step_limits = limits ? *limits : (FlightAppStepLimits){0};
    app->step_limit_violated = 0;
    /* On a failed/retrograde read, never move an already-observed clock back.
     * No sensor validity is granted by this error-path timestamp. */
    app->step_timestamp_us = now_us < app->runtime.last_observation_us ?
        app->runtime.last_observation_us : now_us;
    app->hover_sample_available = 0;
    app->arm_feedback_confirmed = 0;
    app->step_heading_valid = 0;
    app->normal_landing.tick_authorized = 0;
    app->normal_landing.output_selected = 0;
    app->normal_landing.attempted_this_tick = 0;
    app->safety.landing_retry_window = 0;

    if (app->inverted_fall_disarm_latched)
        app->arm_input.manual_stop = 1;

    if (app->airborne) app->flight_protection_latched = 1;

    if (app->flight_protection_latched && !app->inverted_fall_disarm_latched &&
        app->arm_enabled && (!app->arm_input.sensors_ok ||
        !app->arm_input.msp_ok || app->arm_input.manual_stop ||
        !app->arm_input.mission_throttle_authorized)) {
        flight_app_request_landing(app);
    }

    int rc = flight_runtime_step(&app->runtime, now_us, output);
    now_us = app->step_timestamp_us;
    if (app->normal_landing.config.enabled && app->landing_requested &&
        !app->normal_landing.stop_latched &&
        (rc != 0 || !app->runtime.control_sent))
        landing_retry(app, now_us);
    if (app->landing_requested && !app->inverted_fall_disarm_latched)
        request_landing(app, output);
    if (app->inverted_fall_disarm_latched && !app->runtime.control_sent) {
        int stop_rc = send_ground_disarm_or_inverted_stop(app, now_us);
        if (rc == 0 && stop_rc != 0) rc = -6;
    } else if (app->normal_landing.stop_latched &&
               !app->inverted_fall_disarm_latched &&
               !app->runtime.control_sent && !app->normal_landing.attempted_this_tick) {
        /* Already successfully submitted minimum RC: latch prevents renewed
         * thrust/re-ARM even if subsequent snapshot/task processing fails. */
        const ControlIntent stop = {.timestamp_us = now_us, .valid = 1};
        if (send_control_with_arm_output(app, &stop, &app->arm_output) != 0 && !rc)
            rc = -6;
    } else if (app->flight_protection_latched &&
               !app->inverted_fall_disarm_latched &&
               (rc != 0 || !output->control_valid)) {
        request_landing(app, output);
        /* Missing valid control is a real flight blocker, not a reason to
         * invent throttle or motor-stop commands. Do not replay old control. */
        if (rc == 0 && !app->runtime.control_sent) rc = -7;
    } else if (app->arm_enabled && !app->runtime.control_sent &&
        (rc != 0 || !output->control_valid)) {
        int safe_rc = send_ground_disarm_or_inverted_stop(app, now_us);
        if (rc == 0 && safe_rc != 0) rc = -6;
    }
    if (app->inverted_fall_disarm_latched &&
        app->inverted_fall_detector.stop_sent &&
        now_us >= app->inverted_fall_detector.stop_sent_us &&
        now_us - app->inverted_fall_detector.stop_sent_us >=
            INVERTED_FALL_INSPECTION_WAIT_US)
        app->inverted_fall_output.inspection_required = 1;

    FlightLanding *l = &app->normal_landing;
    if (l->config.enabled && l->state == FLIGHT_LANDING_RETRY_CLIMB &&
        app->safety.landing_retry_window && rc == 0 && app->runtime.control_sent &&
        app->safety.recovery.state == RECOVERY_STATE_POSITION_HOLD &&
        !app->inverted_fall_disarm_latched) {
        const PositionHoldTask *task = app->runtime.task.context;
        const PositionHold *h = &task->controller.core;
        const FlightLandingConfig *c = &l->config;
        const int stable = fabsf(h->height_m - task->controller.takeoff_clearance_m -
                FLIGHT_LANDING_RETRY_HEIGHT_M) <= c->height_tolerance_m &&
            fabsf(h->vertical_speed_m_s) <= c->vertical_speed_tolerance_m_s &&
            hypotf(h->position_north_m - l->retry_north_m,
                   h->position_east_m - l->retry_east_m) <= c->position_tolerance_m &&
            hypotf(h->velocity_north_m_s, h->velocity_east_m_s) <=
                c->horizontal_speed_tolerance_m_s;
        const uint64_t range_us = h->vertical.last_accepted_ms * 1000ULL;
        const uint64_t flow_us = h->last_sample_ms * 1000ULL;
        if (!stable) l->stable_candidate = 0;
        else if (range_us > l->retry_range_us && flow_us > l->retry_flow_us) {
            if ((l->retry_range_us && range_us - l->retry_range_us >
                    c->max_sample_gap_us) ||
                (l->retry_flow_us && flow_us - l->retry_flow_us >
                    c->max_sample_gap_us)) l->stable_candidate = 0;
            l->retry_range_us = range_us;
            l->retry_flow_us = flow_us;
            if (!l->stable_candidate) {
                l->stable_candidate = 1;
                l->stable_since_us = now_us;
            } else if (now_us - l->stable_since_us >= c->stable_confirm_us) {
                app->landing_hold_confirmed = 1;
                app->landing_hold_north_m = l->retry_north_m;
                app->landing_hold_east_m = l->retry_east_m;
                l->state = FLIGHT_LANDING_DESCENT;
                l->descent_since_us = l->range_us = 0;
                l->last_descent_us = 0;
                l->descent_seen = l->stable_candidate = 0;
                l->attitude_us = l->gyro_us = l->accel_us = 0;
                app->safety.landing_retry_window = 0;
            }
        }
    }
    return rc != 0 ? rc : app->step_limit_violated ? -8 : 0;
}

int flight_app_step(FlightApp *app, uint64_t now_us, MissionStepOutput *output)
{
    return flight_app_step_with_limits(app, now_us, NULL, output);
}

int flight_app_begin_takeoff(FlightApp *app, uint16_t initial_hover_rc)
{
    if (!app || !app->arm_enabled || !app->safety_enabled ||
        !app->sensors->arm_feedback_enabled ||
        !app->safety.config.health_policy.msp.max_age_us ||
        app->flight_protection_latched || app->landing_requested ||
        app->inverted_fall_disarm_latched ||
        app->throttle_phase != FLIGHT_THROTTLE_FEEDBACK ||
        !hover_rc_usable(app, initial_hover_rc)) return -1;
    /* Nominal support is a controller coordinate, not measured current mass.
     * Anchor does not change PID/estimator state or certify the force slope. */
    MspControlOutputConfig anchored = app->output_config;
    anchored.hover_anchor_enabled = 1;
    anchored.hover_reference_n = FLIGHT_MASS_KG * 9.81f;
    anchored.hover_reference_rc = initial_hover_rc;
    const ControlIntent probe = {.valid = 1, .arm_valid = 1,
        .roll_pitch_mode = anchored.roll_pitch_mode, .thrust_valid = 1,
        .thrust_n = anchored.hover_reference_n};
    MspRcCommand encoded;
    if (msp_control_output_encode(&probe, &anchored, &encoded) != 0) return -1;
    app->output_config = anchored;
    app->hover_throttle_rc = initial_hover_rc;
    app->hover_throttle_valid = 1;
    app->phase_throttle_rc = initial_hover_rc + FLIGHT_TAKEOFF_RC_OFFSET;
    app->phase_throttle_valid = 1;
    app->throttle_phase = FLIGHT_THROTTLE_TAKEOFF;
    app->hover_sample_available = 0;
    return 0;
}

int flight_app_begin_blind_takeoff(FlightApp *app, uint16_t initial_hover_rc,
                                  uint64_t timeout_us, float max_clearance_m)
{
    if (!app || !timeout_us || !isfinite(max_clearance_m) ||
        max_clearance_m < 0.08f || max_clearance_m > 5.8f ||
        app->blind_takeoff_enabled || !app->position_hold_recovery_enabled ||
        !app->airborne_detection_enabled || !app->inverted_fall_enabled ||
        app->output_config.roll_pitch_mode != CONTROL_ROLL_PITCH_ANGLE ||
        app->runtime.task.step != position_hold_task_step ||
        !app->runtime.task.context ||
        app->safety.recovery.state != RECOVERY_STATE_IDLE) return -1;
    const PositionHoldTask *task = app->runtime.task.context;
    const PositionHoldController *controller = &task->controller;
    if (!controller->takeoff_reference_set || controller->initialized ||
        controller->core.active || controller->core.range_fault ||
        controller->core.landing_active || controller->core.landed ||
        controller->core.horizontal.target.mode != HORIZONTAL_TARGET_POSITION ||
        controller->core.horizontal.target.north != 0 ||
        controller->core.horizontal.target.east != 0 ||
        max_clearance_m <= controller->takeoff_clearance_m) return -1;
    if (flight_app_begin_takeoff(app, initial_hover_rc) != 0) return -1;
    app->blind_takeoff_enabled = 1;
    app->blind_takeoff_timeout_us = timeout_us;
    app->blind_takeoff_max_clearance_m = max_clearance_m;
    return 0;
}

int flight_app_finish_takeoff(FlightApp *app)
{
    if (!app || !app->airborne || app->landing_requested ||
        app->inverted_fall_disarm_latched ||
        app->throttle_phase != FLIGHT_THROTTLE_TAKEOFF) return -1;
    app->throttle_phase = FLIGHT_THROTTLE_FEEDBACK;
    app->phase_throttle_valid = 0;
    app->hover_sample_available = 0;
    return 0;
}

int flight_app_confirm_hover(FlightApp *app)
{
    if (!app || !app->airborne || !app->runtime.control_sent ||
        !app->hover_sample_available || app->landing_requested ||
        app->inverted_fall_disarm_latched ||
        app->throttle_phase != FLIGHT_THROTTLE_FEEDBACK ||
        !hover_rc_usable(app, app->last_sent_throttle_rc)) return -1;
    const PositionHold *hold = bound_hold_state(app);
    if (hold && (!hold->active || hold->landing_active || hold->range_fault ||
        hold->landed || hold->horizontal_latched ||
        hold->horizontal.target.mode != HORIZONTAL_TARGET_POSITION)) return -1;
    app->hover_throttle_rc = app->last_sent_throttle_rc;
    app->hover_throttle_valid = 1;
    app->landing_hold_confirmed = (uint8_t)(hold != NULL);
    if (hold) {
        app->landing_hold_north_m = hold->horizontal.target.north;
        app->landing_hold_east_m = hold->horizontal.target.east;
    }
    return 0;
}

int flight_app_begin_horizontal_motion(FlightApp *app)
{
    if (!app || !app->takeoff_heading_valid || app->horizontal_motion_active ||
        app->horizontal_motion_cancelled || !app->hover_sample_available ||
        !app->runtime.control_sent || app->landing_requested ||
        app->inverted_fall_disarm_latched || !app->arm_feedback_confirmed ||
        app->throttle_phase != FLIGHT_THROTTLE_FEEDBACK ||
        app->safety.recovery.state != RECOVERY_STATE_IDLE ||
        !landing_hold_usable(app)) return -1;
    app->horizontal_motion_active = 1;
    /* A moving waypoint is NOT a confirmed stationary landing anchor. */
    app->landing_hold_confirmed = 0;
    return 0;
}

int flight_app_finish_horizontal_motion(FlightApp *app)
{
    if (!app || !app->horizontal_motion_active ||
        app->horizontal_motion_cancelled || app->landing_requested ||
        !app->hover_sample_available || !app->runtime.control_sent ||
        !landing_hold_usable(app)) return -1;
    app->horizontal_motion_active = 0;
    return 0;
}

void flight_app_request_landing(FlightApp *app)
{
    if (!app) return;
    if (app->horizontal_motion_active) {
        /* Cancellation must work even after XY admission is lost; this is a
         * target clear, never resetting estimators, trim, Z or takeoff origin.
         * Zero velocity avoids inventing a fresh absolute position anchor. */
        PositionHoldTask *task = app->runtime.task.context;
        task->controller.core.horizontal.target = (HorizontalTarget){
            .mode = HORIZONTAL_TARGET_VELOCITY,
        };
        app->horizontal_motion_active = 0;
        app->horizontal_motion_cancelled = 1;
        app->horizontal_motion_cancel_pending = 1;
        app->landing_hold_confirmed = 0;
    }
    if (!app->landing_requested) {
        app->throttle_phase = FLIGHT_THROTTLE_LANDING;
        app->phase_throttle_valid = (uint8_t)(app->hover_throttle_valid &&
            hover_rc_usable(app, app->hover_throttle_rc));
        if (app->phase_throttle_valid)
            app->phase_throttle_rc =
                app->hover_throttle_rc - FLIGHT_LANDING_RC_OFFSET;
        app->hover_sample_available = 0;
        if (app->normal_landing.config.enabled) {
            app->normal_landing.state = FLIGHT_LANDING_DESCENT;
            /* A confirmed destination is stationary over one landing plane.
             * Lock its already-estimated ground; do not re-zero at retry. */
            if (landing_hold_usable(app)) {
                PositionHoldTask *task = app->runtime.task.context;
                task->controller.core.vertical.ground_locked = 1;
            }
        }
    }
    app->safety.takeoff_entry_window = 0;
    app->landing_requested = 1;
    if (app->safety_enabled) safety_runtime_request_landing(&app->safety);
}

int flight_app_enable_arm(FlightApp *app,
                          const FlightArmConfig *config)
{
    if (!app || !config || app->flight_protection_latched ||
        app->inverted_fall_disarm_latched || !app->output_config.include_throttle ||
        !app->output_config.include_arm_aux1)
        return -1;
    if (flight_arm_init(&app->arm_controller, config) != 0) return -1;
    app->arm_input = (FlightArmInput){0};
    app->arm_output = (FlightArmOutput){0};
    app->arm_enabled = 1;
    return 0;
}

void flight_app_set_arm_input(FlightApp *app,
                              const FlightArmInput *input)
{
    if (!app || !input) return;
    app->arm_input = *input;
}

void flight_app_set_flow_serial_reopen(FlightApp *app,
                                 int (*reopen_flow_serial)(void *context),
                                 void *context)
{
    if (!app) return;
    app->reopen_flow_serial = reopen_flow_serial;
    app->flow_serial_reopen_context = context;
}

void flight_app_bind_sensor_flow_serial_reopen(FlightApp *app)
{
    if (!app) return;
    flight_app_set_flow_serial_reopen(app, reopen_sensor_flow_serial, app->sensors);
}

int flight_app_apply_recovery(FlightApp *app,
                              const RecoveryOutput *recovery)
{
    if (!app || !recovery) return -1;
    if (!recovery->request_flow_serial_reopen) return 0;
    if (!app->reopen_flow_serial) return -2;
    return app->reopen_flow_serial(app->flow_serial_reopen_context);
}

int flight_app_enable_safety(FlightApp *app,
                             const SafetyRuntimeConfig *config)
{
    if (!app || !config || app->flight_protection_latched) return -1;
    if (safety_runtime_init(&app->safety, config) != 0) return -1;
    app->safety_enabled = 1;
    app->runtime.safety_context = app;
    app->runtime.safety_apply = apply_safety;
    if (config->airborne)
        flight_app_set_aircraft_state(app, 1, config->position_hold_available);
    return 0;
}

int flight_app_enable_position_hold_recovery(FlightApp *app,
                                             PositionHoldTask *task)
{
    if (!app || !app->safety_enabled ||
        !app->output_config.include_throttle ||
        !task ||
        (app->runtime.task.capabilities &
         MISSION_TASK_CAPABILITY_POSITION_HOLD) == 0 ||
        app->runtime.task.context != task)
        return -1;
    app->position_hold_recovery_enabled = 1;
    return 0;
}

int flight_app_report_impact_event(FlightApp *app,
                                   uint8_t pending,
                                   uint8_t detector_latched,
                                   uint32_t boot_id,
                                   uint32_t latch_id,
                                   uint32_t event_seq,
                                   ImpactSource source,
                                   FlightImpactObservation *observation)
{
    if (!app || !observation || source == IMPACT_SOURCE_NONE)
        return -1;

    *observation = FLIGHT_IMPACT_OBSERVATION_NONE;
    if (!pending || !detector_latched || latch_id == 0)
        return 0;
    if (!app->safety_enabled)
        return -2;

    MspImpactEventCursor candidate = {
        .initialized = app->impact_cursor_initialized,
        .boot_id = app->impact_boot_id,
        .latch_id = app->impact_latch_id,
        .event_seq = app->impact_event_seq,
    };
    const MspImpactEventStatus status = {
        .flags = MSP_IMPACT_EVENT_FLAG_PENDING,
        .detector_state = MSP_IMPACT_DETECTOR_LATCHED,
        .boot_id = boot_id,
        .latch_id = latch_id,
        .event_seq = event_seq,
    };
    const MspImpactObservation observed =
        msp_impact_event_cursor_observe(&candidate, &status);

    switch (observed) {
    case MSP_IMPACT_OBSERVATION_NEW_LATCH:
        /* Commit only after the safety boundary accepts the event, so a
         * failed report remains retryable. */
        if (safety_runtime_report_impact(&app->safety, source) != 0)
            return -3;
        *observation = FLIGHT_IMPACT_OBSERVATION_NEW_LATCH;
        break;
    case MSP_IMPACT_OBSERVATION_UPDATED_LATCH:
        *observation = FLIGHT_IMPACT_OBSERVATION_UPDATED_LATCH;
        break;
    case MSP_IMPACT_OBSERVATION_DUPLICATE:
        *observation = FLIGHT_IMPACT_OBSERVATION_DUPLICATE;
        break;
    case MSP_IMPACT_OBSERVATION_NONE:
    default:
        return 0;
    }

    app->impact_cursor_initialized = candidate.initialized;
    app->impact_boot_id = candidate.boot_id;
    app->impact_latch_id = candidate.latch_id;
    app->impact_event_seq = candidate.event_seq;
    return 0;
}

void flight_app_set_msp_health(FlightApp *app,
                               const HealthSourceInput *msp_health)
{
    if (!app) return;
    safety_runtime_set_msp_health(&app->safety, msp_health);
}

void flight_app_set_aircraft_state(FlightApp *app,
                                   uint8_t airborne,
                                   uint8_t position_hold_available)
{
    if (!app) return;
    /* A low range/software false is not verified touchdown. No automatic
     * reset or second takeoff has been authorized/implemented. */
    app->airborne = (uint8_t)(app->airborne || airborne);
    if (app->airborne) app->flight_protection_latched = 1;
    if (app->airborne_detection_enabled && !app->airborne)
        airborne_detector_init(&app->airborne_detector);
    safety_runtime_set_aircraft_state(&app->safety, app->airborne,
                                      position_hold_available);
}

const RecoveryOutput *flight_app_recovery_output(const FlightApp *app)
{
    return app ? &app->safety.recovery : NULL;
}

int flight_app_enable_airborne_detection(FlightApp *app,
                                         const AirborneConfig *config)
{
    if (!app || !config || app->flight_protection_latched || !app->safety_enabled ||
        config->range_threshold_mm <= 0 || config->confirm_sample_count == 0 ||
        config->max_sample_gap_us == 0)
        return -1;
    airborne_detector_init(&app->airborne_detector);
    app->airborne_config = *config;
    app->airborne_output = (AirborneOutput){0};
    app->airborne = 0;
    app->airborne_detection_enabled = 1;
    safety_runtime_set_aircraft_state(
        &app->safety, 0, app->safety.config.position_hold_available);
    return 0;
}

int flight_app_enable_inverted_fall(FlightApp *app)
{
    if (!app || app->inverted_fall_enabled || app->inverted_fall_disarm_latched ||
        !app->safety_enabled || !app->arm_enabled ||
        !app->output_config.include_throttle ||
        !app->output_config.include_arm_aux1)
        return -1;
    inverted_fall_detector_init(&app->inverted_fall_detector);
    app->inverted_fall_output = (InvertedFallOutput){0};
    app->inverted_fall_disarm_latched = 0;
    app->inverted_fall_enabled = 1;
    return 0;
}
