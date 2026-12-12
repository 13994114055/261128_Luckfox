#include "takeoff_hover_mission.h"

#include <math.h>

static int config_valid(const TakeoffHoverConfig *c, float clearance)
{
    return c && isfinite(c->target_height_m) && c->target_height_m > 0 &&
        isfinite(c->height_tolerance_m) && c->height_tolerance_m > 0 &&
        c->height_tolerance_m < c->target_height_m &&
        c->target_height_m + clearance >= 0.08f &&
        c->target_height_m + clearance <= 5.8f &&
        isfinite(c->vertical_speed_tolerance_m_s) &&
        c->vertical_speed_tolerance_m_s > 0 &&
        isfinite(c->position_tolerance_m) && c->position_tolerance_m > 0 &&
        isfinite(c->horizontal_speed_tolerance_m_s) &&
        c->horizontal_speed_tolerance_m_s > 0 &&
        c->stable_confirm_us > 0 && c->hover_duration_us > 0 &&
        c->takeoff_timeout_us > 0 &&
        c->blind_takeoff_timeout_us <= c->takeoff_timeout_us &&
        (!c->blind_takeoff_timeout_us ||
         c->target_height_m + clearance - c->height_tolerance_m >= 0.08f) &&
        c->max_observation_gap_us > 0 && c->max_observation_gap_us <= 100000 &&
        isfinite(c->forward_distance_m) && c->forward_distance_m >= 0 &&
        c->forward_distance_m <= POSITION_HOLD_MAX_POSITION_M &&
        (c->forward_distance_m == 0 ?
         (c->forward_target_speed_m_s == 0 &&
          c->forward_max_tracking_error_m == 0 && !c->forward_timeout_us) :
         (isfinite(c->forward_target_speed_m_s) &&
          c->forward_target_speed_m_s > 0 &&
          c->forward_target_speed_m_s <= POSITION_HOLD_MAX_SPEED_M_S &&
          isfinite(c->forward_max_tracking_error_m) &&
          c->forward_max_tracking_error_m > c->position_tolerance_m &&
          c->forward_timeout_us > 0)) &&
        isfinite(c->flow_offset_forward_m) && isfinite(c->flow_offset_left_m) &&
        fabsf(c->flow_offset_forward_m) <= 0.5f &&
        fabsf(c->flow_offset_left_m) <= 0.5f &&
        (c->spin_rate_dps == 0.0f ?
         (c->spin_heading_tolerance_deg == 0.0f && !c->spin_timeout_us) :
         (c->forward_distance_m > 0.0f && isfinite(c->spin_rate_dps) &&
          fabsf(c->spin_rate_dps) >= 30.0f && fabsf(c->spin_rate_dps) <= 180.0f &&
          isfinite(c->spin_heading_tolerance_deg) &&
          c->spin_heading_tolerance_deg >= 2.0f &&
          c->spin_heading_tolerance_deg <= 45.0f &&
          c->spin_timeout_us > 0));
}

int takeoff_hover_mission_start(TakeoffHoverMission *m, FlightApp *app,
                                PositionHoldTask *hold,
                                const TakeoffHoverConfig *config)
{
    if (!m || m->started || !app || !hold ||
        app->runtime.task.context != hold ||
        app->runtime.task.step != position_hold_task_step ||
        !app->position_hold_recovery_enabled ||
        !app->safety.config.position_hold_available ||
        !app->airborne_detection_enabled || !app->inverted_fall_enabled ||
        !hold->controller.takeoff_reference_set || hold->controller.core.active ||
        hold->controller.initialized || hold->controller.core.range_fault ||
        hold->controller.core.landing_active || hold->controller.core.landed ||
        hold->controller.core.horizontal.target.mode != HORIZONTAL_TARGET_POSITION ||
        hold->controller.core.horizontal.target.north != 0 ||
        hold->controller.core.horizontal.target.east != 0 ||
        !config_valid(config, hold->controller.takeoff_clearance_m)) return -1;
    const FlightLanding previous_landing = app->normal_landing;
    if (config->landing.enabled &&
        flight_app_configure_landing(app, &config->landing) != 0) return -1;
    const int begin_rc = config->blind_takeoff_timeout_us ?
        flight_app_begin_blind_takeoff(app, config->calibrated_hover_rc,
            config->blind_takeoff_timeout_us, hold->controller.takeoff_clearance_m +
            config->target_height_m - config->height_tolerance_m) :
        flight_app_begin_takeoff(app, config->calibrated_hover_rc);
    if (begin_rc != 0) {
        app->normal_landing = previous_landing;
        return -1;
    }
    /* Sensor geometry applied LAST: any earlier failure leaves controller
     * state fully unchanged (failed-setter contract). config_valid plus the
     * fresh inactive controller above guarantee acceptance here; a failure
     * is unreachable but still restores the landing config. */
    if (position_hold_controller_set_flow_offset(&hold->controller,
            config->flow_offset_forward_m, config->flow_offset_left_m) != 0) {
        app->normal_landing = previous_landing;
        return -1;
    }
    /* Preconditions above match the once-only entry-wait setter. No new
     * control task or second sensor/safety pass is installed. */
    (void)position_hold_task_wait_for_entry(hold);
    *m = (TakeoffHoverMission){
        .app = app, .hold = hold, .config = *config,
        .phase = TAKEOFF_HOVER_WAIT_CONTROL, .started = 1,
    };
    return 0;
}

static void interrupt_mission(TakeoffHoverMission *m, MissionStepOutput *output)
{
    m->phase = TAKEOFF_HOVER_INTERRUPTED;
    m->stable_candidate = 0;
    /* A dead/interrupted mission must not leave a stale spin-rate command. */
    (void)position_hold_controller_set_yaw_rate(&m->hold->controller, 0.0f, 0);
    flight_app_request_landing(m->app);
    if (output) {
        output->request_landing = 1;
        output->cancel_forward = 1;
    }
}

static int observations_qualified(const TakeoffHoverMission *m,
                                   const PositionHoldHeightState *height)
{
    const FlightApp *app = m->app;
    const PositionHold *h = &m->hold->controller.core;
    const HealthObservation *health = &app->safety.health;
    return app->airborne && app->runtime.control_sent &&
        app->safety.recovery.state == RECOVERY_STATE_IDLE &&
        app->safety.pipeline.last_decision.attitude_stable &&
        health->range.state == HEALTH_SOURCE_FRESH &&
        health->flow.state == HEALTH_SOURCE_FRESH &&
        health->attitude.state == HEALTH_SOURCE_FRESH &&
        health->gyro.state == HEALTH_SOURCE_FRESH &&
        health->msp.state == HEALTH_SOURCE_FRESH &&
        height->estimate_mode == VERTICAL_TRACKING && !h->vertical.in_jump &&
        !h->vertical.candidate_count && !h->landing_active && !h->range_fault &&
        !h->landed && !h->horizontal_latched && !h->awaiting_flow_entry &&
        !h->flow_bad_since_ms && h->horizontal_mode == HOLD_HORIZONTAL_POSITION &&
        app->step_timestamp_us / 1000ULL >= h->vertical.last_accepted_ms &&
        app->step_timestamp_us / 1000ULL >= h->last_sample_ms &&
        app->step_timestamp_us / 1000ULL - h->vertical.last_accepted_ms <=
            m->config.max_observation_gap_us / 1000ULL &&
        app->step_timestamp_us / 1000ULL - h->last_sample_ms <=
            m->config.max_observation_gap_us / 1000ULL;
}

static int horizontal_target_owned(const TakeoffHoverMission *m)
{
    const HorizontalTarget *t = &m->hold->controller.core.horizontal.target;
    return t->mode == HORIZONTAL_TARGET_POSITION &&
        t->north == m->expected_north_m && t->east == m->expected_east_m;
}

static int forward_tracking_within_limit(const TakeoffHoverMission *m)
{
    const PositionHold *h = &m->hold->controller.core;
    return isfinite(h->position_north_m) && isfinite(h->position_east_m) &&
        hypotf(h->position_north_m - m->expected_north_m,
               h->position_east_m - m->expected_east_m) <=
            m->config.forward_max_tracking_error_m;
}

static int begin_forward(TakeoffHoverMission *m, uint64_t now_us)
{
    if (!m->app->takeoff_heading_valid ||
        !isfinite(m->app->takeoff_heading_deg)) return -1;
    const float yaw = m->app->takeoff_heading_deg * 0.01745329252f;
    if (flight_app_begin_horizontal_motion(m->app) != 0) return -1;
    m->forward_north = cosf(yaw);
    m->forward_east = sinf(yaw);
    m->forward_started = 1;
    m->forward_since_us = now_us;
    m->forward_range_ms = m->hold->controller.core.vertical.last_accepted_ms;
    m->forward_flow_ms = m->hold->controller.core.last_sample_ms;
    m->stable_candidate = 0;
    m->phase = TAKEOFF_HOVER_FORWARD;
    return 0;
}

static int advance_forward(TakeoffHoverMission *m, uint64_t dt_us, int qualified)
{
    PositionHold *h = &m->hold->controller.core;
    /* A pending confirmed step temporarily freezes the ramp, not aircraft Z.
     * Repeated samples cannot advance a waypoint using only elapsed time. */
    if (!qualified || h->vertical.last_accepted_ms <= m->forward_range_ms ||
        h->last_sample_ms <= m->forward_flow_ms) return 0;
    m->forward_range_ms = h->vertical.last_accepted_ms;
    m->forward_flow_ms = h->last_sample_ms;
    const float progress = fminf(m->config.forward_distance_m,
        m->forward_progress_m + m->config.forward_target_speed_m_s * dt_us * 1e-6f);
    const HorizontalTarget target = {.mode = HORIZONTAL_TARGET_POSITION,
        .north = progress * m->forward_north, .east = progress * m->forward_east};
    if (!isfinite(h->position_north_m) || !isfinite(h->position_east_m) ||
        hypotf(h->position_north_m - target.north, h->position_east_m - target.east) >
            m->config.forward_max_tracking_error_m ||
        position_hold_controller_set_horizontal_target(&m->hold->controller, target) != 0)
        return -1;
    m->forward_progress_m = progress;
    m->expected_north_m = target.north;
    m->expected_east_m = target.east;
    if (progress >= m->config.forward_distance_m) {
        m->phase = TAKEOFF_HOVER_DESTINATION_SETTLING;
        m->stable_candidate = 0;
    }
    return 0;
}

int takeoff_hover_mission_step(TakeoffHoverMission *m, uint64_t now_us,
                               MissionStepOutput *output)
{
    if (!m || !m->started || !output) return -1;
    const int bad_time = m->stepped &&
        (now_us <= m->last_step_us ||
         now_us - m->last_step_us > m->config.max_observation_gap_us);
    const FlightAppStepLimits limits = {
        .previous_step_us = m->last_step_us, .has_previous_step = m->stepped,
        .max_gap_us = m->config.max_observation_gap_us,
        .deadline_since_us = m->forward_started ? m->forward_since_us : m->climb_since_us,
        .deadline_timeout_us = m->forward_started &&
            m->phase != TAKEOFF_HOVER_LANDING && m->phase != TAKEOFF_HOVER_DONE &&
            m->phase != TAKEOFF_HOVER_INTERRUPTED ? m->config.forward_timeout_us :
            m->climb_started && (m->phase == TAKEOFF_HOVER_CLIMB ||
            m->phase == TAKEOFF_HOVER_BLIND_CLIMB) ? m->config.takeoff_timeout_us : 0,
    };
    /* Deadlines/ownership checked BEFORE send, not after one extra forward
     * output. Safety still executes once, including after interruption. */
    if (bad_time || (m->forward_started &&
        m->phase != TAKEOFF_HOVER_LANDING && m->phase != TAKEOFF_HOVER_DONE &&
        m->phase != TAKEOFF_HOVER_INTERRUPTED &&
        (now_us <= m->forward_since_us ||
         now_us - m->forward_since_us >= m->config.forward_timeout_us ||
         !horizontal_target_owned(m) || !forward_tracking_within_limit(m))))
        interrupt_mission(m, NULL);
    if (m->phase == TAKEOFF_HOVER_SPIN && m->config.spin_rate_dps != 0.0f) {
        /* Re-asserted every tick (one-shot semantics on the controller).
         * Before a full turn: the configured rate. After |accumulated| >=
         * 360: steer back toward the latched takeoff heading using the
         * observed command/heading-direction relation k. */
        float command_dps = m->config.spin_rate_dps;
        if (m->spin_heading_seen && m->app->step_heading_valid &&
            m->app->takeoff_heading_valid &&
            fabsf(m->spin_accumulated_deg) >= 360.0f) {
            float error = m->app->step_heading_deg - m->app->takeoff_heading_deg;
            while (error > 180.0f) error -= 360.0f;
            while (error < -180.0f) error += 360.0f;
            if (fabsf(error) > m->config.spin_heading_tolerance_deg) {
                const float k = (m->config.spin_rate_dps *
                                 m->spin_accumulated_deg >= 0.0f) ? 1.0f : -1.0f;
                command_dps = -k * (error >= 0.0f ? 1.0f : -1.0f) *
                              fabsf(m->config.spin_rate_dps);
            }
        }
        if (position_hold_controller_set_yaw_rate(&m->hold->controller,
                command_dps * 0.01745329252f, 1) != 0)
            interrupt_mission(m, NULL);
    }
    const int rc = flight_app_step_with_limits(m->app, now_us, &limits, output);
    now_us = m->app->step_timestamp_us;
    const uint64_t dt_us = m->stepped && now_us > m->last_step_us ?
        now_us - m->last_step_us : 0;
    if (now_us > m->last_step_us) m->last_step_us = now_us;
    m->stepped = 1;
    if ((m->phase == TAKEOFF_HOVER_LANDING || m->phase == TAKEOFF_HOVER_DONE) &&
        m->config.landing.enabled && !m->app->inverted_fall_disarm_latched) {
        if (m->app->normal_landing.disarmed_confirmed) {
            m->phase = TAKEOFF_HOVER_DONE;
            output->state = MISSION_STATE_SUCCEEDED;
        }
        return rc; /* App owns landing/retry; errors remain observable. */
    }
    if (rc != 0 || m->app->inverted_fall_disarm_latched) {
        interrupt_mission(m, output);
        return rc != 0 ? rc : -8;
    }
    if (bad_time) return -8;
    if (m->phase == TAKEOFF_HOVER_INTERRUPTED) return -8;
    if (m->phase == TAKEOFF_HOVER_LANDING) return 0;
    if (m->app->landing_requested) {
        interrupt_mission(m, output);
        return -8;
    }

    PositionHoldController *controller = &m->hold->controller;
    const PositionHold *h = &controller->core;
    if (h->landing_active || h->range_fault || h->landed ||
        !horizontal_target_owned(m)) {
        interrupt_mission(m, output);
        return -8;
    }
    if (m->phase == TAKEOFF_HOVER_WAIT_CONTROL ||
        m->phase == TAKEOFF_HOVER_BLIND_CLIMB) {
        const int blind_pending = m->config.blind_takeoff_timeout_us &&
            !m->app->blind_takeoff_consumed && !h->active;
        if (output->waiting_for_position_entry || blind_pending) {
            if ((m->app->flight_protection_latched && !blind_pending) ||
                (m->app->flight_protection_latched && !m->app->runtime.control_sent) ||
                m->app->safety.recovery.state != RECOVERY_STATE_IDLE) {
                interrupt_mission(m, output);
                return -8;
            }
            if (m->app->blind_takeoff_started) {
                m->phase = TAKEOFF_HOVER_BLIND_CLIMB;
                m->climb_started = 1;
                m->climb_since_us = m->app->blind_takeoff_since_us;
            }
            return 0; /* No invented height/target or hover dwell. */
        }
        if (!h->active || !m->app->runtime.control_sent) {
            interrupt_mission(m, output);
            return -8;
        }
        m->phase = TAKEOFF_HOVER_CLIMB;
    }
    if (!m->target_set) {
        if (position_hold_controller_set_takeoff_height_target(controller,
                m->config.target_height_m) != 0) {
            interrupt_mission(m, output);
            return -8;
        }
        m->target_set = 1;
    }
    PositionHoldHeightState height;
    if (position_hold_controller_height_state(controller, &height) != 0) {
        interrupt_mission(m, output);
        return -8;
    }
    if (!isfinite(height.target_above_takeoff_m) ||
        fabsf(height.target_above_takeoff_m - m->config.target_height_m) > 0.00001f) {
        interrupt_mission(m, output);
        return -8;
    }
    const int qualified = observations_qualified(m, &height);
    if (m->forward_started &&
        (!m->app->horizontal_motion_active || m->app->horizontal_motion_cancelled ||
         m->app->safety.recovery.state != RECOVERY_STATE_IDLE ||
         !forward_tracking_within_limit(m))) {
        interrupt_mission(m, output);
        return -8;
    }
    if (m->phase == TAKEOFF_HOVER_CLIMB) {
        if (!m->climb_started && m->app->flight_protection_latched) {
            m->climb_started = 1;
            m->climb_since_us = now_us;
        }
        if (m->climb_started &&
            now_us - m->climb_since_us >= m->config.takeoff_timeout_us) {
            interrupt_mission(m, output);
            return -8;
        }
        if (qualified && height.height_above_takeoff_m >=
                m->config.target_height_m - m->config.height_tolerance_m) {
            if (flight_app_finish_takeoff(m->app) != 0) {
                interrupt_mission(m, output);
                return -8;
            }
            m->phase = TAKEOFF_HOVER_SETTLING;
        }
        return 0;
    }

    if (m->phase == TAKEOFF_HOVER_FORWARD) {
        if (advance_forward(m, dt_us, qualified) != 0) {
            interrupt_mission(m, output);
            return -8;
        }
        return 0;
    }

    if (m->phase == TAKEOFF_HOVER_SPIN) {
        /* Wrap-aware compass-heading accumulation from fresh feedback. */
        if (m->app->step_heading_valid) {
            if (!m->spin_heading_seen) m->spin_heading_seen = 1;
            else {
                float delta = m->app->step_heading_deg - m->spin_last_heading_deg;
                while (delta > 180.0f) delta -= 360.0f;
                while (delta < -180.0f) delta += 360.0f;
                m->spin_accumulated_deg += delta;
            }
            m->spin_last_heading_deg = m->app->step_heading_deg;
        }
        if (now_us - m->spin_since_us >= m->config.spin_timeout_us) {
            interrupt_mission(m, output);
            return -8;
        }
        if (m->spin_heading_seen && m->app->step_heading_valid &&
            m->app->takeoff_heading_valid &&
            fabsf(m->spin_accumulated_deg) >= 360.0f) {
            float error = m->app->step_heading_deg - m->app->takeoff_heading_deg;
            while (error > 180.0f) error -= 360.0f;
            while (error < -180.0f) error += 360.0f;
            if (fabsf(error) <= m->config.spin_heading_tolerance_deg) {
                (void)position_hold_controller_set_yaw_rate(
                    &m->hold->controller, 0.0f, 0);
                if (begin_forward(m, now_us) == 0) return 0;
                interrupt_mission(m, output);
                return -8;
            }
            /* Not aligned yet: the pre-send assertion above already steers
             * the commanded rate toward the latched heading; keep turning. */
        }
        return 0;
    }

    const TakeoffHoverPhase settling_phase = m->forward_started ?
        TAKEOFF_HOVER_DESTINATION_SETTLING : TAKEOFF_HOVER_SETTLING;
    const TakeoffHoverPhase hovering_phase = m->forward_started ?
        TAKEOFF_HOVER_DESTINATION_HOVERING : TAKEOFF_HOVER_HOVERING;

    const int stable = qualified &&
        isfinite(height.height_above_takeoff_m) &&
        fabsf(height.height_above_takeoff_m - m->config.target_height_m) <=
            m->config.height_tolerance_m &&
        isfinite(height.vertical_speed_m_s) &&
        fabsf(height.vertical_speed_m_s) <= m->config.vertical_speed_tolerance_m_s &&
        hypotf(h->position_north_m - m->expected_north_m,
               h->position_east_m - m->expected_east_m) <=
            m->config.position_tolerance_m &&
        hypotf(h->velocity_north_m_s, h->velocity_east_m_s) <=
            m->config.horizontal_speed_tolerance_m_s;
    if (!stable) {
        m->stable_candidate = 0;
        m->phase = settling_phase;
        return 0;
    }
    /* Re-reading a cached pair cannot accumulate dwell time. Require each
     * observation within the explicit gap and both sensor streams advancing. */
    const uint64_t range_ms = h->vertical.last_accepted_ms;
    const uint64_t flow_ms = h->last_sample_ms;
    if (!m->stable_candidate) {
        m->stable_candidate = 1;
        m->stable_since_us = now_us;
        m->last_range_ms = range_ms;
        m->last_flow_ms = flow_ms;
        return 0;
    }
    if (range_ms <= m->last_range_ms || flow_ms <= m->last_flow_ms) {
        return 0;
    }
    if (range_ms - m->last_range_ms > m->config.max_observation_gap_us / 1000ULL ||
        flow_ms - m->last_flow_ms > m->config.max_observation_gap_us / 1000ULL) {
        m->stable_since_us = now_us;
        m->phase = settling_phase;
    }
    m->last_range_ms = range_ms;
    m->last_flow_ms = flow_ms;
    if (m->phase == settling_phase &&
        now_us - m->stable_since_us >= m->config.stable_confirm_us) {
        if (flight_app_confirm_hover(m->app) != 0) {
            interrupt_mission(m, output);
            return -8;
        }
        m->phase = hovering_phase;
        m->hover_since_us = now_us;
    } else if (m->phase == hovering_phase &&
               now_us - m->hover_since_us >= m->config.hover_duration_us) {
        if (flight_app_confirm_hover(m->app) != 0) {
            interrupt_mission(m, output);
            return -8;
        }
        if (!m->forward_started && m->config.forward_distance_m > 0) {
            if (m->config.spin_rate_dps != 0.0f) {
                /* Hover dwell complete: start the commanded 360 degree yaw
                 * spin; the forward leg follows once aligned. */
                m->phase = TAKEOFF_HOVER_SPIN;
                m->spin_since_us = now_us;
                m->spin_heading_seen = 0;
                m->spin_accumulated_deg = 0.0f;
                return 0;
            }
            if (begin_forward(m, now_us) == 0) return 0;
            interrupt_mission(m, output);
            return -8;
        }
        if (m->forward_started && flight_app_finish_horizontal_motion(m->app) != 0) {
            interrupt_mission(m, output);
            return -8;
        }
        flight_app_request_landing(m->app);
        output->request_landing = 1;
        output->cancel_forward = 1;
        m->phase = TAKEOFF_HOVER_LANDING;
    }
    return 0;
}
