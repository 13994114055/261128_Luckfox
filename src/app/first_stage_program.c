#include "first_stage_program.h"

#include <math.h>

int first_stage_program_init(FirstStageProgram *p, SensorManager *s,
    msp_client_t *client, const FirstStageConfig *c, uint8_t control_enabled)
{
    if (!p || p->initialized || !s || !s->started || !client || !c ||
        s->msp != client || control_enabled > 1 ||
        s->msp_mode != SENSOR_MSP_STANDARD_ATTITUDE ||
        !s->control_gyro.enabled || !s->accel_enabled || !s->arm_feedback_enabled ||
        s->micolink_range_offset_mm != SENSOR_MICOLINK_RANGE_OFFSET_MM ||
        s->micolink_min_raw_range_mm != SENSOR_MICOLINK_MIN_RAW_RANGE_MM ||
        !c->mission.blind_takeoff_timeout_us || !c->mission.landing.enabled ||
        c->safety.airborne || c->output.roll_pitch_mode != CONTROL_ROLL_PITCH_ANGLE)
        return -1;
    TakeoffHoverConfig mission = c->mission;
    /* 16 increments from 1000 to hover+70; retain the old blind budget
     * in addition to the minimum ramp duration. Overall climb cap unchanged. */
    const uint64_t ramp_us =
        ((c->mission.calibrated_hover_rc + FLIGHT_TAKEOFF_RC_OFFSET -
          c->arm.throttle_low_us + 49u) / 50u) * 100000ULL;
    if (ramp_us > UINT64_MAX - mission.blind_takeoff_timeout_us) return -1;
    mission.blind_takeoff_timeout_us += ramp_us;
    position_hold_task_init(&p->hold);
    const MissionTask task = position_hold_task_bind(&p->hold);
    if (position_hold_controller_set_takeoff_reference(&p->hold.controller, 0.010f) ||
        flight_app_init(&p->app, s, client, &task, &c->output) ||
        flight_app_enable_arm(&p->app, &c->arm) ||
        flight_app_enable_safety(&p->app, &c->safety) ||
        flight_app_enable_position_hold_recovery(&p->app, &p->hold) ||
        flight_app_enable_airborne_detection(&p->app, &c->airborne) ||
        flight_app_enable_inverted_fall(&p->app) ||
        takeoff_hover_mission_start(&p->mission, &p->app, &p->hold, &mission))
        return -1;
    p->app.takeoff_ramp_enabled = 1;
    flight_app_bind_sensor_flow_serial_reopen(&p->app);
    p->control_enabled = control_enabled;
    p->initialized = 1;
    return 0;
}

static int stamp_fresh(uint64_t stamp, uint64_t now, uint64_t age)
{
    return stamp && stamp <= now && now - stamp <= age;
}

static int permission_fresh(const FirstStageProgram *p,
    const FirstStagePermission *permission, uint64_t now)
{
    return permission && permission->valid &&
        stamp_fresh(permission->timestamp_us, now,
            p->app.safety.config.health_policy.msp.max_age_us);
}

static int preflight_ready(const FirstStageProgram *p, uint64_t now)
{
    const FlightState *f = &p->idle_snapshot.flight;
    const HealthObservationPolicy *h = &p->app.safety.config.health_policy;
    const AttitudeHealthPolicy *a = &p->app.safety.config.attitude_policy;
    if (!f->arm_status_valid || f->armed || !f->attitude_valid || !f->gyro_valid ||
        !f->accel_valid ||
        !stamp_fresh(f->arm_status_timestamp_us, now, h->msp.max_age_us) ||
        !stamp_fresh(f->attitude_timestamp_us, now, h->attitude.max_age_us) ||
        !stamp_fresh(f->gyro_timestamp_us, now, h->gyro.max_age_us) ||
        !stamp_fresh(f->accel_timestamp_us, now, h->accel.max_age_us) ||
        !isfinite(f->roll_deg) || !isfinite(f->pitch_deg) || !isfinite(f->yaw_deg) ||
        fabsf(f->roll_deg) > a->max_abs_angle_deg ||
        fabsf(f->pitch_deg) > a->max_abs_angle_deg) return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(f->gyro_dps[i]) ||
            fabsf(f->gyro_dps[i]) > a->max_abs_rate_dps) return 0;
    return 1;
}

int first_stage_program_step(FirstStageProgram *p, uint64_t now,
    const FirstStagePermission *permission, MissionStepOutput *output)
{
    if (!p || !p->initialized || !output) return -1;
    const int rc_fresh = permission_fresh(p, permission, now);
    const int permitted = rc_fresh && permission->takeover_rc >= 900 &&
        permission->takeover_rc <= 1300 && permission->emergency_rc >= 900 &&
        permission->emergency_rc <= 1300;
    if (!p->active) {
        mission_step_output_reset(output, now);
        output->state = MISSION_STATE_IDLE;
        if (sensor_manager_snapshot(p->app.sensors, &p->idle_snapshot, now)) return -2;
        const uint64_t completed = p->idle_snapshot.completed_timestamp_us ?
            p->idle_snapshot.completed_timestamp_us : now;
        if (!now || completed < now) return -2;
        output->timestamp_us = completed;
        if (!p->control_enabled) return 0;
        if (!permission_fresh(p, permission, completed)) {
            p->permission_seen_off = 0;
            return 0;
        }
        if (permission->takeover_rc >= 1700 && permission->takeover_rc <= 2100)
            p->permission_seen_off = 1;
        if (permitted && p->permission_seen_off) {
            p->permission_seen_off = 0; /* Failed admission requires a new edge. */
            if (permission->throttle_rc >= 900 && permission->throttle_rc <= 1100 &&
                preflight_ready(p, completed)) p->active = 1;
        }
        return 0; /* Never emit even ground RC before explicit admission. */
    }

    const HealthSourceInput link = {
        .timestamp_us = rc_fresh ? permission->timestamp_us : 0,
        .observed = 1, .valid = (uint8_t)rc_fresh,
    };
    flight_app_set_msp_health(&p->app, &link);
    const FlightArmInput arm = {
        .sensors_ok = 1, /* Current source health remains checked by FlightApp. */
        .msp_ok = (uint8_t)rc_fresh,
        .throttle_low = (uint8_t)(rc_fresh && permission->throttle_rc >= 900 &&
                                 permission->throttle_rc <= 1100),
        .manual_stop = (uint8_t)!permitted,
        .mission_throttle_authorized = (uint8_t)permitted,
    };
    flight_app_set_arm_input(&p->app, &arm);
    const int rc = takeoff_hover_mission_step(&p->mission, now, output);
    const int recovery_rc = flight_app_apply_recovery(&p->app,
        flight_app_recovery_output(&p->app));
    return rc ? rc : recovery_rc;
}
