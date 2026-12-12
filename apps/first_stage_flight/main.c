#include "first_stage_program.h"
#include "miromsp/msp_tele.h"

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static volatile sig_atomic_t landing_requested;
static void stop(int signal_number) { (void)signal_number; landing_requested = 1; }
static uint64_t monotonic_us(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) return 0;
    return (uint64_t)t.tv_sec * 1000000ULL + (uint64_t)t.tv_nsec / 1000ULL;
}

typedef struct {
    FirstStageConfig flight;
    SensorControlGyroConfig gyro;
    float flow_scale;
    uint64_t period_us;
    unsigned request_timeout_ms;
    unsigned flow_quality_min, range_quality_min;
} Profile;

/* A small explicit flat profile, not a general configuration framework. */
static int load_profile(const char *path, Profile *p)
{
    enum { REAL, TIME, TIME0, INTEGER, AXIS, RC_US };
    struct Field { const char *name; void *value; int kind, seen; } fields[] = {
#define F(key, member) {key, &p->member, REAL, 0}
#define T(key, member) {key, &p->member, TIME, 0}
        F("flow_scale", flow_scale), T("period_us", period_us),
        {"calibrated_hover_rc", &p->flight.mission.calibrated_hover_rc, RC_US, 0},
        {"request_timeout_ms", &p->request_timeout_ms, INTEGER, 0},
        {"flow_quality_min", &p->flow_quality_min, INTEGER, 0},
        {"range_quality_min", &p->range_quality_min, INTEGER, 0},
        F("gyro_deg_s_per_count", gyro.deg_s_per_count),
        {"gyro_axis_x", &p->gyro.body_axis[0], AXIS, 0},
        {"gyro_axis_y", &p->gyro.body_axis[1], AXIS, 0},
        {"gyro_axis_z", &p->gyro.body_axis[2], AXIS, 0},
        T("gyro_max_request_us", gyro.max_request_us),
        T("gyro_max_gap_us", gyro.max_gap_us),
        F("angle_limit_roll_rad", flight.output.angle_limit_rad[0]),
        F("angle_limit_pitch_rad", flight.output.angle_limit_rad[1]),
        F("actual_center_roll_dps", flight.output.actual_angle.center_dps[0]),
        F("actual_center_pitch_dps", flight.output.actual_angle.center_dps[1]),
        F("actual_max_roll_dps", flight.output.actual_angle.max_dps[0]),
        F("actual_max_pitch_dps", flight.output.actual_angle.max_dps[1]),
        F("actual_clip_roll_dps", flight.output.actual_angle.rate_clip_dps[0]),
        F("actual_clip_pitch_dps", flight.output.actual_angle.rate_clip_dps[1]),
        F("yaw_rate_limit_rad_s", flight.output.rate_limit_rad_s[2]),
        F("thrust_max_n", flight.output.thrust_max_n),
        T("arm_hold_us", flight.arm.arm_hold_us),
        T("source_max_age_us", flight.safety.health_policy.msp.max_age_us),
        F("stable_angle_deg", flight.safety.attitude_policy.max_abs_angle_deg),
        F("stable_rate_dps", flight.safety.attitude_policy.max_abs_rate_dps),
        F("height_tolerance_m", flight.mission.height_tolerance_m),
        F("vertical_speed_tolerance_m_s", flight.mission.vertical_speed_tolerance_m_s),
        F("position_tolerance_m", flight.mission.position_tolerance_m),
        F("horizontal_speed_tolerance_m_s", flight.mission.horizontal_speed_tolerance_m_s),
        T("stable_confirm_us", flight.mission.stable_confirm_us),
        T("hover_duration_us", flight.mission.hover_duration_us),
        T("takeoff_timeout_us", flight.mission.takeoff_timeout_us),
        T("blind_takeoff_timeout_us", flight.mission.blind_takeoff_timeout_us),
        T("max_observation_gap_us", flight.mission.max_observation_gap_us),
        F("forward_target_speed_m_s", flight.mission.forward_target_speed_m_s),
        F("forward_max_tracking_error_m", flight.mission.forward_max_tracking_error_m),
        T("forward_timeout_us", flight.mission.forward_timeout_us),
        F("spin_rate_dps", flight.mission.spin_rate_dps),
        F("spin_heading_tolerance_deg", flight.mission.spin_heading_tolerance_deg),
        {"spin_timeout_us", &p->flight.mission.spin_timeout_us, TIME0, 0},
        F("flow_offset_forward_m", flight.mission.flow_offset_forward_m),
        F("flow_offset_left_m", flight.mission.flow_offset_left_m),
        T("landing_descent_confirm_us", flight.mission.landing.descent_confirm_us),
        T("landing_stable_confirm_us", flight.mission.landing.stable_confirm_us),
        T("landing_max_sample_gap_us", flight.mission.landing.max_sample_gap_us),
        T("landing_retry_timeout_us", flight.mission.landing.retry_timeout_us),
        F("landing_minimum_descent_m", flight.mission.landing.minimum_descent_m),
        F("landing_near_clearance_m", flight.mission.landing.near_clearance_m),
        F("landing_range_increase_tolerance_m", flight.mission.landing.range_increase_tolerance_m),
        F("landing_max_angle_deg", flight.mission.landing.max_angle_deg),
        F("landing_angle_change_deg", flight.mission.landing.angle_change_deg),
        F("landing_max_rate_rad_s", flight.mission.landing.max_rate_rad_s),
        F("accel_one_g_lsb", flight.mission.landing.accel_one_g_lsb),
        F("landing_accel_norm_tolerance_lsb", flight.mission.landing.accel_norm_tolerance_lsb),
        F("landing_accel_change_lsb", flight.mission.landing.accel_change_lsb),
#undef F
#undef T
    };
    FILE *file = fopen(path, "r");
    if (!file) { perror(path); return -1; }
    char line[256], key[96], value[96], extra;
    int result = 0;
    while (fgets(line, sizeof(line), file)) {
        char *comment = strchr(line, '#');
        if (comment) *comment = 0;
        if (strspn(line, " \t\r\n") == strlen(line)) continue;
        if (sscanf(line, " %95[^= \t] = %95s %c", key, value, &extra) != 2) {
            fprintf(stderr, "invalid profile line: %s", line); result = -1; break;
        }
        size_t i;
        for (i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i)
            if (!strcmp(key, fields[i].name)) break;
        if (i == sizeof(fields) / sizeof(fields[0]) || fields[i].seen) {
            fprintf(stderr, "unknown/duplicate profile key: %s\n", key); result = -1; break;
        }
        char *end;
        errno = 0;
        if (fields[i].kind == REAL) {
            const float n = strtof(value, &end);
            if (!errno && !*end && isfinite(n)) *(float *)fields[i].value = n;
            else result = -1;
        } else {
            const long long n = strtoll(value, &end, 10);
            const int axis = fields[i].kind == AXIS;
            /* RC_US: 1000..2000 scale with +-70 landing/takeoff offsets usable
             * (hover_rc_usable): >1070 and <=1930. Hand-fly calibrated.
             * TIME0: like TIME but 0 allowed (explicit "disabled" state). */
            if (errno || *end || (axis ? n < -3 || n > 3 : n < 0) ||
                (n == 0 && fields[i].kind == TIME) ||
                (fields[i].kind == INTEGER && n > 1000) ||
                (fields[i].kind == RC_US && (n <= 1070 || n > 1930))) result = -1;
            else if (axis) *(int8_t *)fields[i].value = (int8_t)n;
            else if (fields[i].kind == INTEGER) *(unsigned *)fields[i].value = (unsigned)n;
            else if (fields[i].kind == RC_US)
                *(uint16_t *)fields[i].value = (uint16_t)n;
            else *(uint64_t *)fields[i].value = (uint64_t)n;
        }
        if (result) { fprintf(stderr, "invalid value: %s\n", key); break; }
        fields[i].seen = 1;
    }
    if (ferror(file)) result = -1;
    fclose(file);
    if (result) return -1;
    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i)
        if (!fields[i].seen) { fprintf(stderr, "missing profile key: %s\n", fields[i].name); result = -1; }
    if (result) return -1;

    FirstStageConfig *c = &p->flight;
    p->gyro.enabled = 1;
    c->output.rc_min_us = c->output.throttle_min_us = 1000;
    c->output.rc_mid_us = 1500;
    c->output.rc_max_us = c->output.throttle_max_us = 2000;
    c->output.roll_pitch_mode = CONTROL_ROLL_PITCH_ANGLE;
    c->output.angle_mapping = MSP_ANGLE_BF_ACTUAL_EXPO0;
    c->output.rate_limit_rad_s[0] = c->output.rate_limit_rad_s[1] = c->output.rate_limit_rad_s[2];
    c->output.include_throttle = c->output.include_arm_aux1 = 1;
    c->output.aux1_armed_us = c->arm.aux1_armed_us = 1000;
    c->output.aux1_disarmed_us = c->arm.aux1_disarmed_us = 2000;
    c->arm.throttle_low_us = 1000;
    HealthObservationPolicy *h = &c->safety.health_policy;
    h->camera = h->flow = h->range = h->attitude = h->gyro = h->accel = h->msp;
    if (p->flow_quality_min > 255 || p->range_quality_min > 255) return -1;
    c->safety.evidence_policy.flow_quality_min = (uint8_t)p->flow_quality_min;
    c->safety.evidence_policy.range_quality_min = (uint8_t)p->range_quality_min;
    c->safety.position_hold_available = 1;
    c->airborne = (AirborneConfig){.range_threshold_mm = 100,
        .confirm_sample_count = 5, .max_sample_gap_us = c->mission.max_observation_gap_us};
    /* calibrated_hover_rc comes from the profile (RC_US kind, required):
     * hand-flight calibrated; takeoff uses +70, landing -70, anchor follows. */
    c->mission.target_height_m = FIRST_STAGE_TAKEOFF_HEIGHT_M;
    c->mission.forward_distance_m = FIRST_STAGE_FORWARD_DISTANCE_M;
    c->mission.landing.enabled = 1;
    c->mission.landing.height_tolerance_m = c->mission.height_tolerance_m;
    c->mission.landing.vertical_speed_tolerance_m_s = c->mission.vertical_speed_tolerance_m_s;
    c->mission.landing.position_tolerance_m = c->mission.position_tolerance_m;
    c->mission.landing.horizontal_speed_tolerance_m_s = c->mission.horizontal_speed_tolerance_m_s;
    if (!(p->flow_scale > 0.01f && p->flow_scale <= 10000) ||
        p->period_us > c->mission.max_observation_gap_us ||
        p->request_timeout_ms * 1000ULL > c->mission.max_observation_gap_us) return -1;
    /* Spin/lever geometry: mirror the mission-side validation for a clean
     * profile rejection before any device is opened. */
    if (!isfinite(c->mission.flow_offset_forward_m) ||
        !isfinite(c->mission.flow_offset_left_m) ||
        fabsf(c->mission.flow_offset_forward_m) > 0.5f ||
        fabsf(c->mission.flow_offset_left_m) > 0.5f ||
        (c->mission.spin_rate_dps == 0.0f ?
         (c->mission.spin_heading_tolerance_deg != 0.0f ||
          c->mission.spin_timeout_us != 0) :
         (!isfinite(c->mission.spin_rate_dps) ||
          fabsf(c->mission.spin_rate_dps) < 30.0f ||
          fabsf(c->mission.spin_rate_dps) > 180.0f ||
          !isfinite(c->mission.spin_heading_tolerance_deg) ||
          c->mission.spin_heading_tolerance_deg < 2.0f ||
          c->mission.spin_heading_tolerance_deg > 45.0f ||
          c->mission.spin_timeout_us == 0))) {
        fprintf(stderr, "invalid spin/flow-offset combination\n");
        return -1;
    }
    return 0;
}

static FirstStagePermission read_permission(msp_client_t *client)
{
    msp_frame_t frame;
    msp_tele_t rc = {0};
    FirstStagePermission permission = {0};
    if (!msp_client_request(client, MSP_RC, NULL, 0, &frame) &&
        !msp_tele_parse_rc(&frame, &rc) && rc.nch >= 7) {
        permission.timestamp_us = monotonic_us();
        permission.throttle_rc = rc.ch[3]; /* MSP105 semantic R/P/Y/T. */
        permission.takeover_rc = rc.ch[5];
        permission.emergency_rc = rc.ch[6];
        permission.valid = (uint8_t)(permission.timestamp_us != 0);
    }
    return permission;
}

/* Retain exactly the task's acquisition for CSV; never poll a second time. */
typedef struct {
    flight_snapshot_read_fn read;
    void *context;
    SensorSnapshot snapshot;
} LoggedAcquisition;

static int read_logged(void *context, SensorSnapshot *snapshot, uint64_t now)
{
    LoggedAcquisition *log = context;
    const int rc = log->read(log->context, snapshot, now);
    log->snapshot = *snapshot;
    return rc;
}

int main(int argc, char **argv)
{
    int control_enabled = 0, takeoff_only = 0;
    for (int i = 4; i < argc; ++i) {
        if (!strcmp(argv[i], "--control")) control_enabled = 1;
        else if (!strcmp(argv[i], "--takeoff-only")) takeoff_only = 1;
        else { fprintf(stderr, "unknown option: %s\n", argv[i]); return 2; }
    }
    if (argc < 4 || argc > 6) {
        fprintf(stderr, "usage: %s PROFILE FLOW_DEVICE FC_DEVICE [--control] [--takeoff-only]\n"
            "default: acquisition only, NO RC. --control: CH6 off->on authorizes task.\n"
            "Not hardware-validated; verify RC application/emergency precedence before flight.\n", argv[0]);
        return argc == 2 && !strcmp(argv[1], "--help") ? 0 : 2;
    }
    Profile profile = {0};
    if (load_profile(argv[1], &profile) || !strcmp(argv[2], argv[3])) return 2;
    if (takeoff_only) {
        profile.flight.mission.forward_distance_m = 0;
        profile.flight.mission.forward_target_speed_m_s = 0;
        profile.flight.mission.forward_max_tracking_error_m = 0;
        profile.flight.mission.forward_timeout_us = 0;
    }
    msp_client_t client;
    SensorManager sensors;
    FirstStageProgram program = {0};
    /* Validate the complete assembly BEFORE opening any device. */
    SensorManager validation = {.started = 1, .msp = &client,
        .arm_feedback_enabled = 1, .accel_enabled = 1,
        .control_gyro = profile.gyro,
        .micolink_range_offset_mm = SENSOR_MICOLINK_RANGE_OFFSET_MM,
        .micolink_min_raw_range_mm = SENSOR_MICOLINK_MIN_RAW_RANGE_MM};
    if (sensor_manager_configure_control_gyro(&validation, &profile.gyro) ||
        first_stage_program_init(&program, &validation, &client, &profile.flight, 0)) {
        fprintf(stderr, "profile rejected before opening devices\n"); return 2;
    }
    program = (FirstStageProgram){0};
    if (msp_client_open(&client, argv[3], 115200)) return 1;
    client.timeout_ms = (int)profile.request_timeout_ms;
    client.retries = 0;
    if (sensor_manager_start(&sensors, argv[2], profile.flow_scale, &client)) {
        msp_client_close(&client); return 1;
    }
    if (sensor_manager_set_micolink_range_calibration(&sensors, 60, 22) ||
        sensor_manager_configure_control_gyro(&sensors, &profile.gyro) ||
        sensor_manager_enable_accel(&sensors, 1) ||
        sensor_manager_enable_arm_feedback(&sensors, 1) ||
        first_stage_program_init(&program, &sensors, &client, &profile.flight, control_enabled)) {
        sensor_manager_stop(&sensors); msp_client_close(&client); return 2;
    }
    LoggedAcquisition acquisition = {.read = program.app.runtime.read_snapshot,
        .context = program.app.runtime.sensor_context};
    program.app.runtime.read_snapshot = read_logged;
    program.app.runtime.sensor_context = &acquisition;
    signal(SIGINT, stop); signal(SIGTERM, stop);
    setvbuf(stdout, NULL, _IOLBF, 0);
    puts("# Default NO RC; --control requires CH6 high->low, CH7 low, throttle low, actual disarmed/stable IMU.");
    puts("entry_us,observed_us,active,phase,error,control_sent,rc,armed_valid,armed,height_m,target_m,forward_m,landing_state,loop_start_us,permission_valid,ch6,ch7,raw_range_mm,range_mm,range_valid,flow_valid,flow_quality,range_quality,att_valid,roll_deg,pitch_deg,yaw_deg,gyro_valid,gx_dps,gy_dps,gz_dps,accel_valid,ax_lsb,ay_lsb,az_lsb,att_rx_us,gyro_rx_us,accel_rx_us,arm_rx_us,flow_rx_us,range_rx_us,receiver_throttle_rc");
    while (1) {
        if (landing_requested && !program.app.flight_protection_latched) break;
        const uint64_t tick_start = monotonic_us();
        FirstStagePermission permission = read_permission(&client);
        const uint64_t entry = monotonic_us();
        if (landing_requested) {
            /* Cancel permission, not an actually healthy transport sample:
             * safety descent still needs fresh MSP evidence. */
            permission.takeover_rc = 2000;
            flight_app_request_landing(&program.app);
        }
        MissionStepOutput output;
        const uint8_t was_active = program.active;
        const int rc = first_stage_program_step(&program, entry, &permission, &output);
        const SensorSnapshot *snapshot = was_active ?
            &acquisition.snapshot : &program.idle_snapshot;
        const FlightState *f = &snapshot->flight;
        const OpticalFlowSample *flow = &snapshot->flow;
        const PositionHold *h = &program.hold.controller.core;
        printf("%llu,%llu,%u,%d,%d,%u,%u,%u,%u,%.4f,%.4f,%.4f,%d,"
            "%llu,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%.2f,%.2f,%.2f,"
            "%u,%.5f,%.5f,%.5f,%u,%d,%d,%d,%llu,%llu,%llu,%llu,%llu,%llu,%u\n",
            (unsigned long long)entry, (unsigned long long)output.timestamp_us,
            program.active, program.mission.phase, rc, program.active && program.app.runtime.control_sent,
            program.app.last_sent_throttle_rc, f->arm_status_valid, f->armed,
            h->height_m - 0.010f, h->height_target_m - 0.010f,
            program.mission.forward_progress_m, program.app.normal_landing.state,
            (unsigned long long)tick_start, permission.valid,
            permission.takeover_rc, permission.emergency_rc,
            flow->raw_distance_mm, flow->distance_mm, flow->range_valid,
            flow->flow_valid, flow->flow_quality, flow->range_quality,
            f->attitude_valid, f->roll_deg, f->pitch_deg, f->yaw_deg,
            f->gyro_valid, f->gyro_dps[0], f->gyro_dps[1], f->gyro_dps[2],
            f->accel_valid, f->accel_raw_lsb[0], f->accel_raw_lsb[1], f->accel_raw_lsb[2],
            (unsigned long long)f->attitude_timestamp_us,
            (unsigned long long)f->gyro_timestamp_us,
            (unsigned long long)f->accel_timestamp_us,
            (unsigned long long)f->arm_status_timestamp_us,
            (unsigned long long)flow->timestamp_us,
            (unsigned long long)flow->range_timestamp_us, permission.throttle_rc);
        if (program.mission.phase == TAKEOFF_HOVER_DONE) break;
        /* Negative tick results do NOT exit airborne safety scheduling. */
        const uint64_t end = monotonic_us();
        if (tick_start && end >= tick_start && end - tick_start < profile.period_us) {
            const uint64_t wait = profile.period_us - (end - tick_start);
            const struct timespec pause = {.tv_sec = wait / 1000000ULL,
                .tv_nsec = (wait % 1000000ULL) * 1000ULL};
            (void)nanosleep(&pause, NULL);
        }
    }
    /* No exit-time low-throttle/DISARM/re-ARM frame. Stop is task-owned. */
    sensor_manager_stop(&sensors);
    msp_client_close(&client);
    return 0;
}
