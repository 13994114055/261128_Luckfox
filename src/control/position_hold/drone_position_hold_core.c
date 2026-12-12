#include "drone_position_hold_core.h"
#include "drone_flight_constants.h"
#include "altitude_feedback.h"
#include "horizontal_feedback.h"

#include <math.h>
#include <string.h>

#define POSITION_HOLD_MIN_QUALITY 90
#define POSITION_HOLD_MIN_RANGE_MM 80
#define POSITION_HOLD_MAX_RANGE_MM 6000
#define POSITION_HOLD_ATTITUDE_GAIN 4.0f
#define POSITION_HOLD_YAW_GAIN 2.5f
#define GRAVITY_M_S2 9.81f
#define DEG_TO_RAD 0.01745329251994329577f
#define RAD_TO_DEG 57.295779513082320876f

static float clip(float value, float lower, float upper)
{
    return fminf(upper, fmaxf(lower, value));
}

/* Keep recovery damping at large errors; reduce delayed gyro feedback near hover.
 * A continuous schedule avoids switching chatter around a tilt threshold. */
static float rp_gyro_damping(float roll_error, float pitch_error)
{
    float recovery = clip(hypotf(roll_error, pitch_error) / (3.0f * DEG_TO_RAD), 0.0f, 1.0f);
    return POSITION_HOLD_RP_GYRO_DAMPING_MIN +
           (POSITION_HOLD_RP_GYRO_DAMPING_MAX - POSITION_HOLD_RP_GYRO_DAMPING_MIN) * recovery;
}

static float wrap_degrees(float degrees)
{
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees < -180.0f) degrees += 360.0f;
    return degrees;
}

void position_hold_reset(PositionHold *hold)
{
    memset(hold, 0, sizeof(*hold));
    hold->reason = "none";
    hold->horizontal_reason = "inactive";
}

void position_hold_request_landing(PositionHold *hold, uint64_t now_ms, const char *reason)
{
    if (!hold || !hold->active || hold->landing_active) return;
    hold->range_fault = 1; /* prevent automatic return to visual navigation */
    hold->landing_active = 1;
    hold->landing_started_ms = now_ms;
    hold->height_target_m = hold->height_m;
    hold->horizontal_latched = 1;
    hold->landing_hover_force_n = fmaxf(0.0f,
        FLIGHT_MASS_KG * (GRAVITY_M_S2 + hold->altitude.integral_m_s2));
    hold->landing_settle_force_n = hold->landing_hover_force_n;
    hold->landing_reason = reason ? reason : "safety_landing";
    hold->reason = hold->landing_reason;
}

void position_hold_prefilter_reset(HoldPrefilter *pre)
{
    memset(pre, 0, sizeof(*pre));
}

const char *position_hold_mode_name(const PositionHold *hold)
{
    if (!hold->active) return "position_hold_inactive";
    switch (hold->mode) {
    case HOLD_FLOW_GRACE: return "position_hold_flow_grace";
    case HOLD_ALTITUDE_ONLY: return "position_hold_altitude_only";
    case HOLD_RANGE_GRACE: return "position_hold_range_grace";
    case HOLD_RAMP_DOWN: return "position_hold_ramp_down";
    case HOLD_STOPPED: return "position_hold_stopped";
    case HOLD_HEIGHT_PREDICTING: return "position_hold_inertial_height";
    case HOLD_HEIGHT_UNCERTAIN: return "position_hold_height_uncertain";
    case HOLD_LANDING: return "position_hold_landing";
    case HOLD_VELOCITY: return "position_hold_velocity";
    default: return "position_hold";
    }
}

static int attitude_valid(const MspClient *msp, uint64_t now_ms)
{
    if (!msp || !msp->attitude_valid || !msp->imu_valid || !msp->last_attitude_ms ||
        !msp->last_imu_ms || now_ms < msp->last_attitude_ms || now_ms < msp->last_imu_ms ||
        now_ms - msp->last_attitude_ms > 200 || now_ms - msp->last_imu_ms > 150)
        return 0;
    if (!isfinite(msp->roll_deg) || !isfinite(msp->pitch_deg) || !isfinite(msp->yaw_deg) ||
        fabsf(msp->roll_deg) > 60.0f || fabsf(msp->pitch_deg) > 60.0f ||
        fabsf(msp->yaw_deg) > 360.0f)
        return 0;
    if (cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD) < 0.55f)
        return 0;
    for (int i = 0; i < 3; ++i)
        if (!isfinite(msp->rates_rad_s[i]) || fabsf(msp->rates_rad_s[i]) > 30.0f)
            return 0;
    return 1;
}

static const char *range_reason(const Mtf02Sample *s, uint64_t now)
{
    if (!s || !s->range_valid) return "range_invalid";
    if (!s->range_received_ms || now < s->range_received_ms ||
        now - s->range_received_ms > MTF02_MAX_AGE_MS) return "range_stale";
    if (!s->range_quality) return "range_quality";
    if (s->distance_mm < POSITION_HOLD_MIN_RANGE_MM) return "range_too_close";
    if (s->distance_mm > POSITION_HOLD_MAX_RANGE_MM) return "range_too_far";
    return NULL;
}

static const char *flow_reason(const Mtf02Sample *s, uint64_t now)
{
    if (!s || !s->valid || !s->received_ms || now < s->received_ms ||
        now - s->received_ms > MTF02_MAX_AGE_MS) return "flow_stale_or_interval";
    if (s->flow_quality < POSITION_HOLD_MIN_QUALITY) return "flow_quality";
    return NULL;
}

/* Flow describes motion before reception. The inherited 37 ms offset is
 * an unverified assumption for this Luckfox/MTF/Betaflight installation.
 * Integrate interpolated gyro over that past interval; never extrapolate or
 * wait for newer gyro. The no-history path supports standalone callers but
 * uses instantaneous rates; it does not establish time-aligned compensation. */
static int flow_gyro(const Mtf02Sample *s, const MspClient *m, float rates[2])
{
    if (!m->gyro_history_count) {
        rates[0] = m->rates_rad_s[0];
        rates[1] = m->rates_rad_s[1];
        return 0;
    }
    if (!s->flow_delta_ms || s->flow_delta_ms > 100 || s->received_ms < s->flow_delta_ms ||
        m->gyro_history_count > MSP_GYRO_HISTORY) return -1;
    double end = (s->received_us ? s->received_us * .001 : (double)s->received_ms) -
                 POSITION_HOLD_FLOW_DELAY_MS;
    double interval = s->flow_delta_us ? s->flow_delta_us * .001 : (double)s->flow_delta_ms;
    double start = end - interval;
    unsigned n = m->gyro_history_count, index = 0;
    if (m->gyro_history[0].time_ms > start) return -1;
    if (end > m->gyro_history[n - 1].time_ms) return -1;
    for (unsigned i = 1; i < n; ++i)
        if (m->gyro_history[i].time_ms <= m->gyro_history[i - 1].time_ms) return -1;
    while (index + 1 < n && m->gyro_history[index + 1].time_ms <= start) ++index;
    rates[0] = rates[1] = 0.0f;
    double t = start;
    while (t < end) {
        double left = m->gyro_history[index].time_ms;
        double right = m->gyro_history[index + 1].time_ms;
        double next = fmin(end, right);
        for (unsigned a = 0; a < 2; ++a) {
            float w0 = m->gyro_history[index].rates[a];
            float w1 = m->gyro_history[index + 1].rates[a];
            if (!isfinite(w0) || !isfinite(w1) || fabsf(w0) > 30 || fabsf(w1) > 30) return -1;
            double a0 = (t - left) / (right - left), a1 = (next - left) / (right - left);
            rates[a] += (float)((w0 + .5 * (a0 + a1) * (w1 - w0)) * (next - t) / interval);
        }
        t = next;
        if (index + 1 < n && m->gyro_history[index + 1].time_ms <= t) ++index;
    }
    return 0;
}

/* Compass heading rate from consecutive observations (rad/s, CW positive).
 * Wrap-aware; returns 0 for stale/invalid input so no lever correction is
 * applied rather than inventing a rotation rate. */
static float heading_rate_rad_s(float yaw_deg, float last_yaw_deg,
                                uint64_t now_ms, uint64_t last_yaw_ms, int yaw_seen)
{
    if (!yaw_seen || !isfinite(yaw_deg) || !isfinite(last_yaw_deg) ||
        now_ms <= last_yaw_ms) return 0.0f;
    const float dt_s = (float)(now_ms - last_yaw_ms) * 0.001f;
    if (dt_s <= 0.0f || dt_s > 1.0f) return 0.0f;
    float delta = yaw_deg - last_yaw_deg;
    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;
    const float rate = delta * DEG_TO_RAD / dt_s;
    return isfinite(rate) && fabsf(rate) <= 10.0f ? rate : 0.0f;
}

static int estimate_velocity_at_height(const Mtf02Sample *sample, const MspClient *msp,
                                       unsigned alignment, float rotation_deg,
                                       float heading_rate_rad_s,
                                       float offset_forward_m, float offset_left_m,
                                       float height_m, float velocity_north[2], PositionHold *diagnostic)
{
    if (!isfinite(height_m) || height_m < 0.05f || height_m > 6.5f) return -1;
    if (!isfinite(heading_rate_rad_s) || !isfinite(offset_forward_m) ||
        !isfinite(offset_left_m)) return -1;
    float gyro[2];
    if (flow_gyro(sample, msp, gyro)) return -1;
    const float rotation = rotation_deg * DEG_TO_RAD;
    const float c = cosf(rotation), s = sinf(rotation);
    float sensor_x, sensor_y;
    /* Apply the configured sensor-axis mapping before optional installation
     * rotation. The current Micolink calibration preserves X and flips Y. */
    switch (alignment) {
    case 0:
    case 1: sensor_x = sample->flow_rate_x_rad_s; sensor_y = sample->flow_rate_y_rad_s; break;
    case 2: sensor_x = sample->flow_rate_y_rad_s; sensor_y = -sample->flow_rate_x_rad_s; break;
    case 3: sensor_x = -sample->flow_rate_x_rad_s; sensor_y = -sample->flow_rate_y_rad_s; break;
    case 4: sensor_x = -sample->flow_rate_y_rad_s; sensor_y = sample->flow_rate_x_rad_s; break;
    case 5: sensor_x = -sample->flow_rate_x_rad_s; sensor_y = sample->flow_rate_y_rad_s; break;
    case 6: sensor_x = sample->flow_rate_y_rad_s; sensor_y = sample->flow_rate_x_rad_s; break;
    case 7: sensor_x = sample->flow_rate_x_rad_s; sensor_y = -sample->flow_rate_y_rad_s; break;
    case 8: sensor_x = -sample->flow_rate_y_rad_s; sensor_y = -sample->flow_rate_x_rad_s; break;
    default: return -1;
    }
    const float flow_x = c * sensor_x - s * sensor_y;
    const float flow_y = s * sensor_x + c * sensor_y;
    const float body_forward = -(flow_y - gyro[1]) * height_m;
    const float body_left = (flow_x - gyro[0]) * height_m;
    /* Lever arm: the flow sensor sits at (offset_forward_m, offset_left_m)
     * from the rotation center, so a compass yaw rate h' moves the sensor
     * itself by (h'*a_left, -h'*a_forward) in body axes. That rigid-body
     * motion is not translation of the center; subtract it. Derivation is
     * sign-safe because h' comes from the unambiguous compass heading. */
    const float center_forward = body_forward - heading_rate_rad_s * offset_left_m;
    const float center_left = body_left + heading_rate_rad_s * offset_forward_m;
    const float roll = msp->roll_deg * DEG_TO_RAD;
    const float pitch = msp->pitch_deg * DEG_TO_RAD;
    const float yaw = msp->yaw_deg * DEG_TO_RAD;
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw), sy = sinf(yaw);

    /* INAV RPY uses -heading in its matrix; negate earth Y to obtain NEU. */
    velocity_north[0] = cy * cp * center_forward + (cy * sp * sr + sy * cr) * center_left;
    velocity_north[1] = sy * cp * center_forward + (sy * sp * sr - cy * cr) * center_left;
    if (!isfinite(velocity_north[0]) || !isfinite(velocity_north[1]) ||
        hypotf(velocity_north[0], velocity_north[1]) > POSITION_HOLD_MAX_SPEED_M_S) return -1;
    if (diagnostic) {
        diagnostic->flow_used_ms = sample->received_ms;
        memcpy(diagnostic->flow_gyro_rad_s, gyro, sizeof(gyro));
    }
    return 0;
}

static int estimate_velocity(const Mtf02Sample *sample, const MspClient *msp,
                             unsigned alignment, float rotation_deg,
                             float heading_rate_rad_s,
                             float offset_forward_m, float offset_left_m,
                             float velocity_north[2])
{
    const float height = sample->distance_mm * 0.001f *
                         cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
    return estimate_velocity_at_height(sample, msp, alignment, rotation_deg,
                                       heading_rate_rad_s, offset_forward_m,
                                       offset_left_m, height, velocity_north, NULL);
}

static void gyro_at(const MspClient *m, double t, float w[3])
{
    memcpy(w,m->rates_rad_s,3*sizeof(float));
    unsigned n=m->gyro_history_count;
    if (!n || n>MSP_GYRO_HISTORY) return;
    if (t<=m->gyro_history[0].time_ms) {
        memcpy(w,m->gyro_history[0].rates,3*sizeof(float));
        return;
    }
    for (unsigned i=1;i<n;++i) {
        double a=m->gyro_history[i-1].time_ms,b=m->gyro_history[i].time_ms;
        if (b<=a) return;
        if (t<=b) {
            float fraction=(float)((t-a)/(b-a));
            for (unsigned j=0;j<3;++j)
                w[j]=m->gyro_history[i-1].rates[j]+
                     fraction*(m->gyro_history[i].rates[j]-m->gyro_history[i-1].rates[j]);
            return;
        }
    }
    memcpy(w,m->gyro_history[n-1].rates,3*sizeof(float));
}

/* Propagate the attitude sample to this control tick, using observed gyro
 * history then a bounded last-rate tail. Freshness guards still use the raw
 * snapshot ages. Never extrapolate through a long gap or a fast impact. */
static void control_attitude(PositionHold *h,const MspClient *m,uint64_t now)
{
    h->control_attitude_deg[0]=m->roll_deg;
    h->control_attitude_deg[1]=m->pitch_deg;
    h->attitude_prediction_ms=0;
    double start=msp_attitude_sample_ms(m),gyro_time=msp_gyro_sample_ms(m);
    double duration=(double)now-start;
    if (!isfinite(start) || !isfinite(gyro_time) ||
        duration<=0 || duration>POSITION_HOLD_ATTITUDE_PREDICTION_MS ||
        gyro_time>(double)now || (double)now-gyro_time>POSITION_HOLD_ATTITUDE_PREDICTION_MS)
        return;
    unsigned n=m->gyro_history_count;
    if (n>MSP_GYRO_HISTORY) return;
    if (n) {
        if (m->gyro_history[0].time_ms>start ||
            fabs(m->gyro_history[n-1].time_ms-gyro_time)>2.0) return;
        for (unsigned i=0;i<n;++i) {
            double stamp=m->gyro_history[i].time_ms;
            if (!isfinite(stamp) || stamp>(double)now) return;
            for (unsigned axis=0;axis<3;++axis)
                if (!isfinite(m->gyro_history[i].rates[axis])) return;
            if (i && (stamp<=m->gyro_history[i-1].time_ms ||
                (stamp>start && stamp-m->gyro_history[i-1].time_ms>25.0))) return;
        }
    }
    float roll=m->roll_deg*DEG_TO_RAD,pitch=m->pitch_deg*DEG_TO_RAD;
    for (double t=start;t<(double)now;) {
        double end=fmin(t+5.0,(double)now);
        float w[3];gyro_at(m,(t+end)*.5,w);
        for (unsigned i=0;i<3;++i)
            if (!isfinite(w[i]) || fabsf(w[i])>3.0f) return;
        float dt=(float)((end-t)*.001);
        /* Euler/body-rate conversion: roll and pitch, not gyro X/Y added
         * directly to Euler angles during a tilted/yawing recovery. */
        float roll_rate=w[0]+tanf(pitch)*(sinf(roll)*w[1]+cosf(roll)*w[2]);
        float pitch_rate=cosf(roll)*w[1]-sinf(roll)*w[2];
        roll+=roll_rate*dt;pitch+=pitch_rate*dt;t=end;
    }
    if (fabsf(roll-m->roll_deg*DEG_TO_RAD)>5.0f*DEG_TO_RAD ||
        fabsf(pitch-m->pitch_deg*DEG_TO_RAD)>5.0f*DEG_TO_RAD) return;
    h->control_attitude_deg[0]=roll*RAD_TO_DEG;
    h->control_attitude_deg[1]=pitch*RAD_TO_DEG;
    h->attitude_prediction_ms=(float)duration;
}

static void horizontal_rates(PositionHold *h,const MspClient *m,uint64_t now,float rates[3])
{
    horizontal_feedback_tilt(&h->horizontal, m->yaw_deg, h->target_tilt_rad);
    const float target_roll=h->target_tilt_rad[0], target_pitch=h->target_tilt_rad[1];
    control_attitude(h,m,now);
    float roll=h->control_attitude_deg[0]*DEG_TO_RAD;
    float pitch=h->control_attitude_deg[1]*DEG_TO_RAD;
    float damping=rp_gyro_damping(target_roll-roll,target_pitch-pitch);
    h->rp_gyro_damping=damping;
    rates[0]=clip(POSITION_HOLD_ATTITUDE_GAIN*(target_roll-roll)-damping*m->rates_rad_s[0],-1.2f,1.2f);
    rates[1]=clip(POSITION_HOLD_ATTITUDE_GAIN*(target_pitch-pitch)-damping*m->rates_rad_s[1],-1.2f,1.2f);
    h->target_tilt_rad[0]=target_roll;h->target_tilt_rad[1]=target_pitch;
    memcpy(h->requested_rates_rad_s,rates,3*sizeof(float));
}

int position_hold_ready(const Mtf02Sample *sample, uint64_t now,
                        const MspClient *msp, unsigned alignment, float rotation_deg)
{
    float velocity[2];
    /* Readiness check only: no lever correction (heading-rate unknown here). */
    return position_hold_height_ready(sample, now, msp) && !flow_reason(sample, now) &&
           alignment <= 8 && isfinite(rotation_deg) && fabsf(rotation_deg) <= 360.0f &&
           !estimate_velocity(sample, msp, alignment, rotation_deg,
                              0.0f, 0.0f, 0.0f, velocity);
}

int position_hold_height_ready(const Mtf02Sample *sample, uint64_t now, const MspClient *msp)
{
    return attitude_valid(msp, now) && fabsf(msp->roll_deg)<=30.0f &&
           fabsf(msp->pitch_deg)<=30.0f && !range_reason(sample, now);
}

void position_hold_prefilter_observe(HoldPrefilter *pre, const Mtf02Sample *sample,
                                     uint64_t now_ms, const MspClient *msp,
                                     unsigned alignment, float rotation_deg,
                                     float offset_forward_m, float offset_left_m)
{
    if (!pre || !sample || !msp) return;
    /* Lever-arm yaw-rate estimate from the compass heading itself. */
    const float pre_heading_rate = heading_rate_rad_s(msp->yaw_deg, pre->last_yaw_deg,
                                                       now_ms, pre->last_yaw_ms, pre->yaw_seen);
    if (isfinite(msp->yaw_deg)) {
        pre->last_yaw_deg = msp->yaw_deg;
        pre->last_yaw_ms = now_ms;
        pre->yaw_seen = 1;
    }
    if (position_hold_height_ready(sample, now_ms, msp)) {
        if (!pre->height_ready_since_ms || now_ms < pre->height_ready_since_ms)
            pre->height_ready_since_ms = now_ms;
        float vertical_cos = cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
        float height = sample->distance_mm * 0.001f * vertical_cos;
        if (sample->range_received_ms != pre->last_range_ms) {
            if (pre->range_initialized && sample->range_received_ms > pre->last_range_ms &&
                sample->range_received_ms - pre->last_range_ms <= 100) {
                float dt = (sample->range_received_ms - pre->last_range_ms) * 0.001f;
                float dh = height - pre->last_height_m;
                if (fabsf(dh) <= 0.12f + 2.5f * dt) {
                    float alpha = dt / (0.10f + dt);
                    pre->vertical_speed_m_s += alpha * (dh / dt - pre->vertical_speed_m_s);
                    pre->vertical_speed_m_s = clip(pre->vertical_speed_m_s, -2.0f, 2.0f);
                }
            } else if (!pre->range_initialized) {
                pre->vertical_speed_m_s = 0.0f;
            }
            pre->last_height_m = height;
            pre->last_range_ms = sample->range_received_ms;
            pre->range_initialized = 1;
        }
    } else {
        pre->height_ready_since_ms = 0;
        if (!sample->range_received_ms || now_ms < sample->range_received_ms ||
            now_ms - sample->range_received_ms > 200)
            pre->range_initialized = 0;
    }

    if (!flow_reason(sample, now_ms) && sample->received_ms != pre->last_received_flow_ms) {
        pre->last_received_flow_ms = sample->received_ms;
        const Mtf02Sample *flow = sample;
        float gyro[2], velocity[2];
        int coverage = flow_gyro(flow, msp, gyro);
        if (!coverage && position_hold_ready(flow, now_ms, msp, alignment, rotation_deg) &&
            !estimate_velocity(flow, msp, alignment, rotation_deg,
                               pre_heading_rate, offset_forward_m, offset_left_m, velocity)) {
            if (!pre->flow_ready_since_ms || now_ms < pre->flow_ready_since_ms)
                pre->flow_ready_since_ms = now_ms;
            if (pre->flow_initialized && flow->received_ms > pre->last_flow_ms &&
                flow->received_ms - pre->last_flow_ms <= 100) {
                float dt = (flow->received_ms - pre->last_flow_ms) * 0.001f;
                float alpha = dt / (0.06f + dt);
                pre->velocity_north_m_s += alpha * (velocity[0] - pre->velocity_north_m_s);
                pre->velocity_east_m_s += alpha * (velocity[1] - pre->velocity_east_m_s);
            } else {
                pre->velocity_north_m_s = velocity[0];
                pre->velocity_east_m_s = velocity[1];
            }
            pre->last_flow_ms = flow->received_ms;
            pre->matched_flow = *flow;
            memcpy(pre->matched_gyro_rad_s, gyro, sizeof(gyro));
            memcpy(pre->matched_velocity_m_s, velocity, sizeof(velocity));
            pre->flow_initialized = 1;
        } else {
            ++pre->flow_pair_rejected;
        }
    }
    if (flow_reason(sample, now_ms) || !pre->flow_initialized ||
        now_ms < pre->last_flow_ms || now_ms - pre->last_flow_ms > MTF02_MAX_AGE_MS) {
        pre->flow_ready_since_ms = 0;
        if (!pre->last_flow_ms || now_ms < pre->last_flow_ms || now_ms - pre->last_flow_ms > 200)
            pre->flow_initialized = 0;
    }
}

void position_hold_apply_prefilter(PositionHold *hold, const HoldPrefilter *pre,
                                   uint64_t now_ms, const MspClient *msp)
{
    if (!hold || !hold->active || !pre || !msp) return;
    int flow_qualified = pre->flow_ready_since_ms && now_ms >= pre->flow_ready_since_ms &&
                         now_ms - pre->flow_ready_since_ms >= POSITION_HOLD_READY_MS;
    if (!flow_qualified) {
        hold->awaiting_flow_entry = 1;
        hold->horizontal_latched = 0;
        hold->flow_bad_since_ms = 0;
        hold->position_north_m = 0.0f;
        hold->position_east_m = 0.0f;
        hold->mode = HOLD_ALTITUDE_ONLY;
        hold->reason = "flow_not_ready_at_entry";
        hold->horizontal_mode=HOLD_HORIZONTAL_LEVEL;
        hold->horizontal_reason="flow_not_ready_at_entry";
    } else if (pre->flow_initialized && now_ms >= pre->last_flow_ms &&
               now_ms - pre->last_flow_ms <= 100) {
        hold->velocity_north_m_s = pre->velocity_north_m_s;
        hold->velocity_east_m_s = pre->velocity_east_m_s;
        hold->flow_ready_since_ms=pre->flow_ready_since_ms;
    }
    if (pre->range_initialized && now_ms >= pre->last_range_ms &&
        now_ms - pre->last_range_ms <= 100) {
        float vz = clip(pre->vertical_speed_m_s, -1.5f, 1.5f);
        hold->vertical_speed_m_s = vz;
        hold->vertical.velocity_m_s = vz;
        /* Soft altitude capture avoids negative integral windup during an
         * upward manual-to-autonomous handover climb. */
        hold->height_target_m = clip(hold->height_m + clip(vz * 0.12f, -0.06f, 0.10f),
                                     0.08f, 5.8f);
    }
    if (pre->hover_bias_valid)
        hold->altitude.integral_m_s2 = clip(pre->learned_hover_bias_m_s2, -1.5f, 2.5f);

    float vertical_cos = fmaxf(0.5f, cosf(msp->roll_deg * DEG_TO_RAD) *
                                     cosf(msp->pitch_deg * DEG_TO_RAD));
    hold->altitude.target_speed_m_s = clip(2.0f * (hold->height_target_m - hold->height_m), -0.6f, 0.8f);
    float speed_error = hold->altitude.target_speed_m_s - hold->vertical_speed_m_s;
    float az = clip(5.0f * speed_error + hold->altitude.integral_m_s2, -3.0f, 5.0f);
    float force_limit = FLIGHT_MAX_THRUST_N;
    if (isfinite(msp->battery_volts) && msp->battery_volts > 0.0f)
        force_limit = fminf(force_limit, FLIGHT_MAX_THRUST_N * powf(msp->battery_volts / 3.5f, 2.0f));
    hold->altitude.thrust_n = clip(FLIGHT_MASS_KG * (GRAVITY_M_S2 + az) / vertical_cos, 0.0f, force_limit);
}

void position_hold_sync_prefilter(PositionHold *hold, HoldPrefilter *pre,
                                  const Mtf02Sample *sample, uint64_t now_ms)
{
    if (!hold || !hold->active || !pre || hold->landing_active) return;
    if (hold->awaiting_flow_entry && pre->flow_ready_since_ms &&
        now_ms >= pre->flow_ready_since_ms &&
        now_ms - pre->flow_ready_since_ms >= POSITION_HOLD_READY_MS &&
        hold->vertical.mode == VERTICAL_TRACKING) {
        hold->awaiting_flow_entry = 0;
        hold->horizontal_latched = 0;
        hold->flow_bad_since_ms = 0;
        hold->position_north_m = 0.0f;
        hold->position_east_m = 0.0f;
        hold->velocity_north_m_s = pre->velocity_north_m_s;
        hold->velocity_east_m_s = pre->velocity_east_m_s;
        if (sample) hold->last_sample_ms = sample->received_ms;
        hold->mode = HOLD_TRACKING;
        hold->reason = "none";
        hold->horizontal_mode=HOLD_HORIZONTAL_POSITION;
        hold->horizontal_reason="none";
        hold->flow_ready_since_ms=pre->flow_ready_since_ms;
    }
    if (hold->vertical.mode == VERTICAL_TRACKING && !hold->altitude.limited &&
        now_ms >= hold->engaged_ms && now_ms - hold->engaged_ms >= 400 &&
        fabsf(hold->height_target_m - hold->height_m) <= 0.12f &&
        fabsf(hold->vertical_speed_m_s) <= 0.20f) {
        float target = clip(hold->altitude.integral_m_s2, -1.5f, 2.5f);
        if (!pre->hover_bias_valid) {
            pre->learned_hover_bias_m_s2 = target;
            pre->hover_bias_valid = 1;
        } else {
            pre->learned_hover_bias_m_s2 += 0.05f * (target - pre->learned_hover_bias_m_s2);
        }
    }
}

int position_hold_select(HoldSwitch *s, uint64_t now, int eligible,
                         int present, int stable, int sensor_ready, int active)
{
    if (!eligible) { memset(s, 0, sizeof(*s)); return 0; }
    if (stable) { memset(s, 0, sizeof(*s)); return 0; }
    if (s->failed) return -1;
    if (active) {
        /* Keep calling the layered controller: bad flow must not kill height
         * control, and transient range outliers use inertial prediction. */
        return 1;
    }
    if (sensor_ready) {
        if (!s->ready || now < s->ready_since_ms) { s->ready = 1; s->ready_since_ms = now; }
    } else s->ready = 0;
    if (!present) {
        if (!s->missing || now < s->missing_since_ms) { s->missing = 1; s->missing_since_ms = now; }
    } else s->missing = 0;
    return s->missing && s->ready && now - s->missing_since_ms >= POSITION_HOLD_ENGAGE_DELAY_MS &&
           now - s->ready_since_ms >= POSITION_HOLD_READY_MS;
}

static int position_hold_step_with_flow(PositionHold *hold, const Mtf02Sample *sample,
                       const Mtf02Sample *flow_sample,
                       uint64_t now_ms, const MspClient *msp,
                       unsigned alignment, float sensor_rotation_deg,
                       float offset_forward_m, float offset_left_m,
                       float rates[3])
{
    float velocity[2];

    if (!hold || !rates) return -1;
    if (hold->range_fault && !hold->landing_active) return -1;
    if (!attitude_valid(msp, now_ms)) {
        hold->reason = "attitude_unusable";
        return -1;
    }
    /* Lever-arm yaw rate from the compass heading; sign-safe by construction. */
    const float lever_heading_rate = heading_rate_rad_s(msp->yaw_deg, hold->last_yaw_deg,
                                                         now_ms, hold->last_yaw_ms, hold->yaw_seen);
    if (isfinite(msp->yaw_deg)) {
        hold->last_yaw_deg = msp->yaw_deg;
        hold->last_yaw_ms = now_ms;
        hold->yaw_seen = 1;
    }
    if (alignment > 8 || !isfinite(sensor_rotation_deg) || fabsf(sensor_rotation_deg) > 360.0f) {
        if (!hold->active) { hold->reason = "attitude_or_alignment"; return -1; }
        position_hold_request_landing(hold, now_ms, "alignment_landing");
        hold->horizontal_config_fault=1;
        alignment = MTF02_CONFIGURED_ALIGNMENT;
        sensor_rotation_deg = 0.0f;
    }
    if (hold->active && now_ms < hold->last_step_ms) {
        hold->reason = "control_gap";
        return -1;
    }
    if (hold->active && now_ms - hold->last_step_ms > 100) {
        position_hold_request_landing(hold, now_ms, "control_gap_landing");
        /* Fresh FC attitude remains usable; skip unobserved time rather than
         * integrating a long interval or withdrawing the current command. */
        hold->last_step_ms = now_ms;
        hold->vertical.time_ms = now_ms;
    }
    const Mtf02Sample unavailable = {0};
    if (!sample) sample = &unavailable;
    const float vertical_cos = cosf(msp->roll_deg * DEG_TO_RAD) * cosf(msp->pitch_deg * DEG_TO_RAD);
    const float height = sample->distance_mm * 0.001f * vertical_cos;

    if (!hold->active) {
        if (!position_hold_height_ready(sample, now_ms, msp)) {
            hold->reason = "entry_not_ready";
            return -1;
        }
        int horizontal_ready = !flow_reason(sample, now_ms) &&
            position_hold_ready(flow_sample, now_ms, msp, alignment, sensor_rotation_deg);
        velocity[0] = velocity[1] = 0.0f;
        if (horizontal_ready && estimate_velocity(flow_sample, msp, alignment, sensor_rotation_deg,
                                                  lever_heading_rate, offset_forward_m,
                                                  offset_left_m, velocity))
            return -1;
        position_hold_reset(hold);
        hold->horizontal_latched = !horizontal_ready;
        if (!horizontal_ready) hold->reason = "flow_not_ready_at_entry";
        hold->active = 1;
        hold->horizontal_mode=horizontal_ready?HOLD_HORIZONTAL_POSITION:HOLD_HORIZONTAL_LEVEL;
        hold->engaged_ms = now_ms;
        hold->last_step_ms = now_ms;
        hold->last_sample_ms = flow_sample->received_ms;
        hold->yaw_hold_deg = msp->yaw_deg;
        hold->velocity_north_m_s = velocity[0];
        hold->velocity_east_m_s = velocity[1];
        hold->height_m = hold->height_target_m = height;
        hold->last_range_ms = sample->range_received_ms;
        hold->altitude.thrust_n = FLIGHT_MASS_KG * GRAVITY_M_S2 / vertical_cos;
    }
    if (vertical_cos < cosf(25.0f * DEG_TO_RAD))
        position_hold_request_landing(hold, now_ms, "attitude_landing");

    float step_dt = (now_ms - hold->last_step_ms) * 0.001f;
    hold->last_step_ms = now_ms;
    const char *bad_range = range_reason(sample, now_ms);
    if (vertical_estimator_update(&hold->vertical, msp, now_ms, height,
                                  sample->range_received_ms, !bad_range)) {
        hold->reason = "vertical_estimator_invalid";
        return -1;
    }
    hold->height_m = hold->vertical.altitude_m;
    hold->vertical_speed_m_s = hold->vertical.velocity_m_s;
    hold->last_range_ms = sample->range_received_ms;
    if (!hold->landing_active &&
        (hold->vertical.mode == VERTICAL_UNCERTAIN ||
         (hold->range_bad_since_ms &&
          now_ms - hold->range_bad_since_ms >= POSITION_HOLD_HEIGHT_GRACE_MS &&
          hold->vertical.mode != VERTICAL_TRACKING))) {
        position_hold_request_landing(hold, now_ms, "height_reference_landing");
    }
    int height_predicting = hold->vertical.mode != VERTICAL_TRACKING;
    if (height_predicting) {
        if (!hold->range_bad_since_ms) {
            hold->range_bad_since_ms = now_ms;
            /* Preserve hover bias, but discard any transient climb demand.
             * Never add vertical force merely because a rejected measurement
             * or coasting estimate appears below the original target. */
            hold->recovery_thrust_n = fminf(hold->altitude.thrust_n * vertical_cos,
                fmaxf(0.0f, FLIGHT_MASS_KG * (GRAVITY_M_S2 + hold->altitude.integral_m_s2)));
        }
    } else {
        hold->range_bad_since_ms = 0;
        hold->recovery_thrust_n = 0.0f;
    }
    if (hold->landing_active) {
        hold->mode = HOLD_LANDING;
        hold->reason = hold->landing_reason;
        hold->horizontal_latched = 1;
        float descend_rate = !bad_range && height < 0.20f ? 0.10f : POSITION_HOLD_LANDING_RATE_M_S;
        hold->height_target_m = fmaxf(hold->height_m - 0.15f,
                                    hold->height_target_m - descend_rate * step_dt);
        /* The ToF blind zone is below normal altitude-control admission.
         * Require new, stable close samples and a gradual unload near the
         * surface. A hovering roof return at 10 cm cannot stop the motors. */
        /* SensorManager retains raw values/quality/stamps when rejecting a
         * blind-zone plateau. Freshness alone cannot make that valid again.
         * This legacy heuristic is NOT a verified touchdown/stop authority. */
        int range_fresh = sample->range_valid && sample->range_received_ms &&
                          now_ms >= sample->range_received_ms &&
                          now_ms - sample->range_received_ms <= MTF02_MAX_AGE_MS &&
                          sample->range_quality && height > 0.0f;
        int close = range_fresh && height <= 0.06f &&
                    now_ms - hold->landing_started_ms >= 1500 &&
                    fabsf(msp->rates_rad_s[0]) < 0.15f &&
                    fabsf(msp->rates_rad_s[1]) < 0.15f &&
                    fabsf(msp->rates_rad_s[2]) < 0.15f;
        /* If horizontal velocity is observable, a sliding low surface is not
         * a settled landing. Unobservable motion remains an explicit limit. */
        if (hold->horizontal_mode==HOLD_HORIZONTAL_VELOCITY &&
            hypotf(hold->velocity_north_m_s,hold->velocity_east_m_s)>.15f) close=0;
        if (sample->range_received_ms != hold->landing_range_ms) {
            if (!hold->landing_range_ms || sample->range_received_ms < hold->landing_range_ms ||
                sample->range_received_ms - hold->landing_range_ms > 100 ||
                fabsf(height - hold->landing_range_m) > 0.006f) close = 0;
            hold->landing_range_ms = sample->range_received_ms;
            hold->landing_range_m = height;
        }
        if (!close) {
            hold->landing_touchdown_since_ms = 0;
            hold->landing_settle_force_n = hold->landing_hover_force_n;
        } else {
            if (!hold->landing_touchdown_since_ms) hold->landing_touchdown_since_ms = now_ms;
            if (now_ms - hold->landing_touchdown_since_ms >= 600) {
                hold->landing_settle_force_n = fmaxf(0.0f,
                    hold->landing_settle_force_n - 0.25f * step_dt);
                if (hold->landing_settle_force_n <= 0.5f * hold->landing_hover_force_n)
                    hold->landed = 1;
            }
        }
    }
    float range_dt = hold->vertical.fresh_correction ? hold->vertical.correction_dt_s : 0.0f;
    /* Horizontal flow needs distance to its current surface, not a confident
     * altitude relative to the original ground. In particular a terrain step
     * must not zero an otherwise usable horizontal brake. */
    float clearance_m=flow_sample?flow_sample->distance_mm*.001f*vertical_cos:0.0f;
    if (hold->awaiting_flow_entry && !hold->landing_active) {
        hold->mode = HOLD_ALTITUDE_ONLY;
        hold->reason = "flow_not_ready_at_entry";
        hold->horizontal_mode=HOLD_HORIZONTAL_LEVEL;
        hold->horizontal_reason="flow_not_ready_at_entry";
    } else {
        const char *bad_flow = flow_reason(sample, now_ms);
        if (!bad_flow) bad_flow = flow_reason(flow_sample, now_ms);
        if (!bad_flow && (bad_range || range_reason(flow_sample,now_ms)))
            bad_flow = "flow_range_unavailable";
        if (!bad_flow && hold->horizontal_config_fault) bad_flow="flow_alignment_unusable";
        if (!bad_flow && hold->landing_active && vertical_cos<cosf(15.0f*DEG_TO_RAD))
            bad_flow="landing_attitude_recovery";
        if (!bad_flow && estimate_velocity_at_height(flow_sample, msp, alignment,
                                                     sensor_rotation_deg, lever_heading_rate,
                                                     offset_forward_m, offset_left_m,
                                                     clearance_m, velocity, hold))
            bad_flow = "flow_velocity_or_gyro_window";
        if (bad_flow) {
            hold->flow_ready_since_ms=0;
            if (!hold->flow_bad_since_ms) hold->flow_bad_since_ms = now_ms;
            if (now_ms - hold->flow_bad_since_ms >= POSITION_HOLD_FLOW_GRACE_MS)
                hold->horizontal_latched = 1;
            if (!hold->horizontal_latched || strcmp(hold->reason, "flow_not_ready_at_entry"))
                hold->reason = bad_flow;
            hold->horizontal_reason=bad_flow;
            hold->horizontal_mode=now_ms-hold->flow_bad_since_ms<POSITION_HOLD_FLOW_GRACE_MS &&
                                  hold->flow_used_ms?HOLD_HORIZONTAL_GRACE:HOLD_HORIZONTAL_LEVEL;
            float decay=step_dt>0.0f?expf(-step_dt/.25f):1.0f;
            hold->velocity_north_m_s*=decay;hold->velocity_east_m_s*=decay;
            if (hold->horizontal_mode==HOLD_HORIZONTAL_LEVEL) {
                float trim_decay=step_dt>0.0f?expf(-step_dt/.5f):1.0f;
                hold->horizontal.integral_north_m_s2*=trim_decay;hold->horizontal.integral_east_m_s2*=trim_decay;
            }
        } else {
            int resumed=hold->flow_bad_since_ms!=0;
            if (hold->flow_bad_since_ms) {
                if (now_ms - hold->flow_bad_since_ms >= POSITION_HOLD_FLOW_GRACE_MS)
                    hold->horizontal_latched = 1;
            }
            hold->flow_bad_since_ms = 0;
            if (!hold->flow_ready_since_ms) hold->flow_ready_since_ms=now_ms;
            if (flow_sample->received_ms!=hold->last_sample_ms) {
                float dt=flow_sample->received_ms>hold->last_sample_ms?
                         (flow_sample->received_ms-hold->last_sample_ms)*.001f:0.0f;
                int gap=dt<=0.0f || dt>.1f;
                if (gap) {
                    /* The declared short grace keeps the anchor but never
                     * integrates its unobserved interval as measured motion. */
                    if (!resumed) hold->horizontal_latched=1;
                    hold->flow_ready_since_ms=now_ms;
                }
                float alpha=gap?1.0f:dt/(.06f+dt);
                float vn=hold->velocity_north_m_s+alpha*(velocity[0]-hold->velocity_north_m_s);
                float ve=hold->velocity_east_m_s+alpha*(velocity[1]-hold->velocity_east_m_s);
                if (!gap && !resumed && !hold->horizontal_latched && !hold->landing_active) {
                    hold->position_north_m=clip(hold->position_north_m+
                        .5f*(hold->velocity_north_m_s+vn)*dt,-POSITION_HOLD_MAX_POSITION_M,POSITION_HOLD_MAX_POSITION_M);
                    hold->position_east_m=clip(hold->position_east_m+
                        .5f*(hold->velocity_east_m_s+ve)*dt,-POSITION_HOLD_MAX_POSITION_M,POSITION_HOLD_MAX_POSITION_M);
                }
                hold->velocity_north_m_s=vn;hold->velocity_east_m_s=ve;
                hold->last_sample_ms=flow_sample->received_ms;
                /* During braking, integrate velocity error rather than an old
                 * position error. Do not wind up while tilt/accel is limited. */
                int brake=hold->landing_active || hold->horizontal_latched;
                int qualified=!brake || now_ms-hold->flow_ready_since_ms>=POSITION_HOLD_READY_MS;
                if (!gap && qualified && (!brake || clearance_m>.20f)) {
                    const HorizontalFeedbackInput trim_input = {
                        .position_north_m = hold->position_north_m,
                        .position_east_m = hold->position_east_m,
                        .velocity_north_m_s = vn, .velocity_east_m_s = ve,
                        .step_dt_s = dt, .braking = brake,
                        .track_target = !brake,
                    };
                    horizontal_feedback_integrate(&hold->horizontal, &trim_input);
                }
            }
            if (!hold->horizontal_latched && !hold->landing_active) {
                int velocity_target = hold->horizontal.target.mode == HORIZONTAL_TARGET_VELOCITY;
                hold->horizontal_mode=velocity_target?HOLD_HORIZONTAL_VELOCITY:HOLD_HORIZONTAL_POSITION;
                hold->horizontal_reason=velocity_target?"velocity_target":"none";
            } else if (now_ms-hold->flow_ready_since_ms>=POSITION_HOLD_READY_MS) {
                hold->horizontal_mode=HOLD_HORIZONTAL_VELOCITY;
                hold->horizontal_reason="velocity_brake";
            } else {
                hold->horizontal_mode=HOLD_HORIZONTAL_LEVEL;
                hold->horizontal_reason="brake_qualifying";
            }
            hold->reason=hold->horizontal_reason;
        }
        hold->mode=hold->horizontal_mode==HOLD_HORIZONTAL_POSITION?HOLD_TRACKING:
                   hold->horizontal_mode==HOLD_HORIZONTAL_VELOCITY?HOLD_VELOCITY:
                   hold->horizontal_mode==HOLD_HORIZONTAL_GRACE?HOLD_FLOW_GRACE:HOLD_ALTITUDE_ONLY;
    }
    /* Horizontal quality loss alone keeps height/yaw/level control active.
     * Track the observation gap for diagnostics without requesting descent;
     * range/attitude/config faults retain their independent landing paths.
     * Only qualified horizontal feedback clears the diagnostic interval. */
    if (hold->horizontal_mode==HOLD_HORIZONTAL_POSITION ||
        hold->horizontal_mode==HOLD_HORIZONTAL_VELOCITY) {
        hold->horizontal_unavailable_since_ms=0;
    } else if (!hold->landing_active) {
        if (!hold->horizontal_unavailable_since_ms)
            hold->horizontal_unavailable_since_ms=now_ms;
    }
    if (hold->landing_active) {
        hold->mode = HOLD_LANDING;
        hold->reason = hold->landed ? "landing_complete" : hold->landing_reason;
    } else if (hold->vertical.mode != VERTICAL_TRACKING) {
        hold->mode = hold->vertical.mode == VERTICAL_INERTIAL ?
                     HOLD_HEIGHT_PREDICTING : HOLD_HEIGHT_UNCERTAIN;
        hold->reason = hold->vertical.reason;
    }

    /* Two independent feedback states. This compatibility coordinator owns
     * estimation/landing policy and merges outputs; neither loop sends RC. */
    const AltitudeFeedbackInput altitude_input = {
        .target_height_m = hold->height_target_m,
        .height_m = hold->height_m,
        .speed_m_s = hold->vertical_speed_m_s,
        .vertical_cos = vertical_cos,
        .correction_dt_s = range_dt,
        .step_dt_s = step_dt,
        .battery_volts = msp->battery_volts,
        .predicting = height_predicting,
        .landing = hold->landing_active,
        .landed = hold->landed,
        .recovery_force_n = hold->recovery_thrust_n,
        .landing_hover_force_n = hold->landing_hover_force_n,
        .landing_settle_force_n = hold->landing_settle_force_n,
        .landing_elapsed_s = (now_ms - hold->landing_started_ms) / 1000.0f,
        .touchdown_settling = hold->landing_touchdown_since_ms &&
                             now_ms - hold->landing_touchdown_since_ms >= 600,
    };
    altitude_feedback_step(&hold->altitude, &altitude_input);
    const HorizontalFeedbackInput horizontal_input = {
        .track_target = !hold->landing_active && !hold->horizontal_latched &&
                        !hold->flow_bad_since_ms &&
                        (hold->horizontal_mode == HOLD_HORIZONTAL_POSITION ||
                         hold->horizontal_mode == HOLD_HORIZONTAL_VELOCITY),
        .position_north_m = hold->position_north_m,
        .position_east_m = hold->position_east_m,
        .velocity_north_m_s = hold->velocity_north_m_s,
        .velocity_east_m_s = hold->velocity_east_m_s,
        .step_dt_s = step_dt,
        .feedback_available = hold->horizontal_mode != HOLD_HORIZONTAL_LEVEL,
        .hold_position = hold->horizontal_mode == HOLD_HORIZONTAL_POSITION &&
                         !hold->landing_active,
        .braking = hold->horizontal_mode == HOLD_HORIZONTAL_LEVEL ||
                   hold->horizontal_mode == HOLD_HORIZONTAL_GRACE ||
                   hold->horizontal_latched || hold->landing_active,
        .level_required = hold->horizontal_config_fault ||
            (hold->landing_active && vertical_cos < cosf(15.0f * DEG_TO_RAD)),
        .landed = hold->landed,
        .landing_scale = hold->landing_active && !bad_range ?
                         clip((height-.08f)/.07f, 0.0f, 1.0f) : 1.0f,
    };
    horizontal_feedback_step(&hold->horizontal, &horizontal_input);
    /* INAV heading grows clockwise, opposite to the body gyro Z convention. */
    float target_yaw_rate = -POSITION_HOLD_YAW_GAIN * wrap_degrees(hold->yaw_hold_deg - msp->yaw_deg) * DEG_TO_RAD -
                      0.3f * msp->rates_rad_s[2];
    rates[2] = clip(target_yaw_rate, -0.5f, 0.5f);
    horizontal_rates(hold,msp,now_ms,rates);
    return 0;
}

int position_hold_step(PositionHold *hold, const Mtf02Sample *sample,
                       uint64_t now_ms, const MspClient *msp, unsigned alignment,
                       float sensor_rotation_deg,
                       float sensor_offset_forward_m, float sensor_offset_left_m,
                       float rates[3])
{
    return position_hold_step_with_flow(hold, sample, sample, now_ms, msp,
                                        alignment, sensor_rotation_deg,
                                        sensor_offset_forward_m, sensor_offset_left_m,
                                        rates);
}

int position_hold_step_prefiltered(PositionHold *hold, HoldPrefilter *pre,
                                   const Mtf02Sample *sample, uint64_t now_ms,
                                   const MspClient *msp, unsigned alignment,
                                   float sensor_rotation_deg,
                                   float sensor_offset_forward_m, float sensor_offset_left_m,
                                   float rates[3])
{
    if (!hold || !rates) return -1;
    const Mtf02Sample *flow = pre ? &pre->matched_flow : sample;
    int was_active = hold->active;
    if (was_active && pre)
        position_hold_sync_prefilter(hold, pre, flow, now_ms);
    if (position_hold_step_with_flow(hold, sample, flow, now_ms, msp, alignment,
                                     sensor_rotation_deg, sensor_offset_forward_m,
                                     sensor_offset_left_m, rates))
        return -1;
    if (!was_active && hold->active && pre) {
        position_hold_apply_prefilter(hold, pre, now_ms, msp);
        /* Recompute first-frame attitude rate commands if entry switched to
         * awaiting_flow_entry (level target) or seeded prefiltered velocity. */
        const HorizontalFeedbackInput entry_input = {
            .position_north_m = hold->position_north_m,
            .position_east_m = hold->position_east_m,
            .velocity_north_m_s = hold->velocity_north_m_s,
            .velocity_east_m_s = hold->velocity_east_m_s,
            .feedback_available = hold->horizontal_mode == HOLD_HORIZONTAL_POSITION,
            .hold_position = 1, .landing_scale = 1.0f,
        };
        horizontal_feedback_step(&hold->horizontal, &entry_input);
        horizontal_rates(hold,msp,now_ms,rates);
    } else if (was_active && pre) {
        position_hold_sync_prefilter(hold, pre, flow, now_ms);
    }
    return 0;
}
