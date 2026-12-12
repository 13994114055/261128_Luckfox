/* msp_tele.c — 遥测语义层实现 */
#include "miromsp/msp_tele.h"
#include <string.h>
#include <math.h>
#include <float.h>

void msp_tele_init(msp_tele_t *t)
{
    if (!t) return;
    memset(t, 0, sizeof(*t));
    for (int i = 0; i < MSP_NCH_MAX; i++) t->ch[i] = 1500;
}

int msp_tele_parse_armed(const msp_frame_t *ids, const msp_frame_t *status,
                         uint8_t *armed)
{
    if (!armed) return -1;
    *armed = 0;
    if (!ids || !status || ids->dir != MSP_DIR_FROM_FC ||
        status->dir != MSP_DIR_FROM_FC || ids->cmd != MSP_BOXIDS ||
        status->cmd != MSP_STATUS || !ids->len || status->len < 11) return -1;
    int arm_index = -1;
    for (unsigned i = 0; i < ids->len; ++i) {
        if (ids->data[i] != 0) continue;
        if (arm_index >= 0 || i >= 32) return -1;
        arm_index = (int)i;
    }
    if (arm_index < 0) return -1;
    const uint32_t flags = (uint32_t)status->data[6] |
        ((uint32_t)status->data[7] << 8) |
        ((uint32_t)status->data[8] << 16) |
        ((uint32_t)status->data[9] << 24);
    *armed = (uint8_t)((flags >> arm_index) & 1u);
    return 0;
}

int msp_tele_read_armed(msp_client_t *c, uint8_t *armed)
{
    if (!armed) return -1;
    *armed = 0;
    if (!c) return -1;
    msp_frame_t ids, status;
    if (msp_client_request(c, MSP_BOXIDS, NULL, 0, &ids) != 0 ||
        ids.dir != MSP_DIR_FROM_FC || ids.cmd != MSP_BOXIDS || !ids.len ||
        msp_client_request(c, MSP_STATUS, NULL, 0, &status) != 0) return -1;
    return msp_tele_parse_armed(&ids, &status, armed);
}

int msp_tele_read_rc(msp_client_t *c, msp_tele_t *t)
{
    msp_frame_t f;
    if (!c || !t) return -1;
    if (msp_client_request(c, MSP_RC, NULL, 0, &f) != 0) return -1;
    return msp_tele_parse_rc(&f, t);
}

int msp_tele_parse_rc(const msp_frame_t *frame, msp_tele_t *t)
{
    if (!frame || !t || frame->dir != MSP_DIR_FROM_FC ||
        frame->cmd != MSP_RC || frame->len < 8 || frame->len % 2) return -1;
    int n = frame->len / 2;
    if (n > MSP_NCH_MAX) n = MSP_NCH_MAX;
    for (int i = 0; i < n; i++)
        t->ch[i] = (int16_t)(frame->data[i * 2] | (frame->data[i * 2 + 1] << 8));
    t->nch = n;
    return 0;
}

int msp_tele_read_boxes(msp_client_t *c, msp_tele_t *t)
{
    msp_frame_t f;

    if (msp_client_request(c, MSP_BOXIDS, NULL, 0, &f) == 0) {
        int n = f.len > MSP_NBOX_MAX ? MSP_NBOX_MAX : f.len;
        memcpy(t->box_ids, f.data, (size_t)n);
        t->nids = n;
    }

    if (msp_client_request(c, MSP_ACTIVEBOXES, NULL, 0, &f) == 0 && f.len >= 4) {
        t->boxes = (uint32_t)f.data[0] | ((uint32_t)f.data[1] << 8) |
                   ((uint32_t)f.data[2] << 16) | ((uint32_t)f.data[3] << 24);
    }

    t->got_boxes = (t->nids > 0);
    return t->got_boxes ? 0 : -1;
}

int msp_tele_read_attitude(msp_client_t *c, msp_tele_t *t)
{
    msp_frame_t f;
    if (msp_client_request(c, MSP_ATTITUDE, NULL, 0, &f) != 0)
        return -1;
    return msp_tele_parse_attitude(&f, t);
}

int msp_tele_parse_attitude(const msp_frame_t *frame, msp_tele_t *t)
{
    if (!frame || !t || frame->cmd != MSP_ATTITUDE || frame->len < 6)
        return -1;

    t->att_roll = (int16_t)(frame->data[0] | (frame->data[1] << 8));
    t->att_pitch = (int16_t)(frame->data[2] | (frame->data[3] << 8));
    t->att_yaw = (int16_t)(frame->data[4] | (frame->data[5] << 8));
    t->got_att = 1;
    return 0;
}

int msp_tele_read_altitude(msp_client_t *c, msp_tele_t *t)
{
    msp_frame_t f;
    if (msp_client_request(c, MSP_ALTITUDE, NULL, 0, &f) != 0 || f.len < 6) return -1;

    int32_t v = (int32_t)((uint32_t)f.data[0] | ((uint32_t)f.data[1] << 8) |
                          ((uint32_t)f.data[2] << 16) | ((uint32_t)f.data[3] << 24));
    t->alt_cm = v;
    t->got_alt = 1;
    return 0;
}

int msp_tele_read_raw_imu(msp_client_t *c, msp_tele_t *t)
{
    msp_frame_t f;
    if (!t) return -1;
    t->got_imu = 0;
    t->got_gyro_raw = 0;
    if (msp_client_request(c, MSP_RAW_IMU, NULL, 0, &f) != 0 ||
        msp_tele_parse_raw_imu(&f, t->accel_raw_lsb) != 0)
        return -1;
    t->got_imu = 1;
    if (msp_tele_parse_raw_gyro(&f, t->gyro_raw_lsb) == 0)
        t->got_gyro_raw = 1;
    return 0;
}

int msp_tele_parse_raw_gyro(const msp_frame_t *frame, int16_t gyro_raw_lsb[3])
{
    if (!frame || !gyro_raw_lsb || frame->dir != MSP_DIR_FROM_FC ||
        frame->cmd != MSP_RAW_IMU || frame->len < 12) return -1;
    for (int i = 0; i < 3; ++i)
        gyro_raw_lsb[i] = (int16_t)(frame->data[6 + 2 * i] |
                                  (frame->data[7 + 2 * i] << 8));
    return 0;
}

int msp_tele_parse_gyro_rad_s(const msp_frame_t *frame,
                             float deg_s_per_count, float gyro_rad_s[3])
{
    int16_t raw[3];
    float converted[3];
    if (!gyro_rad_s || !isfinite(deg_s_per_count) ||
        deg_s_per_count <= 0.0f ||
        msp_tele_parse_raw_gyro(frame, raw) != 0) return -1;
    for (int i = 0; i < 3; ++i) {
        const double value = (double)raw[i] * deg_s_per_count *
                             0.017453292519943295;
        if (value > FLT_MAX || value < -FLT_MAX) return -1;
        converted[i] = (float)value;
        if (!isfinite(converted[i])) return -1;
    }
    memcpy(gyro_rad_s, converted, sizeof(converted));
    return 0;
}

int msp_tele_parse_raw_imu(const msp_frame_t *frame, int16_t accel_raw_lsb[3])
{
    if (!frame || !accel_raw_lsb || frame->dir != MSP_DIR_FROM_FC ||
        frame->cmd != MSP_RAW_IMU || frame->len < 6)
        return -1;
    for (int i = 0; i < 3; ++i)
        accel_raw_lsb[i] =
            (int16_t)(frame->data[2 * i] | (frame->data[2 * i + 1] << 8));
    return 0;
}

int msp_tele_box_active(const msp_tele_t *t, uint8_t permanent_id)
{
    if (!t || !t->nids) return -1;
    for (int i = 0; i < t->nids; i++) {
        if (t->box_ids[i] == permanent_id)
            return (t->boxes >> i) & 1u;
    }
    return -1;
}

int msp_tele_poll_all(msp_client_t *c, msp_tele_t *t)
{
    int ok = 0;
    ok += (msp_tele_read_rc(c, t) == 0);
    ok += (msp_tele_read_boxes(c, t) == 0);
    ok += (msp_tele_read_attitude(c, t) == 0);
    ok += (msp_tele_read_altitude(c, t) == 0);
    return ok;
}
