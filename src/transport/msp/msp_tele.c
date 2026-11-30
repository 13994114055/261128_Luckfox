/* msp_tele.c — 遥测语义层实现 */
#include "miromsp/msp_tele.h"
#include <string.h>

void msp_tele_init(msp_tele_t *t)
{
    if (!t) return;
    memset(t, 0, sizeof(*t));
    for (int i = 0; i < MSP_NCH_MAX; i++) t->ch[i] = 1500;
}

int msp_tele_read_rc(msp_client_t *c, msp_tele_t *t)
{
    msp_frame_t f;
    if (msp_client_request(c, MSP_RC, NULL, 0, &f) != 0) return -1;

    int n = f.len / 2;
    if (n > MSP_NCH_MAX) n = MSP_NCH_MAX;
    for (int i = 0; i < n; i++)
        t->ch[i] = (int16_t)(f.data[i * 2] | (f.data[i * 2 + 1] << 8));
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
    if (msp_client_request(c, MSP_ATTITUDE, NULL, 0, &f) != 0 || f.len < 6) return -1;

    t->att_roll  = (int16_t)(f.data[0] | (f.data[1] << 8));
    t->att_pitch = (int16_t)(f.data[2] | (f.data[3] << 8));
    t->att_yaw   = (int16_t)(f.data[4] | (f.data[5] << 8));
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
    if (msp_client_request(c, MSP_RAW_IMU, NULL, 0, &f) != 0 ||
        msp_tele_parse_raw_imu(&f, t->accel_raw_lsb) != 0)
        return -1;
    t->got_imu = 1;
    return 0;
}

int msp_tele_parse_raw_imu(const msp_frame_t *frame, int16_t accel_raw_lsb[3])
{
    if (!frame || !accel_raw_lsb || frame->cmd != MSP_RAW_IMU || frame->len < 6)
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
