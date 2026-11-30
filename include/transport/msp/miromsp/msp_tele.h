/*
 * msp_tele.h — 遥测语义层
 *
 * 把"字节"翻译成"飞控状态"：通道值、模式位、姿态、高度。
 * 上层（状态机/控制律）只跟这个结构打交道，不碰原始字节。
 */
#ifndef MIROMSP_TELE_H
#define MIROMSP_TELE_H

#include <stdint.h>
#include "miromsp/msp_client.h"

#define MSP_NCH_MAX  16
#define MSP_NBOX_MAX 32

typedef struct {
    /* 通道（下标 0 = ch1） */
    int16_t  ch[MSP_NCH_MAX];
    int      nch;

    /* 模式位：bit i 对应 box_ids[i] 那个模式是否激活 */
    uint32_t boxes;
    uint8_t  box_ids[MSP_NBOX_MAX];
    int      nids;
    int      got_boxes;

    /* 姿态（0.1°）与高度（cm） */
    int16_t  att_roll, att_pitch, att_yaw;
    int32_t  alt_cm;
    int      got_att, got_alt;

    /* MSP_RAW_IMU acceleration. The scale is firmware-dependent, so the
     * telemetry layer preserves the raw signed samples. */
    int16_t  accel_raw_lsb[3];
    int      got_imu;

    /* 有效性时间戳由调用者自己维护（本库不持有时钟） */
} msp_tele_t;

void msp_tele_init(msp_tele_t *t);

/* 拉取通道。返回 0 成功。 */
int msp_tele_read_rc(msp_client_t *c, msp_tele_t *t);

/* 拉取模式位图（ACTIVEBOXES + BOXIDS）。返回 0 成功。 */
int msp_tele_read_boxes(msp_client_t *c, msp_tele_t *t);

/* 拉取姿态 / 高度 */
int msp_tele_read_attitude(msp_client_t *c, msp_tele_t *t);
int msp_tele_read_altitude(msp_client_t *c, msp_tele_t *t);
int msp_tele_read_raw_imu(msp_client_t *c, msp_tele_t *t);

/* Decode the first three signed little-endian acceleration fields from an
 * MSP_RAW_IMU frame without performing IO. */
int msp_tele_parse_raw_imu(const msp_frame_t *frame, int16_t accel_raw_lsb[3]);

/*
 * 查某个永久 ID 的模式是否激活。
 * 返回 1 激活 / 0 未激活 / -1 未找到该 ID。
 */
int msp_tele_box_active(const msp_tele_t *t, uint8_t permanent_id);

/* 便捷：一次拉全部（用于低频监控，不适合 50Hz 循环） */
int msp_tele_poll_all(msp_client_t *c, msp_tele_t *t);

#endif /* MIROMSP_TELE_H */
