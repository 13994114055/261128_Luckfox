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

    /* 姿态：roll/pitch 为 0.1°，yaw/heading 为整度；高度为 cm。 */
    int16_t  att_roll, att_pitch, att_yaw;
    int32_t  alt_cm;
    int      got_att, got_alt;

    /* MSP_RAW_IMU acceleration. The scale is firmware-dependent, so the
     * telemetry layer preserves the raw signed samples. */
    int16_t  accel_raw_lsb[3];
    /* Betaflight MSP_RAW_IMU gyro fields, bytes 6..11. Sensor-scale
     * dependent: do not interpret these integers directly as deg/s. */
    int16_t  gyro_raw_lsb[3];
    int      got_gyro_raw;
    int      got_imu;

    /* 有效性时间戳由调用者自己维护（本库不持有时钟） */
} msp_tele_t;

void msp_tele_init(msp_tele_t *t);

/* Betaflight STATUS (101) first 32 packed mode bits, mapped by BOXIDS (119).
 * ARM permanent ID 0 reports actual ARMING_FLAG(ARMED), NOT the AUX request.
 * Unknown/duplicate/out-of-first-32 mapping and malformed frames fail closed.
 * Output is zeroed on failure; callers must use the return code as validity. */
int msp_tele_parse_armed(const msp_frame_t *ids, const msp_frame_t *status,
                         uint8_t *armed);
/* Fresh mapping + status each time; no reuse of stale mode bits/ID caches. */
int msp_tele_read_armed(msp_client_t *c, uint8_t *armed);

/* 拉取通道。返回 0 成功。 */
int msp_tele_read_rc(msp_client_t *c, msp_tele_t *t);
/* MSP105 reports semantic R/P/Y/T, AUX1..., independently of the receiver's
 * AETR input map used by MSP200. Decode only; no range clamping or IO. */
int msp_tele_parse_rc(const msp_frame_t *frame, msp_tele_t *t);

/* 拉取模式位图（ACTIVEBOXES + BOXIDS）。返回 0 成功。 */
int msp_tele_read_boxes(msp_client_t *c, msp_tele_t *t);

/* 拉取姿态 / 高度 */
int msp_tele_read_attitude(msp_client_t *c, msp_tele_t *t);
int msp_tele_read_altitude(msp_client_t *c, msp_tele_t *t);
int msp_tele_read_raw_imu(msp_client_t *c, msp_tele_t *t);

/* Decode standard MSP_ATTITUDE fields without performing IO. */
int msp_tele_parse_attitude(const msp_frame_t *frame, msp_tele_t *t);

/* Decode the first three signed little-endian acceleration fields from an
 * MSP_RAW_IMU frame without performing IO. */
int msp_tele_parse_raw_imu(const msp_frame_t *frame, int16_t accel_raw_lsb[3]);

/* Parse gyro counts only; requires a successful FC reply and >=12 bytes.
 * This function deliberately performs no physical-unit conversion. */
int msp_tele_parse_raw_gyro(const msp_frame_t *frame, int16_t gyro_raw_lsb[3]);

/* Explicit opt-in conversion with caller-verified deg/s per count.
 * No default scale, axis remapping, bias removal, freshness or validity
 * publication. Failure leaves output untouched. */
int msp_tele_parse_gyro_rad_s(const msp_frame_t *frame,
                             float deg_s_per_count, float gyro_rad_s[3]);

/*
 * 查某个永久 ID 的模式是否激活。
 * 返回 1 激活 / 0 未激活 / -1 未找到该 ID。
 */
int msp_tele_box_active(const msp_tele_t *t, uint8_t permanent_id);

/* 便捷：一次拉全部（用于低频监控，不适合 50Hz 循环） */
int msp_tele_poll_all(msp_client_t *c, msp_tele_t *t);

#endif /* MIROMSP_TELE_H */
