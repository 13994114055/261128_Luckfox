/*
 * msp_proto.h — MSP 协议帧层（纯编解码，无 IO、无内存分配）
 *
 * 职责：把"一帧 MSP"和"字节流"互相转换。
 * 不关心串口、不关心超时——那些在 msp_io / msp_client 层。
 *
 * 帧格式（MSP v1）：
 *   '$' 'M' '<' len cmd payload[0..len-1] csum
 *   csum = len XOR cmd XOR payload[0..len-1]
 */
#ifndef MIROMSP_PROTO_H
#define MIROMSP_PROTO_H

#include <stdint.h>
#include <stddef.h>

#define MSP_MAX_PAYLOAD 255
#define MSP_FRAME_MAX   (6 + MSP_MAX_PAYLOAD)
#define MSP2_MAX_PAYLOAD 512
#define MSP2_FRAME_MAX   (9 + MSP2_MAX_PAYLOAD)

/* 方向字节 */
#define MSP_DIR_TO_FC    '<'
#define MSP_DIR_FROM_FC  '>'
#define MSP_DIR_ERROR    '!'

/* 常用命令号 */
enum {
    MSP_API_VERSION   = 1,
    MSP_FC_VARIANT    = 2,
    MSP_FC_VERSION    = 3,
    MSP_STATUS        = 101,
    MSP_RAW_IMU       = 102,
    MSP_MOTOR         = 104,
    MSP_RC            = 105,
    MSP_ATTITUDE      = 108,
    MSP_ALTITUDE      = 109,
    MSP_ACTIVEBOXES   = 113,
    MSP_BOXIDS        = 119,
    MSP_SET_RAW_RC    = 200,
    MSP_ACC_CALIBRATION = 205,
};

/* 一帧解析结果 */
typedef struct {
    uint8_t dir;                     /* '<' / '>' / '!' */
    uint8_t cmd;
    uint8_t len;
    uint8_t data[MSP_MAX_PAYLOAD];
} msp_frame_t;

/* 流式解析器（逐字节喂入，攒够一帧返回 1） */
typedef struct {
    uint8_t state;
    uint8_t dir;
    uint8_t len;
    uint8_t cmd;
    uint8_t sum;
    uint8_t idx;
    uint32_t checksum_errors;
    uint8_t data[MSP_MAX_PAYLOAD];
} msp_parser_t;

typedef struct {
    uint8_t dir;
    uint8_t flags;
    uint16_t cmd;
    uint16_t len;
    uint8_t data[MSP2_MAX_PAYLOAD];
} msp2_frame_t;

typedef struct {
    uint8_t state;
    uint8_t dir;
    uint8_t flags;
    uint16_t cmd;
    uint16_t len;
    uint16_t idx;
    uint8_t crc;
    uint8_t data[MSP2_MAX_PAYLOAD];
} msp2_parser_t;

void msp_parser_init(msp_parser_t *p);

/* 喂一个字节；攒满一帧写入 *out 并返回 1，否则 0。校验错则丢弃并返回 0。 */
int msp_parser_feed(msp_parser_t *p, uint8_t byte, msp_frame_t *out);
void msp2_parser_init(msp2_parser_t *p);
int msp2_parser_feed(msp2_parser_t *p, uint8_t byte, msp2_frame_t *out);

/*
 * 编码一帧到 out（容量至少 6+len）。
 * 返回写入字节数，参数非法返回 0。
 */
size_t msp_encode(uint8_t dir, uint8_t cmd,
                  const uint8_t *payload, uint8_t len,
                  uint8_t *out, size_t cap);

/* DVB-S2 CRC8（MSP v2 用，预留） */
uint8_t msp_crc8_dvb_s2(uint8_t crc, uint8_t byte);
size_t msp2_encode(uint8_t dir, uint8_t flags, uint16_t cmd,
                   const uint8_t *payload, uint16_t len,
                   uint8_t *out, size_t cap);

#endif /* MIROMSP_PROTO_H */
