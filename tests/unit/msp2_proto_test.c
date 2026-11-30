#include "miromsp/msp_proto.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    static const uint8_t payload[] = {0x30, 0x2f, 0x01, 0x02, 0xa5};
    uint8_t encoded[MSP2_FRAME_MAX];
    size_t n = msp2_encode(MSP_DIR_TO_FC, 0, 0x2f30,
                           payload, sizeof(payload), encoded, sizeof(encoded));
    assert(n == 14);

    msp2_parser_t parser;
    msp2_frame_t frame;
    msp2_parser_init(&parser);
    int got = 0;
    for (size_t i = 0; i < n; ++i)
        if (msp2_parser_feed(&parser, encoded[i], &frame)) got++;
    assert(got == 1);
    assert(frame.dir == MSP_DIR_TO_FC);
    assert(frame.cmd == 0x2f30 && frame.len == sizeof(payload));
    assert(memcmp(frame.data, payload, sizeof(payload)) == 0);

    encoded[n - 1] ^= 0x01;
    msp2_parser_init(&parser);
    got = 0;
    for (size_t i = 0; i < n; ++i)
        if (msp2_parser_feed(&parser, encoded[i], &frame)) got++;
    assert(got == 0);
    puts("MSPv2 codec and CRC PASS");
    return 0;
}
