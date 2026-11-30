#include "miromsp/msp_tele.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    msp_frame_t frame;
    int16_t accel[3] = {0};
    memset(&frame, 0, sizeof(frame));
    frame.cmd = MSP_RAW_IMU;
    frame.len = 6;
    frame.data[0] = 0x34; frame.data[1] = 0x12;
    frame.data[2] = 0xff; frame.data[3] = 0xff;
    frame.data[4] = 0x00; frame.data[5] = 0x80;
    assert(msp_tele_parse_raw_imu(&frame, accel) == 0);
    assert(accel[0] == 0x1234 && accel[1] == -1 && accel[2] == (int16_t)0x8000);

    frame.len = 5;
    assert(msp_tele_parse_raw_imu(&frame, accel) != 0);
    puts("MSP RAW_IMU signed little-endian parsing PASS");
    return 0;
}
