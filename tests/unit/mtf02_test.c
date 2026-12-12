#include "mtf02.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Independent wire fixtures captured from UART3, including their device CRC. */
static const uint8_t wire_flow[] = {0x24,0x58,0x3c,0,2,0x1f,9,0,0x43,0,0,0,0,0,0,0,0,0x70};
static const uint8_t wire_range[] = {0x24,0x58,0x3c,0,1,0x1f,5,0,0xff,0x14,0,0,0,0xff};
static const uint8_t wire_micolink[] = {
    0xef,0x0f,0x00,0x51,0xa2,0x14,
    0x54,0xca,0x00,0x00,0x88,0x00,0x00,0x00,
    0xff,0x64,0x01,0xff,0xf6,0xff,0x28,0x00,
    0x9c,0x01,0xff,0xff,0xc6
};

static uint8_t crc8(const uint8_t *p, unsigned n)
{
    unsigned crc=0;
    while(n--) {
        crc ^= *p++;
        for (int bit=0;bit<8;bit++) crc=(crc<<1)^((crc&128)?0xd5:0);
        crc &= 255;
    }
    return (uint8_t)crc;
}
static void put32(uint8_t *p,int32_t x)
{
    for(unsigned i=0;i<4;i++)p[i]=(uint32_t)x>>(i*8);
}
static void set_micolink_distance(uint8_t frame[sizeof(wire_micolink)],
                                  uint32_t distance_mm)
{
    for (unsigned i = 0; i < 4; ++i)
        frame[10 + i] = (uint8_t)(distance_mm >> (8 * i));
    uint8_t sum = 0;
    for (unsigned i = 0; i + 1 < sizeof(wire_micolink); ++i)
        sum = (uint8_t)(sum + frame[i]);
    frame[sizeof(wire_micolink) - 1] = sum;
}
static int feed(Mtf02 *s,const uint8_t *p,unsigned n,uint64_t now)
{
    int result=0;
    while(n--)result+=mtf02_feed(s,*p++,now);
    return result;
}
int main(void)
{
    Mtf02 s={.fd=-1,.flow_scale=10.5f}; Mtf02Sample out={0};
    assert(feed(&s,wire_flow,sizeof(wire_flow),1000)==1);
    assert(mtf02_read(&s,1000,100,&out)<0); /* no range and no interval */
    assert(feed(&s,wire_range,sizeof(wire_range),1000)==1);
    assert(mtf02_read(&s,1000,100,&out)<0);
    assert(feed(&s,wire_flow,sizeof(wire_flow),1020)==1);
    assert(!mtf02_read(&s,1020,100,&out));
    assert(out.distance_mm==20 && out.range_quality==255 && out.flow_quality==67);
    assert(out.tof_status==0 && out.flow_status==0);
    assert(out.flow_delta_ms==20 && out.received_ms==1020 && out.range_received_ms==1000);
    assert(out.received_us==1020000 && out.range_received_us==1000000);
    assert(out.flow_rate_x_rad_s==0);
    assert(mtf02_read(&s,1101,100,&out)<0); /* range expired before flow */

    uint8_t f[sizeof(wire_flow)]; memcpy(f,wire_flow,sizeof(f));
    put32(f+9,-70000);put32(f+13,100000);f[17]=crc8(f+3,14);
    assert(feed(&s,f,sizeof(f),1040)==1);
    assert(!mtf02_read(&s,1040,100,&out));
    assert(out.flow_x==-70000 && out.flow_y==100000); /* preserve signed 32 bits */
    put32(f+9,21);put32(f+13,-42);f[17]=crc8(f+3,14);
    assert(feed(&s,f,sizeof(f),1060)==1);
    assert(!mtf02_read(&s,1060,100,&out));
    assert(fabsf(out.flow_rate_x_rad_s-1.745329252f)<1e-5f);
    assert(fabsf(out.flow_rate_y_rad_s+3.490658504f)<1e-5f);
    f[17]^=1;unsigned frames=s.frames;
    assert(feed(&s,f,sizeof(f),1080)==0 && s.checksum_errors==1 && s.frames==frames);
    assert(s.last_flow_received_ms==1060);
    assert(feed(&s,wire_range,sizeof(wire_range),1180)==1);
    assert(mtf02_read(&s,1180,100,&out)<0); /* fresh range cannot refresh old flow */
    assert(feed(&s,wire_flow,sizeof(wire_flow),1200)==1);
    assert(mtf02_read(&s,1200,100,&out)<0); /* gap requires next regular sample */
    assert(feed(&s,wire_flow,sizeof(wire_flow),1220)==1);
    assert(!mtf02_read(&s,1220,100,&out));
    assert(feed(&s,wire_flow,sizeof(wire_flow),1220)==1);
    assert(mtf02_read(&s,1220,100,&out)<0); /* batched timestamps must not divide by zero */

    uint8_t r[sizeof(wire_range)];memcpy(r,wire_range,sizeof(r));
    put32(r+9,-1);r[13]=crc8(r+3,10);
    assert(feed(&s,r,sizeof(r),1240)==1);
    assert(s.sample.distance_mm==-1);
    /* partial frame times out, oversized payload and wrong direction recover */
    feed(&s,wire_flow,7,1260);
    assert(feed(&s,wire_flow,sizeof(wire_flow),1400)==1);
    memcpy(f,wire_flow,sizeof(f));f[6]=255;
    feed(&s,f,8,1420);
    assert(feed(&s,wire_range,sizeof(wire_range),1420)==1);
    memcpy(f,wire_flow,sizeof(f));f[2]='>';
    assert(feed(&s,f,sizeof(f),1440)==0);
    assert(feed(&s,wire_flow,sizeof(wire_flow),1440)==1);
    assert(!mtf02_read(&s,1440,100,&out));
    assert(s.malformed_frames>=3);
    s.flow_scale=0;
    assert(mtf02_read(&s,1440,100,&out)<0);
    Mtf02 m={.fd=-1};
    assert(feed(&m,wire_micolink,sizeof(wire_micolink),2000)==1);
    assert(m.micolink_frames==1 && m.sample.distance_mm==136);
    assert(m.sample.range_quality==255 && m.sample.flow_x==-10 && m.sample.flow_y==40);
    assert(m.sample.tof_status==1 && m.sample.flow_status==1);
    assert(feed(&m,wire_micolink,sizeof(wire_micolink),2020)==1);
    assert(!mtf02_read(&m,2020,100,&out));
    assert(out.micolink && out.tof_status==1 && out.flow_status==1 &&
           fabsf(out.flow_rate_x_rad_s + 0.1f) < 1e-6f &&
           fabsf(out.flow_rate_y_rad_s - 0.4f) < 1e-6f);
    m.flow_scale=10.5f;
    assert(feed(&m,wire_range,sizeof(wire_range),2040)==1);
    assert(feed(&m,wire_flow,sizeof(wire_flow),2060)==1);
    assert(!mtf02_read(&m,2060,100,&out));
    assert(!out.micolink && out.tof_status==0 && out.flow_status==0);

    uint8_t boundary_frame[sizeof(wire_micolink)];
    memcpy(boundary_frame,wire_micolink,sizeof(boundary_frame));
    set_micolink_distance(boundary_frame,9);
    Mtf02 below_min={.fd=-1};
    assert(feed(&below_min,boundary_frame,sizeof(boundary_frame),3000)==1);
    assert(feed(&below_min,boundary_frame,sizeof(boundary_frame),3020)==1);
    assert(mtf02_read(&below_min,3020,100,&out)<0);

    set_micolink_distance(boundary_frame,MTF02_MICOLINK_MIN_DISTANCE_MM);
    Mtf02 at_min={.fd=-1};
    assert(feed(&at_min,boundary_frame,sizeof(boundary_frame),3000)==1);
    assert(feed(&at_min,boundary_frame,sizeof(boundary_frame),3020)==1);
    assert(mtf02_read(&at_min,3020,100,&out)==0);
    assert(out.distance_mm==MTF02_MICOLINK_MIN_DISTANCE_MM && out.valid);
    puts("MTF02 MSPv2: captured frames, CRC, signed fields, split freshness, intervals, scaling and recovery PASS");
    return 0;
}
