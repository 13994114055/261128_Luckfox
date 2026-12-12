/* One-shot standard read-only identity queries. No CLI or control output. */
#include "miromsp/msp_client.h"
#include <stdio.h>
#include <sys/stat.h>

int main(void)
{
    struct stat st;
    if (stat("/dev/ttyS4", &st) || !S_ISCHR(st.st_mode)) return 1;
    msp_client_t client;
    if (msp_client_open(&client, "/dev/ttyS4", 115200)) return 1;
    client.timeout_ms = 200;
    client.retries = 0;
    const unsigned char commands[] = {1, 2, 3, 4, 5, 101};
    int failed = 0;
    for (unsigned i = 0; i < sizeof(commands); ++i) {
        msp_frame_t frame;
        int rc = msp_client_request(&client, commands[i], NULL, 0, &frame);
        printf("cmd=%u rc=%d", commands[i], rc);
        if (!rc) {
            printf(" dir=%c len=%u hex=", frame.dir, frame.len);
            for (unsigned j = 0; j < frame.len; ++j) printf("%02x", frame.data[j]);
            printf(" ascii=");
            for (unsigned j = 0; j < frame.len; ++j)
                putchar(frame.data[j] >= 32 && frame.data[j] <= 126 ? frame.data[j] : '.');
            if (frame.dir != MSP_DIR_FROM_FC) failed = 1;
        } else failed = 1;
        putchar('\n');
    }
    printf("checksum_errors=%u timeouts=%u\n", client.stats.bad_frame, client.stats.timeout);
    msp_client_close(&client);
    return failed;
}
