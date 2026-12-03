#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 600
#endif
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "mtf_link.h"

#include <assert.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static const uint8_t wire_flow[] = {
    0x24,0x58,0x3c,0,2,0x1f,9,0,0x43,0,0,0,0,0,0,0,0,0x70
};

static int wait_for_flow_frames(MtfLink *link, unsigned expected)
{
    for (unsigned attempt = 0; attempt < 500; ++attempt) {
        Mtf02 snapshot;
        mtf_link_read(link, &snapshot);
        if (snapshot.flow_frames >= expected) return 1;
        usleep(1000);
    }
    return 0;
}

int main(void)
{
    int master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
    assert(master >= 0);
    assert(grantpt(master) == 0);
    assert(unlockpt(master) == 0);

    char device[128];
    const char *slave_name = ptsname(master);
    assert(slave_name != NULL);
    assert(strlen(slave_name) < sizeof(device));
    strcpy(device, slave_name);

    MtfLink link;
    assert(mtf_link_start(&link, device, 4.0f) == 0);

    for (unsigned cycle = 0; cycle < 20; ++cycle) {
        assert(mtf_link_reopen_serial(&link) == 0);

        Mtf02 snapshot;
        mtf_link_read(&link, &snapshot);
        assert(snapshot.fd >= 0);
        assert(snapshot.flow_frames == 0); /* parser/sample state was reset */

        assert(write(master, wire_flow, sizeof(wire_flow)) ==
               (ssize_t)sizeof(wire_flow));
        assert(wait_for_flow_frames(&link, 1));
    }

    mtf_link_stop(&link);
    close(master);
    puts("MTF UART descriptor reopen and receive-thread synchronization PASS");
    return 0;
}
