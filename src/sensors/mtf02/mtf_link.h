#ifndef LUCKFOX_MTF_LINK_H
#define LUCKFOX_MTF_LINK_H
#include "mtf02.h"
#include <pthread.h>
typedef struct {
    pthread_t thread;
    pthread_mutex_t mutex;
    pthread_cond_t condition;
    Mtf02 sensor;
    char device[128];
    float flow_scale;
    uint64_t reopen_requested_seq;
    uint64_t reopen_completed_seq;
    int reopen_result;
    int stop, started;
} MtfLink;
int mtf_link_start(MtfLink *link, const char *device, float scale);
void mtf_link_read(MtfLink *link, Mtf02 *copy);
void mtf_link_stop(MtfLink *link);
/* Reopen the serial device in the reader thread; this does not power-cycle
 * or reset the MTF-02P module. */
int mtf_link_reopen_serial(MtfLink *link);
#endif
