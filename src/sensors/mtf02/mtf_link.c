#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "mtf_link.h"
#include <errno.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>

static uint64_t monotonic_us_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    return (uint64_t)ts.tv_sec*1000000ULL+(uint64_t)ts.tv_nsec/1000ULL;
}

static void *reader(void *arg)
{
    MtfLink *link=arg;
    for (;;) {
        pthread_mutex_lock(&link->mutex);
        if (link->stop) {
            pthread_mutex_unlock(&link->mutex);
            break;
        }

        if (link->reopen_completed_seq < link->reopen_requested_seq) {
            const uint64_t sequence = link->reopen_requested_seq;
            mtf02_close(&link->sensor);
            int rc = mtf02_open(&link->sensor, link->device);
            if (rc == 0) link->sensor.flow_scale = link->flow_scale;
            link->reopen_result = rc == 0 ? 0 : -1;
            link->reopen_completed_seq = sequence;
            pthread_cond_broadcast(&link->condition);
            pthread_mutex_unlock(&link->mutex);
            continue;
        }

        int fd=link->sensor.fd;
        if (fd>=0 && mtf02_poll_us(&link->sensor,monotonic_us_now())<0) {
            mtf02_close(&link->sensor);
            fd=-1;
        }
        pthread_mutex_unlock(&link->mutex);
        if (fd<0 || fd>=FD_SETSIZE) {
            usleep(2000);
            continue;
        }
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd,&readfds);
        struct timeval timeout={.tv_sec=0,.tv_usec=5000};
        if (select(fd+1,&readfds,NULL,NULL,&timeout)<0 && errno!=EINTR) {
            pthread_mutex_lock(&link->mutex);
            /* The reader thread owns descriptor changes. Check the captured
             * descriptor before invalidating it after a select error. */
            if (link->sensor.fd == fd) {
                ++link->sensor.io_errors;
                mtf02_close(&link->sensor);
            }
            pthread_mutex_unlock(&link->mutex);
        }
    }
    return NULL;
}
int mtf_link_start(MtfLink *link,const char *device,float scale)
{
    if (!link || !device) return -1;
    memset(link,0,sizeof(*link));
    if (strlen(device) >= sizeof(link->device)) return -1;
    strcpy(link->device, device);
    link->flow_scale = scale;
    if (mtf02_open(&link->sensor,device)) return -1;
    link->sensor.flow_scale=scale;
    if (pthread_mutex_init(&link->mutex,NULL)) {mtf02_close(&link->sensor);return -1;}
    if (pthread_cond_init(&link->condition,NULL)) {
        pthread_mutex_destroy(&link->mutex);
        mtf02_close(&link->sensor);
        return -1;
    }
    if (pthread_create(&link->thread,NULL,reader,link)) {
        pthread_cond_destroy(&link->condition);
        pthread_mutex_destroy(&link->mutex);
        mtf02_close(&link->sensor);
        return -1;
    }
    link->started=1;
    return 0;
}
int mtf_link_reopen_serial(MtfLink *link)
{
    if (!link || !link->started || link->device[0] == '\0') return -1;
    pthread_mutex_lock(&link->mutex);
    if (link->stop) {
        pthread_mutex_unlock(&link->mutex);
        return -1;
    }
    const uint64_t sequence = ++link->reopen_requested_seq;
    pthread_cond_broadcast(&link->condition);
    while (!link->stop && link->reopen_completed_seq < sequence)
        pthread_cond_wait(&link->condition, &link->mutex);
    int rc = link->stop ? -1 : link->reopen_result;
    pthread_mutex_unlock(&link->mutex);
    return rc;
}
void mtf_link_read(MtfLink *link,Mtf02 *copy)
{
    pthread_mutex_lock(&link->mutex);
    *copy=link->sensor;
    pthread_mutex_unlock(&link->mutex);
}
void mtf_link_stop(MtfLink *link)
{
    if (!link->started) return;
    pthread_mutex_lock(&link->mutex);
    link->stop=1;
    pthread_cond_broadcast(&link->condition);
    pthread_mutex_unlock(&link->mutex);
    pthread_join(link->thread,NULL);
    mtf02_close(&link->sensor);
    pthread_cond_destroy(&link->condition);
    pthread_mutex_destroy(&link->mutex);
    link->started=0;
}
