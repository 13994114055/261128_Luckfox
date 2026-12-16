#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "startup_store_file.h"
#include <stdint.h>
#include <string.h>

/* CRC detects incomplete/corrupt records; it is not an authentication claim. */
static uint32_t checksum(const unsigned char *b)
{
    uint32_t c=~0u;
    for (unsigned i=0;i<STARTUP_RECORD_BYTES;++i) {
        if (i>=8 && i<12) continue;
        c^=b[i]; for (unsigned k=0;k<8;++k) c=(c>>1)^((0u-(c&1u))&0xedb88320u);
    }
    return ~c;
}
/* Explicit words remain stable across the host and the 32-bit board ABI. */
int startup_record_encode(const StartupRecord *r, unsigned char b[STARTUP_RECORD_BYTES])
{
    if (!b || !startup_record_valid(r)) return -1;
    const StartupEvent *e=&r->event;
    uint64_t w[26]={r->format_version,r->status,r->round_id,r->config_version,r->scene_reference,
        r->permit_id,r->scene,r->boot.hi,r->boot.lo,r->process.hi,r->process.lo,
        e->valid,e->airborne_known,e->airborne,e->round_id,e->source_id,e->source_session_id,
        e->start_id,e->start_us,e->config_version,e->scene_reference,e->boot.hi,e->boot.lo,
        r->epoch.flight,r->epoch.mission,r->epoch.target};
    memset(b,0,STARTUP_RECORD_BYTES); memcpy(b,"LXSR",4); b[4]=1;
    for (unsigned i=0;i<26;++i) for (unsigned k=0;k<8;++k) b[12+i*8+k]=(unsigned char)(w[i]>>(k*8));
    uint32_t c=checksum(b); for (unsigned k=0;k<4;++k) b[8+k]=(unsigned char)(c>>(k*8));
    return 0;
}
/* Invalid lengths are checked by the file reader before this fixed-size decode. */
int startup_record_decode(const unsigned char b[STARTUP_RECORD_BYTES], StartupRecord *r)
{
    if (!b || !r || memcmp(b,"LXSR",4) || b[4]!=1 || b[5] || b[6] || b[7]) return -1;
    uint32_t c=0; for (unsigned k=0;k<4;++k) c|=(uint32_t)b[8+k]<<(8*k);
    if (c!=checksum(b)) return -1;
    uint64_t w[26]={0};
    for (unsigned i=0;i<26;++i) for (unsigned k=0;k<8;++k) w[i]|=(uint64_t)b[12+i*8+k]<<(8*k);
    if (w[0]!=1 || w[1]>STARTUP_FAILED || w[6]>2 || w[11]>1 || w[12]>1 || w[13]>1) return -1;
    memset(r,0,sizeof(*r)); r->format_version=1; r->status=(StartupRecordStatus)w[1];
    r->round_id=w[2]; r->config_version=w[3]; r->scene_reference=w[4]; r->permit_id=w[5]; r->scene=(unsigned)w[6];
    r->boot.hi=w[7];r->boot.lo=w[8];r->process.hi=w[9];r->process.lo=w[10];
    StartupEvent *e=&r->event; e->valid=(uint8_t)w[11];e->airborne_known=(uint8_t)w[12];e->airborne=(uint8_t)w[13];
    e->round_id=w[14];e->source_id=w[15];e->source_session_id=w[16];e->start_id=w[17];e->start_us=w[18];
    e->config_version=w[19];e->scene_reference=w[20];e->boot.hi=w[21];e->boot.lo=w[22];
    r->epoch.flight=w[23];r->epoch.mission=w[24];r->epoch.target=w[25];
    return startup_record_valid(r) ? 0 : -1;
}

#ifndef _WIN32
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
typedef struct {
    pthread_t worker;
    pthread_mutex_t mutex;
    pthread_cond_t condition;
    char *path;
    StartupRecord record;
    uint64_t job, next_ticket;
    int pending, result, stop;
} FileWorker;

/* The lock inode is never unlinked or replaced during the process lifetime. */
int startup_process_lock(StartupProcessLock *l, const char *path)
{
    if (!l || !path) return -1;
    l->fd=open(path,O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
    if (l->fd<0) return -1;
    if (flock(l->fd,LOCK_EX|LOCK_NB)) { close(l->fd); l->fd=-1; return -1; }
    return 0;
}
/* Called last, after output/threads/devices and the storage worker stop. */
void startup_process_unlock(StartupProcessLock *l)
{ if (l && l->fd>=0) { close(l->fd); l->fd=-1; } }

/* Parse the Linux UUID without narrowing it to PID, wall time or a hash. */
static int read_uuid(const char *path, StartupToken *t)
{
    FILE *f=fopen(path,"r"); if (!f) return -1;
    char b[64]; int ok=fgets(b,sizeof(b),f)!=NULL; fclose(f);
    if (!ok) return -1;
    unsigned n=0; t->hi=t->lo=0;
    for (unsigned i=0;b[i];++i) {
        if (b[i]=='-' || b[i]=='\n') continue;
        unsigned v;
        if (b[i]>='0' && b[i]<='9') v=(unsigned)(b[i]-'0');
        else if (b[i]>='a' && b[i]<='f') v=(unsigned)(b[i]-'a'+10);
        else return -1;
        if (n>=32) return -1;
        if (n<16) t->hi=(t->hi<<4)|v; else t->lo=(t->lo<<4)|v;
        ++n;
    }
    return n==32 && (t->hi || t->lo) ? 0 : -1;
}
/* A new process UUID is independent of the OS boot identity. */
int startup_system_identity(StartupToken *boot, StartupToken *process)
{ return !boot || !process || read_uuid("/proc/sys/kernel/random/boot_id",boot) || read_uuid("/proc/sys/kernel/random/uuid",process) ? -1 : 0; }

/* Read once during initialization; unknown/truncated/trailing bytes fail closed. */
int startup_file_load(const char *path, StartupRecord *r)
{
    unsigned char b[STARTUP_RECORD_BYTES];
    int fd=open(path,O_RDONLY|O_CLOEXEC|O_NOFOLLOW); if (fd<0) return -1;
    size_t n=0; while (n<sizeof(b)) { ssize_t k=read(fd,b+n,sizeof(b)-n); if (k<0 && errno==EINTR) continue; if (k<=0) break; n+=(size_t)k; }
    unsigned char extra; ssize_t tail=read(fd,&extra,1); int closed=close(fd);
    return n==sizeof(b) && tail==0 && !closed ? startup_record_decode(b,r) : -1;
}

/* Commit in the same directory: file sync, atomic rename, directory sync. Any
 * uncertain failure remains latched by the session and is not retried as new. */
static int commit_file(const char *path, const StartupRecord *r)
{
    unsigned char b[STARTUP_RECORD_BYTES]; if (startup_record_encode(r,b)) return -1;
    struct stat st; int exists=lstat(path,&st)==0;
    if (!exists && errno!=ENOENT) return -1;
    StartupRecord old; int loaded=exists && startup_file_load(path,&old)==0;
    if (exists && !loaded) return -1;
    if (r->status==STARTUP_NOT_STARTED) {
        if (loaded && old.round_id==r->round_id && old.status!=STARTUP_NOT_STARTED) return -1;
    } else {
        if (!loaded || old.round_id!=r->round_id || old.config_version!=r->config_version ||
            old.scene_reference!=r->scene_reference || old.scene!=r->scene || old.status>STARTUP_CONSUMED) return -1;
        if (old.status==STARTUP_CONSUMED && (old.event.start_id!=r->event.start_id ||
            old.event.source_id!=r->event.source_id || old.event.source_session_id!=r->event.source_session_id ||
            old.event.start_us!=r->event.start_us || !startup_token_equal(old.event.boot,r->event.boot))) return -1;
    }
    size_t len=strlen(path); char *tmp=malloc(len+16), *directory=strdup(path);
    if (!tmp || !directory) { free(tmp);free(directory);return -1; }
    snprintf(tmp,len+16,"%s.tmp.XXXXXX",path);
    char *slash=strrchr(directory,'/'); if (slash) { if (slash==directory) slash[1]=0; else *slash=0; } else strcpy(directory,".");
    int dir=open(directory,O_RDONLY|O_DIRECTORY|O_CLOEXEC); int fd=mkstemp(tmp); int result=-1;
    if (dir>=0 && fd>=0) {
        size_t n=0; while (n<sizeof(b)) { ssize_t k=write(fd,b+n,sizeof(b)-n); if (k<0 && errno==EINTR) continue; if (k<=0) break; n+=(size_t)k; }
        int synced=n==sizeof(b) && fsync(fd)==0;
        int closed=close(fd); fd=-1;
        if (synced && !closed && !rename(tmp,path) && !fsync(dir)) result=0;
    }
    if (fd>=0) close(fd);
    if (dir>=0) close(dir);
    if (result) unlink(tmp);
    free(tmp);free(directory);return result;
}

/* Only the worker performs blocking storage I/O. The control loop polls state. */
static void *worker_main(void *context)
{
    FileWorker *w=context; pthread_mutex_lock(&w->mutex);
    for (;;) {
        while (!w->pending && !w->stop) pthread_cond_wait(&w->condition,&w->mutex);
        if (!w->pending && w->stop) break;
        StartupRecord r=w->record; pthread_mutex_unlock(&w->mutex);
        int result=commit_file(w->path,&r);
        pthread_mutex_lock(&w->mutex); w->result=result ? -1 : 1; w->pending=0;
    }
    pthread_mutex_unlock(&w->mutex);return NULL;
}
/* At most one active job; old completions cannot acknowledge a different job. */
static int submit(void *context, const StartupRecord *r, uint64_t job)
{
    FileWorker *w=context; if (!startup_record_valid(r) || !job) return -1;
    pthread_mutex_lock(&w->mutex);
    if (w->pending || w->stop || job<=w->job) { pthread_mutex_unlock(&w->mutex);return -1; }
    w->record=*r;w->job=job;w->result=0;w->pending=1;
    if (job>w->next_ticket) w->next_ticket=job;
    pthread_cond_signal(&w->condition);pthread_mutex_unlock(&w->mutex);return 0;
}
/* Polling performs no fsync, rename or wait for disk completion. */
static int poll_job(void *context, uint64_t job)
{
    FileWorker *w=context;pthread_mutex_lock(&w->mutex);
    int r=w->job==job ? w->result : -1;
    pthread_mutex_unlock(&w->mutex);return r;
}
/* Provisioning and assessment share monotonically increasing worker tickets. */
static uint64_t allocate_job(void *context)
{
    FileWorker *w=context;pthread_mutex_lock(&w->mutex);
    uint64_t ticket=w->next_ticket==UINT64_MAX ? 0 : ++w->next_ticket;
    pthread_mutex_unlock(&w->mutex);return ticket;
}
/* The caller must obtain the global device lock before creating a worker. */
int startup_file_store_open(StartupFileStore *s, const char *path)
{
    if (!s || !path || !*path) return -1;
    memset(s,0,sizeof(*s)); FileWorker *w=calloc(1,sizeof(*w)); if (!w) return -1;
    w->path=strdup(path); if (!w->path) { free(w);return -1; }
    if (pthread_mutex_init(&w->mutex,NULL)) { free(w->path);free(w);return -1; }
    if (pthread_cond_init(&w->condition,NULL)) { pthread_mutex_destroy(&w->mutex);free(w->path);free(w);return -1; }
    if (pthread_create(&w->worker,NULL,worker_main,w)) { pthread_cond_destroy(&w->condition);pthread_mutex_destroy(&w->mutex);free(w->path);free(w);return -1; }
    s->implementation=w;s->io.context=w;s->io.submit=submit;s->io.poll=poll_job;s->io.allocate_job=allocate_job;return 0;
}
/* Drain pending writes only after public exit permission; hold the global lock
 * until this worker has joined, even if a storage operation is slow. */
int startup_file_store_close(StartupFileStore *s)
{
    if (!s || !s->implementation) return -1;
    FileWorker *w=s->implementation;pthread_mutex_lock(&w->mutex);w->stop=1;
    pthread_cond_signal(&w->condition);pthread_mutex_unlock(&w->mutex);
    pthread_join(w->worker,NULL);pthread_cond_destroy(&w->condition);pthread_mutex_destroy(&w->mutex);
    int result=w->job && w->result<0 ? -1 : 0;
    free(w->path);free(w);memset(s,0,sizeof(*s));return result;
}
#else
/* Windows can test the portable protocol/codec with mocks, but this Linux
 * durability/identity contract is never replaced with an always-success stub. */
int startup_process_lock(StartupProcessLock *l,const char *p) { (void)p; if(l)l->fd=-1;return -1; }
void startup_process_unlock(StartupProcessLock *l) { (void)l; }
int startup_system_identity(StartupToken *b,StartupToken *p) { (void)b;(void)p;return -1; }
int startup_file_load(const char *p,StartupRecord *r) { (void)p;(void)r;return -1; }
int startup_file_store_open(StartupFileStore *s,const char *p) { (void)s;(void)p;return -1; }
int startup_file_store_close(StartupFileStore *s) { (void)s;return -1; }
#endif

/* Creation/replacement requires explicit instance-bound public initialization
 * permission and cannot erase a consumed opportunity for the same round. */
int startup_file_provision(StartupFileStore *s, const char *path, const StartupRecord *r,
                            const StartupPermit *p, uint64_t now, uint64_t job)
{
    if (!s || !s->io.submit || !r || !p || !p->valid || !p->permit_id ||
        p->mode!=APP_MODE_MIDTERM || !p->initialize_round ||
        !startup_record_valid(r) || r->status!=STARTUP_NOT_STARTED || p->round_id!=r->round_id ||
        p->scene!=r->scene || p->config_version!=r->config_version || p->scene_reference!=r->scene_reference ||
        !startup_token_equal(p->boot,r->boot) || !startup_token_equal(p->process,r->process) ||
        !p->issued_us || p->issued_us>now || now>=p->expires_us) return -1;
    /* Existing-record checks execute in the worker, never in the control loop. */
    (void)path;
    return s->io.submit(s->io.context,r,job);
}
