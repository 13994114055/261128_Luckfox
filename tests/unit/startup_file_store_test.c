#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "startup_store_file.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifndef _WIN32
#include <stdlib.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

/* Bounded polling exercises the actual worker rather than mocking durability. */
static int await_job(StartupFileStore *s,uint64_t job)
{
    for(unsigned i=0;i<3000;++i){int r=s->io.poll(s->io.context,job);if(r)return r;
        struct timespec t={0,1000000};nanosleep(&t,NULL);}
    return 0;
}
/* Use an isolated temporary directory; no actual startup record or device is used. */
int main(void)
{
    char directory[]="/tmp/luckfox-startup-test-XXXXXX";assert(mkdtemp(directory));
    char lock_path[256],record_path[256];
    snprintf(lock_path,sizeof(lock_path),"%s/device.lock",directory);
    snprintf(record_path,sizeof(record_path),"%s/record",directory);
    StartupProcessLock lock;assert(startup_process_lock(&lock,lock_path)==0);
    pid_t child=fork();assert(child>=0);
    if(!child){StartupProcessLock second;_exit(startup_process_lock(&second,lock_path)==-1 ? 0 : 1);}
    int status;assert(waitpid(child,&status,0)==child && WIFEXITED(status) && !WEXITSTATUS(status));
    StartupToken boot,process;assert(startup_system_identity(&boot,&process)==0);
    StartupRecord r;memset(&r,0,sizeof(r));r.format_version=1;r.round_id=7;r.config_version=1;
    r.scene_reference=9;r.scene=1;r.boot=boot;r.process=process;
    StartupPermit p;memset(&p,0,sizeof(p));p.valid=p.initialize_round=1;p.permit_id=11;
    p.mode=APP_MODE_MIDTERM;p.round_id=7;p.config_version=1;p.scene_reference=9;p.scene=1;
    p.boot=boot;p.process=process;p.issued_us=1;p.expires_us=100;
    StartupFileStore store;assert(startup_file_store_open(&store,record_path)==0);
    assert(startup_file_provision(&store,record_path,&r,&p,2,1)==0);
    assert(await_job(&store,1)==1);
    StartupRecord loaded;assert(startup_file_load(record_path,&loaded)==0 && loaded.status==STARTUP_NOT_STARTED);
    r.status=STARTUP_CONSUMED;r.permit_id=11;r.event.valid=1;r.event.round_id=7;
    r.event.start_id=55;r.event.start_us=2;r.event.source_id=3;r.event.source_session_id=4;
    r.event.config_version=1;r.event.scene_reference=9;r.event.boot=boot;
    uint64_t job=store.io.allocate_job(store.io.context);assert(job>1);
    assert(store.io.submit(store.io.context,&r,job)==0 && await_job(&store,job)==1);
    assert(startup_file_load(record_path,&loaded)==0 && loaded.event.start_id==55);
    r.status=STARTUP_NOT_STARTED;
    job=store.io.allocate_job(store.io.context);
    assert(startup_file_provision(&store,record_path,&r,&p,3,job)==0);
    assert(await_job(&store,job)==-1); /* Same-round consumed opportunity cannot be reset. */
    assert(startup_file_load(record_path,&loaded)==0 && loaded.status==STARTUP_CONSUMED);
    startup_file_store_close(&store);startup_process_unlock(&lock);
    assert(!unlink(record_path) && !unlink(lock_path) && !rmdir(directory));
    puts("Linux file store: lifetime lock, identities, durable worker and no reset PASS");return 0;
}
#else
/* No false success for an unavailable Linux filesystem/locking contract. */
int main(void) { puts("Linux startup file backend unavailable on this host");return 77; }
#endif
