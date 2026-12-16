#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "startup_config.h"
#include "flight_platform.h"
#include "startup_store_file.h"
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#ifndef _WIN32
#include <time.h>
#endif
static volatile sig_atomic_t exit_signal;

/* A signal only requests public controlled exit; it cannot close a device. */
static void request_exit(int value) { (void)value;exit_signal=1; }

#ifndef _WIN32
/* Shared clock is sampled again after capture and detection by the runtime. */
static uint64_t read_monotonic(void *context)
{
    (void)context;struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC,&t)) return 0;
    return (uint64_t)t.tv_sec*1000000ULL+(uint64_t)t.tv_nsec/1000;
}
#endif

/* Weak default is deliberately incomplete. Board/public integration replaces
 * it with real services; it never returns fake ready/landed/control facts. */
#if defined(__GNUC__)
__attribute__((weak))
#endif
int flight_platform_bind(FlightPlatform *p) { (void)p;return -1; }

/* Validate compile-time mode selection before touching shared hardware. */
static int config_valid(void)
{
    return (APP_BOOT_MODE==APP_MODE_MIDTERM || APP_BOOT_MODE==APP_MODE_OBSERVE) &&
        (APP_MIDTERM_START_POLICY==APP_START_WHEN_READY || APP_MIDTERM_START_POLICY==APP_START_EXTERNAL) &&
        (APP_MIDTERM_SCENE==1 || APP_MIDTERM_SCENE==2) &&
        (APP_MIDTERM_HANGAR_ENABLED==0 || APP_MIDTERM_HANGAR_ENABLED==1) &&
        (APP_BOOT_MODE==APP_MODE_OBSERVE || (isfinite(APP_MIDTERM_RETURN_HEIGHT_M) && APP_MIDTERM_RETURN_HEIGHT_M>0));
}

/* --check does not open devices. Normal execution obtains the process lock
 * before assembly and retains it through public shutdown and storage join. */
int main(int argc, char **argv)
{
    if (argc==2 && !strcmp(argv[1],"--check")) {
        printf("mode=%d scene=%d start_policy=%d return_height=%.3f config=%s\n",
            APP_BOOT_MODE,APP_MIDTERM_SCENE,APP_MIDTERM_START_POLICY,(double)APP_MIDTERM_RETURN_HEIGHT_M,
            config_valid()?"valid":"invalid: explicit return height required");
        puts("Board startup/public safety, association, navigation, executor and landing providers are required.");
        return config_valid()?0:2;
    }
    if (argc!=4) { fprintf(stderr,"usage: %s --run LOCK_PATH RECORD_PATH | --check\n",argv[0]);return 2; }
    if (strcmp(argv[1],"--run")) return 2;
    StartupProcessLock lock;lock.fd=-1;
    if (startup_process_lock(&lock,argv[2])) { fputs("single instance lock unavailable; no devices opened\n",stderr);return 3; }
    if (!config_valid()) { startup_process_unlock(&lock);fputs("invalid startup configuration\n",stderr);return 2; }
    FlightPlatform platform;memset(&platform,0,sizeof(platform));
    platform.startup.age_us=200000;platform.startup.cleanup_reserve_us=15000000;
    if (APP_BOOT_MODE==APP_MODE_MIDTERM &&
        midterm_assessment_config_default(&platform.assessment,APP_MIDTERM_SCENE,APP_MIDTERM_RETURN_HEIGHT_M)) {
        startup_process_unlock(&lock);return 4;
    }
    if (flight_platform_bind(&platform)) {
        startup_process_unlock(&lock);fputs("public board integration missing; no devices opened\n",stderr);return 4;
    }
    platform.startup.mode=APP_BOOT_MODE;platform.startup.policy=APP_MIDTERM_START_POLICY;
    platform.startup.scene=APP_MIDTERM_SCENE;
    if (startup_system_identity(&platform.startup.boot,&platform.startup.process)) {
        startup_process_unlock(&lock);fputs("trusted boot/process identity unavailable\n",stderr);return 4;
    }
    MidtermAssessment assessment;memset(&assessment,0,sizeof(assessment));
    if (APP_BOOT_MODE==APP_MODE_MIDTERM) {
        platform.assessment.scene=APP_MIDTERM_SCENE;
        platform.assessment.return_height_m=APP_MIDTERM_RETURN_HEIGHT_M;
        platform.assessment.hangar_enabled=APP_MIDTERM_HANGAR_ENABLED;
        if (midterm_assessment_init(&assessment,&platform.assessment,&platform.search,NULL,NULL)) {
            startup_process_unlock(&lock);return 4;
        }
    }
    StartupFileStore store;
    if (startup_file_store_open(&store,argv[3])) { startup_process_unlock(&lock);return 4; }
    StartupRecord record;memset(&record,0,sizeof(record));
    int valid=startup_file_load(argv[3],&record)==0;
    StartupSession startup;
    if (mission_startup_init(&startup,&platform.startup,&store.io,&record,valid)) {
        startup_file_store_close(&store);startup_process_unlock(&lock);return 4;
    }
    ApplicationSupervisor app;
#ifndef _WIN32
    if (!platform.runtime.read_clock) flight_runtime_set_clock(&platform.runtime,NULL,read_monotonic);
#endif
    if (application_supervisor_init(&app,&platform.runtime,&startup,&assessment,&platform.services)) {
        startup_file_store_close(&store);startup_process_unlock(&lock);fputs("incomplete public callback assembly\n",stderr);return 4;
    }
    signal(SIGINT,request_exit);signal(SIGTERM,request_exit);
#ifndef _WIN32
    for (;;) {
        struct timespec ts;
        if (clock_gettime(CLOCK_MONOTONIC,&ts)) {
            application_supervisor_clock_failed(&app);
            struct timespec retry={0,10000000};nanosleep(&retry,NULL);continue;
        }
        uint64_t now=(uint64_t)ts.tv_sec*1000000ULL+(uint64_t)ts.tv_nsec/1000;
        if (exit_signal) application_supervisor_request_exit(&app);
        MissionStepOutput out;
        if (application_supervisor_step(&app,now,&out)==1) break;
        struct timespec interval={0,10000000};nanosleep(&interval,NULL);
    }
#else
    (void)request_exit;
#endif
    if (startup.event_locked && startup.job_id && store.io.poll(store.io.context,startup.job_id)==1) {
        StartupRecord terminal=startup.record;
        terminal.status=assessment.phase==MA_COMPLETE ? STARTUP_COMPLETE : STARTUP_FAILED;
        uint64_t job=store.io.allocate_job(store.io.context);
        if (!job || store.io.submit(store.io.context,&terminal,job))
            fputs("terminal record not queued; existing consumed record retained\n",stderr);
    }
    if (startup_file_store_close(&store)) fputs("startup record persistence uncertain; public review required\n",stderr);
    startup_process_unlock(&lock);return 0;
}
