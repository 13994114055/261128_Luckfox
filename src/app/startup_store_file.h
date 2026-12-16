#ifndef LUCKFOX_STARTUP_STORE_FILE_H
#define LUCKFOX_STARTUP_STORE_FILE_H
#include "mission_startup.h"
#define STARTUP_RECORD_BYTES 220u
typedef struct { void *implementation; StartupStore io; } StartupFileStore;
typedef struct { int fd; } StartupProcessLock;
/* Fixed little-endian wire format with CRC; no native struct padding on disk. */
int startup_record_encode(const StartupRecord *, unsigned char [STARTUP_RECORD_BYTES]);
int startup_record_decode(const unsigned char [STARTUP_RECORD_BYTES], StartupRecord *);
/* Linux backend: caller holds the same process-lifetime lock for all modes. */
int startup_process_lock(StartupProcessLock *, const char *);
void startup_process_unlock(StartupProcessLock *);
int startup_system_identity(StartupToken *, StartupToken *);
int startup_file_load(const char *, StartupRecord *);
int startup_file_store_open(StartupFileStore *, const char *);
int startup_file_store_close(StartupFileStore *);
/* Initial/new records need an explicit public grant; this never clears a
 * consumed record for the same round, even after a process/boot change. */
int startup_file_provision(StartupFileStore *, const char *, const StartupRecord *,
                            const StartupPermit *, uint64_t, uint64_t);
#endif
