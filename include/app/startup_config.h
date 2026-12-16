#ifndef LUCKFOX_STARTUP_CONFIG_H
#define LUCKFOX_STARTUP_CONFIG_H
#include "startup_state.h"
#ifndef APP_BOOT_MODE
#define APP_BOOT_MODE APP_MODE_MIDTERM
#endif
#ifndef APP_MIDTERM_START_POLICY
#define APP_MIDTERM_START_POLICY APP_START_WHEN_READY
#endif
#ifndef APP_MIDTERM_SCENE
#define APP_MIDTERM_SCENE 1
#endif
#ifndef APP_MIDTERM_HANGAR_ENABLED
#define APP_MIDTERM_HANGAR_ENABLED 0
#endif
/* Deployment must explicitly supply this height. Zero fails configuration. */
#ifndef APP_MIDTERM_RETURN_HEIGHT_M
#define APP_MIDTERM_RETURN_HEIGHT_M 0.0f
#endif
#endif
