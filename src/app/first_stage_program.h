#ifndef LUCKFOX_FIRST_STAGE_PROGRAM_H
#define LUCKFOX_FIRST_STAGE_PROGRAM_H

#include "takeoff_hover_mission.h"

/* Assembly only: no new controller, device owner or flight tuning defaults. */
typedef struct {
    MspControlOutputConfig output;
    FlightArmConfig arm;
    SafetyRuntimeConfig safety;
    AirborneConfig airborne;
    TakeoffHoverConfig mission;
} FirstStageConfig;

/* Fresh MSP105 observation. CH6/CH7 are receiver-owned in the current audit.
 * This is not proof that FC override/receiver emergency precedence works. */
typedef struct {
    uint64_t timestamp_us;
    uint16_t takeover_rc, emergency_rc, throttle_rc;
    uint8_t valid;
} FirstStagePermission;

typedef struct {
    FlightApp app;
    PositionHoldTask hold;
    TakeoffHoverMission mission;
    SensorSnapshot idle_snapshot;
    uint8_t initialized, control_enabled, permission_seen_off, active;
} FirstStageProgram;

/* Sensors must already be started/configured on the one MSP owner thread.
 * control_enabled=0 NEVER sends RC, including DISARM. Init itself has no IO.
 * All settings explicit; current user geometry/reference is 10mm/(60,22).
 * Caller zero-initializes program and keeps sensors/client alive.
 * Single-use; never restart/re-ARM. */
int first_stage_program_init(FirstStageProgram *program, SensorManager *sensors,
    msp_client_t *client, const FirstStageConfig *config, uint8_t control_enabled);

/* While waiting: one snapshot, no task/RC. To start: control opt-in, fresh
 * CH7 low, first observe CH6 high then low, ground throttle low, fresh actual
 * disarmed feedback and stable valid IMU. First control occurs NEXT tick.
 * Thereafter exactly one original mission/app tick. Negative results do NOT
 * authorize caller exit/DISARM: keep scheduling safety until confirmed DONE
 * or explicit operator handover. CH7 request is not reimplemented as host
 * airborne DISARM; the receiver/FC owns emergency stopping. */
int first_stage_program_step(FirstStageProgram *program, uint64_t now_us,
    const FirstStagePermission *permission, MissionStepOutput *output);

#endif
