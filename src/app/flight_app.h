#ifndef LUCKFOX_FLIGHT_APP_H
#define LUCKFOX_FLIGHT_APP_H

#include "flight_runtime.h"
#include "recovery_manager.h"
#include "safety_runtime.h"
#include "sensor_manager.h"
#include "flight_arm.h"
#include "airborne_detector.h"
#include "inverted_fall_detector.h"
#include "miromsp/msp_control_output.h"

typedef struct {
    SensorManager *sensors;
    msp_client_t *msp;
    MspControlOutputConfig output_config;
    FlightArmController arm_controller;
    FlightArmInput arm_input;
    FlightArmOutput arm_output;
    uint8_t arm_enabled;
    uint8_t safety_enabled;
    uint8_t airborne;
    uint8_t airborne_detection_enabled;
    uint8_t inverted_fall_enabled;
    uint8_t inverted_fall_disarm_latched;
    InvertedFallConfig inverted_fall_config;
    InvertedFallDetector inverted_fall_detector;
    InvertedFallOutput inverted_fall_output;
    AirborneConfig airborne_config;
    AirborneDetector airborne_detector;
    AirborneOutput airborne_output;
    FlightRuntime runtime;
    SafetyRuntime safety;
    void *flow_serial_reopen_context;
    int (*reopen_flow_serial)(void *context);
} FlightApp;

/* Bind already-initialized hardware owners, a task, and explicit RC mapping.
 * This function does not open devices or change FC configuration. */
int flight_app_init(FlightApp *app,
                    SensorManager *sensors,
                    msp_client_t *msp,
                    const MissionTask *task,
                    const MspControlOutputConfig *output_config);

int flight_app_step(FlightApp *app,
                    uint64_t now_us,
                    MissionStepOutput *output);

/* Bind the platform operation used to service a safety-layer UART-reopen
 * request. This reopens the host serial device; it does not reset the sensor. */
void flight_app_set_flow_serial_reopen(FlightApp *app,
                                 int (*reopen_flow_serial)(void *context),
                                 void *context);

/* Convenience binding for the SensorManager already owned by FlightApp. */
void flight_app_bind_sensor_flow_serial_reopen(FlightApp *app);

/* Enable autonomous ARM/DISARM arbitration. This requires MSP output with
 * throttle and AUX3 enabled; it does not open devices or change FC config. */
int flight_app_enable_arm(FlightApp *app,
                          const FlightArmConfig *config);

/* Supply the current health/safety inputs used by the ARM state machine. */
void flight_app_set_arm_input(FlightApp *app,
                              const FlightArmInput *input);

/* Execute only the provider-side action requested by RecoveryManager. */
int flight_app_apply_recovery(FlightApp *app,
                              const RecoveryOutput *recovery);

/* Enable the shared per-tick safety monitor. Policies and the initial MSP
 * link observation must be supplied by the platform/application. */
int flight_app_enable_safety(FlightApp *app,
                             const SafetyRuntimeConfig *config);
void flight_app_set_msp_health(FlightApp *app,
                               const HealthSourceInput *msp_health);
void flight_app_set_aircraft_state(FlightApp *app,
                                   uint8_t airborne,
                                   uint8_t position_hold_available);
const RecoveryOutput *flight_app_recovery_output(const FlightApp *app);

/* Enable range-based takeoff detection. The configured number of distinct
 * samples must be valid, fresh, and meet the safety runtime's range-quality
 * minimum; excessive sample gaps restart the candidate. */
int flight_app_enable_airborne_detection(FlightApp *app,
                                         const AirborneConfig *config);

/* Enable the latched inverted-flight disarm guard. ARM/AUX3 output and the
 * safety runtime must already be enabled so the guard can use fresh attitude
 * health and force the configured AUX3 disarm value. */
int flight_app_enable_inverted_fall(FlightApp *app,
                                    const InvertedFallConfig *config);

#endif
