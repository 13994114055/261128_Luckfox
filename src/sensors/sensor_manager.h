#ifndef LUCKFOX_SENSOR_MANAGER_H
#define LUCKFOX_SENSOR_MANAGER_H

#include "flight_interfaces.h"
#include "mtf_link.h"
#include "miromsp/msp_client.h"
#include "miromsp/msp_snapshot.h"
#include "health_observation.h"

/* Current airframe's explicit optional Micolink calibration profile.
 * Blind-zone output sticks at raw 20mm; user chose raw >=22mm (inclusive).
 * Not enabled by start(): UI/protocol offset still needs hardware matching. */
#define SENSOR_MICOLINK_RANGE_OFFSET_MM 60
#define SENSOR_MICOLINK_MIN_RAW_RANGE_MM 22

/* Fill one frame descriptor. On success the callback sets frame->valid and
 * keeps frame->data readable until the next callback or snapshot consumer has
 * finished. The callback owns the camera SDK/device; the manager only copies
 * the descriptor. */
typedef int (*sensor_camera_read_fn)(void *context, CameraFrame *frame);

typedef enum {
    SENSOR_MSP_STANDARD_ATTITUDE = 0,
    SENSOR_MSP_COMPANION_SNAPSHOT = 1,
} SensorMspMode;

typedef struct {
    /* Host call-entry before msp_client_request (includes flush/write/wait).
     * Not wire TX time or a physical IMU sample-time bound. Zero on failure. */
    uint64_t request_start_us;
    uint64_t received_us;
    float gyro_rad_s[3];
    uint8_t valid;
} SensorGyroDiagnostic;

typedef struct {
    uint8_t enabled;
    float deg_s_per_count;
    /* Controller body XYZ from signed FC axes: {+1,+2,+3} is identity.
     * Must be a right-handed signed permutation, not arbitrary mixing. */
    int8_t body_axis[3];
    uint64_t max_request_us;
    uint64_t max_gap_us;
} SensorControlGyroConfig;

typedef struct {
    MtfLink mtf_link;
    msp_client_t *msp;
    SensorMspMode msp_mode;
    float diagnostic_gyro_deg_s_per_count;
    SensorGyroDiagnostic gyro_diagnostic;
    SensorControlGyroConfig control_gyro;
    uint8_t control_gyro_locked;
    msp_snapshot_client_t snapshot_client;
    FlightState flight_state;
    uint8_t arm_feedback_enabled;
    uint8_t accel_enabled;
    int32_t micolink_range_offset_mm, micolink_min_raw_range_mm;
    uint8_t range_calibration_locked;
    sensor_camera_read_fn camera_read;
    void *camera_context;
    int started;
} SensorManager;

/* The manager owns the MTF-02P reader thread. The MSP client remains owned by
 * the application because its transport layer is intentionally single-threaded. */
int sensor_manager_start(SensorManager *manager, const char *mtf_device,
                         float flow_scale, msp_client_t *msp);
/* Default is standard ATTITUDE only (108). Companion mode sends private
 * 0x2F30 and must only be selected for a verified compatible flight controller. */
int sensor_manager_set_msp_mode(SensorManager *manager, SensorMspMode mode);
/* Explicit opt-in standard BOXIDS/STATUS polls, after the usual flight polls.
 * Default remains 108-only. Mode changes disable this. Single MSP owner only.
 * Does not ARM, write RC, or change flight-controller configuration. */
int sensor_manager_enable_arm_feedback(SensorManager *manager, uint8_t enabled);
/* Explicit optional standard RAW_IMU (102) acceleration polling after 108.
 * Default off; mode changes disable it. Shares ONE request with optional gyro
 * diagnostics; this switch itself never enables control gyro. Raw signed
 * LSB only: accel_valid means decoded reception, not verified 1g calibration,
 * physical sample freshness or permission to enable the landing heuristic.
 * Receive timestamp is CLOCK_MONOTONIC after the blocking read; failure or
 * disable clears validity/stamp. Configure between snapshots on the MSP owner
 * thread. Only supported in STANDARD_ATTITUDE mode. */
int sensor_manager_enable_accel(SensorManager *manager, uint8_t enabled);
/* Separate opt-in for CONTROL gyro in standard mode. No hardware defaults.
 * Configure a verified scale/axis mapping and explicit request/gap budgets
 * AFTER start, BEFORE the first snapshot; that snapshot freezes enabling and
 * changes for the lifecycle. Disabling is always allowed and clears history.
 * max_request_us and max_gap_us must be positive and <=150ms. Request timeout,
 * decoding failure, nonfinite/over-envelope rate or clock failure invalidates
 * current gyro and clears history. A gap >max_gap_us restarts with ONE sample;
 * no history-free instantaneous fallback or interpolation across that gap.
 * Shares a standard102 request with accel/diagnostics; neither enables this.
 * gyro_timestamp_us/history use honest HOST RECEPTION times, not hardware
 * sampling times. No midpoint/FC timestamp/delay is invented. This completes
 * software ingress only: firmware scale/axes, physical gyro/flow alignment and
 * the core's inherited37ms flow delay still require validation before flight.
 * Configure on the single MSP owner's thread between snapshots. */
int sensor_manager_configure_control_gyro(SensorManager *manager,
                                          const SensorControlGyroConfig *config);
/* Optional Micolink-only distance = raw + offset; minimum is INCLUSIVE.
 * Reject raw below minimum BEFORE offset, even with fresh/high-quality data;
 * acceleration never promotes a blind-zone reading to valid range.
 * Never promote invalid/old/poor-quality observations. Default (0,0)
 * preserves legacy distances. Configure AFTER start, BEFORE first snapshot;
 * that first snapshot freezes calibration until a new manager lifecycle.
 * Supply a matching physical takeoff clearance separately to controllers.
 * UI measurements alone do not verify the protocol's offset; no auto-enable.
 * Nonnegative offset/minimum and their sum must fit the existing 6m envelope;
 * minimum must be positive unless both values are zero (disabled). */
int sensor_manager_set_micolink_range_calibration(SensorManager *manager,
                                                   int32_t offset_mm,
                                                   int32_t min_raw_mm);
/* Explicit diagnostic-only gyro from standard 102, following 108. Zero disables
 * gyro diagnostics, not independently enabled acceleration polling.
 * This setting alone publishes no FlightState gyro validity/history.
 * Mode changes disable it independently of the control profile.
 * Configure between snapshots on the MSP owner's thread. */
int sensor_manager_set_gyro_diagnostic_scale(SensorManager *manager,
                                             float deg_s_per_count);
/* Caller supplies current CLOCK_MONOTONIC time and allowed receive age.
 * Failure clears output; reception time is not IMU sample time. */
int sensor_manager_gyro_diagnostic(const SensorManager *manager,
                                    uint64_t now_us, uint64_t max_age_us,
                                    SensorGyroDiagnostic *out);
void sensor_manager_set_camera(SensorManager *manager,
                               sensor_camera_read_fn read,
                               void *context);

/* Fill one common-clock snapshot. timestamp_us retains the caller's entry
 * time; source reception stamps may be later. Flow is copied after blocking
 * polls and aged using entry time plus measured monotonic elapsed duration.
 * This is not synchronized sampling. Consumers must check freshness at use.
 * Missing sources remain invalid; no validity is fabricated. */
int sensor_manager_snapshot(SensorManager *manager, SensorSnapshot *snapshot,
                            uint64_t now_us);

/* Build descriptive per-source health from an already captured snapshot.
 * MSP transport health remains an explicit input because decoded flight data
 * alone cannot prove that the link is healthy. */
int sensor_manager_health_observation(const SensorSnapshot *snapshot,
                                      const HealthSourceInput *msp_input,
                                      const HealthObservationPolicy *policy,
                                      uint64_t now_us,
                                      HealthObservation *observation);

/* Ask the MTF reader thread to reopen its host UART descriptor after hard
 * data silence. This does not power-cycle or reset the MTF-02P module. */
int sensor_manager_reopen_flow_serial(SensorManager *manager);
void sensor_manager_stop(SensorManager *manager);

#endif
