#ifndef LUCKFOX_SENSOR_MANAGER_H
#define LUCKFOX_SENSOR_MANAGER_H

#include "flight_interfaces.h"
#include "mtf_link.h"
#include "miromsp/msp_client.h"
#include "miromsp/msp_snapshot.h"
#include "health_observation.h"

/* Fill one frame descriptor. On success the callback sets frame->valid and
 * keeps frame->data readable until the next callback or snapshot consumer has
 * finished. The callback owns the camera SDK/device; the manager only copies
 * the descriptor. */
typedef int (*sensor_camera_read_fn)(void *context, CameraFrame *frame);

typedef struct {
    MtfLink mtf_link;
    msp_client_t *msp;
    msp_snapshot_client_t snapshot_client;
    FlightState flight_state;
    sensor_camera_read_fn camera_read;
    void *camera_context;
    int started;
} SensorManager;

/* The manager owns the MTF-02P reader thread. The MSP client remains owned by
 * the application because its transport layer is intentionally single-threaded. */
int sensor_manager_start(SensorManager *manager, const char *mtf_device,
                         float flow_scale, msp_client_t *msp);
void sensor_manager_set_camera(SensorManager *manager,
                               sensor_camera_read_fn read,
                               void *context);

/* Fill one common-clock snapshot. Missing sources remain invalid; this
 * function never fabricates gyro, camera, flow, or range validity. */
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
