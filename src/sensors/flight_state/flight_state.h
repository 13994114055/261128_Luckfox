#ifndef LUCKFOX_FLIGHT_STATE_H
#define LUCKFOX_FLIGHT_STATE_H

#include "flight_interfaces.h"
#include "miromsp/msp_client.h"
#include "miromsp/msp_tele.h"
#include "miromsp/msp_snapshot.h"

/* Translate the latest MSP telemetry into the new application's interface. */
int flight_state_read(msp_client_t *client, FlightState *state);

/* Translate one validated private F722 snapshot and append its gyro sample to
 * the public history carried by FlightState. */
int flight_state_from_snapshot(const msp_snapshot_t *snapshot,
                               FlightState *state);

/* Read only the optional MSP_RAW_IMU acceleration sample in raw LSB units.
 * Success stamps CLOCK_MONOTONIC after reception, NOT the physical IMU sample
 * time. Failure clears acceleration validity and timestamp without invalidating
 * a valid attitude sample. No caller-supplied pre-read timestamp is accepted. */
int flight_state_read_accel(msp_client_t *client, FlightState *state);

#endif
