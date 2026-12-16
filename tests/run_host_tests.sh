#!/bin/sh
# Run mock/file-only tests; no real camera, serial port or flight controller.
set -eu
cd "$(dirname "$0")"
for name in mtf02 raw10 doorframe_profile impact_detector impact_recovery \
    position_hold_adapter msp2_proto msp_tele msp_control_output mission_task \
    flight_runtime target_monitor target_research target_search_runtime \
    midterm_assessment flight_state_snapshot sensor_manager mission_startup \
    target_vision_adapter application_supervisor startup_file_store \
    red_lamp_vision red_lamp_vision_320; do
    echo "RUN: ${name}_test"
    "./${name}_test"
done
./red_lamp_detector_test
make red_lamp_fixture_test
# The deployment height is intentionally unset in the default build.
status=0
./flight_entry --check || status=$?
case "$status" in 0|2) ;; *) exit "$status" ;; esac
echo "All host tests passed; configuration check completed without device access."
