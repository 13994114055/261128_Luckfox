# First-stage executable sources; repository-root-relative paths.
FIRST_STAGE_SOURCES := src/app/first_stage_program.c src/app/takeoff_hover_mission.c \
 src/app/flight_app.c src/mission/flight_runtime.c src/mission/mission_task.c \
 src/mission/position_hold_task.c src/control/position_hold/position_hold_adapter.c \
 src/control/position_hold/drone_position_hold_core.c \
 src/control/position_hold/drone_vertical_estimator.c \
 src/control/position_hold/altitude_feedback.c src/control/position_hold/horizontal_feedback.c \
 src/safety/flight_arm.c src/safety/airborne_detector.c src/safety/safety_runtime.c \
 src/safety/health_observation.c src/safety/safety_pipeline.c src/safety/safety_supervisor.c \
 src/safety/recovery_manager.c src/safety/attitude_health.c src/safety/inverted_fall_detector.c \
 src/transport/msp/msp_control_output.c src/transport/msp/msp_impact_event.c \
 src/sensors/sensor_manager.c src/sensors/mtf02/mtf02.c src/sensors/mtf02/mtf_link.c \
 src/sensors/flight_state/flight_state.c src/transport/msp/msp_snapshot.c \
 src/transport/msp/msp_tele.c src/transport/msp/msp_client.c \
 src/transport/msp/msp_io.c src/transport/msp/msp_proto.c
