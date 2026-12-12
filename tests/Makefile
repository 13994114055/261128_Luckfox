CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra -std=c11 -D_DEFAULT_SOURCE
CPPFLAGS += -I../src/platform/camera -I../src/sensors/mtf02 -I../include/interfaces -I../include/transport/msp

FEEDBACK_SOURCES = ../src/control/position_hold/altitude_feedback.c ../src/control/position_hold/horizontal_feedback.c
FLIGHT_APP_HOLD_SOURCES = ../src/app/flight_app.c ../src/mission/flight_runtime.c ../src/mission/mission_task.c ../src/mission/position_hold_task.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/control/position_hold/drone_vertical_estimator.c ../src/safety/flight_arm.c ../src/safety/airborne_detector.c ../src/safety/safety_runtime.c ../src/safety/health_observation.c ../src/safety/safety_pipeline.c ../src/safety/safety_supervisor.c ../src/safety/recovery_manager.c ../src/safety/attitude_health.c ../src/safety/inverted_fall_detector.c ../src/transport/msp/msp_control_output.c ../src/transport/msp/msp_impact_event.c $(FEEDBACK_SOURCES)

.PHONY: all clean
all: altitude_controller_test
all: flight_app_takeoff_hover_test
all: control_feedback_test height_reference_test mtf02_test mtf_link_test raw10_test doorframe_profile_test doorframe_transit_test impact_detector_test impact_recovery_test attitude_health_test safety_runtime_test flight_arm_test airborne_detector_test inverted_fall_detector_test position_hold_adapter_test position_hold_task_test msp2_proto_test msp_impact_event_test msp_tele_test msp_control_output_test mission_task_test flight_runtime_test health_observation_test safety_supervisor_test recovery_manager_test safety_pipeline_test flight_state_snapshot_test sensor_manager_test transport_compile_test sensor_manager_compile_test flight_app_compile_test flight_app_inverted_fall_test flight_app_position_recovery_test flight_app_impact_bridge_test camera_provider_compile_test

mtf02_test: unit/mtf02_test.c ../src/sensors/mtf02/mtf02.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

mtf_link_test: unit/mtf_link_test.c ../src/sensors/mtf02/mtf_link.c ../src/sensors/mtf02/mtf02.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -pthread -o $@ $^

raw10_test: unit/raw10_test.c ../src/platform/camera/raw10.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

doorframe_profile_test: unit/doorframe_profile_test.c ../src/mission/doorframe_profile.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

doorframe_transit_test: unit/doorframe_transit_test.c ../src/mission/doorframe_transit.c ../src/mission/doorframe_profile.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

impact_recovery_test: unit/impact_recovery_test.c ../src/mission/impact_recovery.c ../src/safety/attitude_health.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

attitude_health_test: unit/attitude_health_test.c ../src/safety/attitude_health.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

safety_runtime_test: unit/safety_runtime_test.c ../src/safety/safety_runtime.c ../src/safety/health_observation.c ../src/safety/attitude_health.c ../src/safety/safety_pipeline.c ../src/safety/safety_supervisor.c ../src/safety/recovery_manager.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

flight_arm_test: unit/flight_arm_test.c ../src/safety/flight_arm.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/safety -o $@ $^

inverted_fall_detector_test: unit/inverted_fall_detector_test.c ../src/safety/inverted_fall_detector.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

airborne_detector_test: unit/airborne_detector_test.c ../src/safety/airborne_detector.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

flight_app_inverted_fall_test: unit/flight_app_inverted_fall_test.c $(FLIGHT_APP_HOLD_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -pthread -o $@ $^ -lm

flight_app_takeoff_hover_test: unit/flight_app_takeoff_hover_test.c ../src/app/first_stage_program.c ../src/app/takeoff_hover_mission.c $(FLIGHT_APP_HOLD_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -I../src/control/position_hold -pthread -o $@ $^ -lm

flight_app_position_recovery_test: unit/flight_app_position_recovery_test.c $(FLIGHT_APP_HOLD_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -I../src/control/position_hold -pthread -o $@ $^ -lm

flight_app_impact_bridge_test: unit/flight_app_impact_bridge_test.c $(FLIGHT_APP_HOLD_SOURCES) ../src/sensors/sensor_manager.c ../src/sensors/mtf02/mtf_link.c ../src/sensors/mtf02/mtf02.c ../src/sensors/flight_state/flight_state.c ../src/transport/msp/msp_snapshot.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -I../src/control/position_hold -I../src/transport/msp -pthread -o $@ $^ -lm

impact_detector_test: unit/impact_detector_test.c ../src/mission/impact_detector.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm
position_hold_adapter_test: unit/position_hold_adapter_test.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/control/position_hold/drone_vertical_estimator.c $(FEEDBACK_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/control/position_hold -I../src/sensors/mtf02 -o $@ $^ -lm

position_hold_task_test: unit/position_hold_task_test.c ../src/mission/position_hold_task.c ../src/mission/flight_runtime.c ../src/mission/mission_task.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/control/position_hold/drone_vertical_estimator.c $(FEEDBACK_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -I../src/control/position_hold -I../src/sensors/mtf02 -o $@ $^ -lm

msp2_proto_test: unit/msp2_proto_test.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

msp_impact_event_test: unit/msp_impact_event_test.c ../src/transport/msp/msp_impact_event.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/transport/msp -o $@ $^

msp_tele_test: unit/msp_tele_test.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

msp_control_output_test: unit/msp_control_output_test.c ../src/transport/msp/msp_control_output.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c ../src/control/position_hold/altitude_feedback.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/interfaces -I../src/control/position_hold -o $@ $^ -lm

mission_task_test: unit/mission_task_test.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/interfaces -o $@ $^

flight_runtime_test: unit/flight_runtime_test.c ../src/mission/flight_runtime.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/interfaces -o $@ $^

health_observation_test: unit/health_observation_test.c ../src/safety/health_observation.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

safety_supervisor_test: unit/safety_supervisor_test.c ../src/safety/safety_supervisor.c ../src/safety/attitude_health.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

recovery_manager_test: unit/recovery_manager_test.c ../src/safety/recovery_manager.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

safety_pipeline_test: unit/safety_pipeline_test.c ../src/safety/safety_pipeline.c ../src/safety/safety_supervisor.c ../src/safety/recovery_manager.c ../src/safety/attitude_health.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

flight_state_snapshot_test: unit/flight_state_snapshot_test.c ../src/sensors/flight_state/flight_state.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors/flight_state -o $@ $^ -lm

sensor_manager_test: unit/sensor_manager_test.c ../src/sensors/sensor_manager.c ../src/safety/health_observation.c ../src/sensors/mtf02/mtf_link.c ../src/sensors/mtf02/mtf02.c ../src/sensors/flight_state/flight_state.c ../src/transport/msp/msp_snapshot.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c ../src/transport/msp/msp_control_output.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/control/position_hold/drone_vertical_estimator.c ../src/control/position_hold/altitude_controller.c $(FEEDBACK_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -I../src/control/position_hold -pthread -o $@ $^ -lm

transport_compile_test: ../src/transport/msp/msp_proto.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_snapshot.c ../src/sensors/flight_state/flight_state.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c).o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors/flight_state -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

sensor_manager_compile_test: ../src/sensors/sensor_manager.c ../src/safety/health_observation.c ../src/sensors/mtf02/mtf_link.c ../src/sensors/flight_state/flight_state.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c)_manager.o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -pthread -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

flight_app_compile_test: ../src/app/flight_app.c ../src/mission/flight_runtime.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c)_app.o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -I../src/sensors -I../src/sensors/mtf02 -pthread -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

camera_provider_compile_test: ../src/platform/camera/v4l2_raw10.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c)_camera.o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/platform/camera -I../src/sensors -pthread -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

control_feedback_test: unit/control_feedback_test.c $(FEEDBACK_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/control/position_hold -o $@ $^ -lm

altitude_controller_test: unit/altitude_controller_test.c ../src/control/position_hold/altitude_controller.c ../src/control/position_hold/drone_vertical_estimator.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/mission/flight_runtime.c ../src/mission/mission_task.c $(FEEDBACK_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/control/position_hold -I../src/mission -o $@ $^ -lm

height_reference_test: unit/height_reference_test.c ../src/mission/height_reference.c ../src/mission/position_hold_task.c ../src/mission/flight_runtime.c ../src/mission/mission_task.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/control/position_hold/drone_vertical_estimator.c $(FEEDBACK_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -I../src/control/position_hold -o $@ $^ -lm

clean:
	rm -f flight_app_takeoff_hover_test
	rm -f altitude_controller_test
	rm -f control_feedback_test height_reference_test mtf02_test mtf_link_test raw10_test doorframe_profile_test doorframe_transit_test impact_detector_test impact_recovery_test attitude_health_test safety_runtime_test flight_arm_test airborne_detector_test inverted_fall_detector_test flight_app_inverted_fall_test flight_app_position_recovery_test flight_app_impact_bridge_test position_hold_adapter_test position_hold_task_test msp2_proto_test msp_impact_event_test msp_tele_test msp_control_output_test mission_task_test flight_runtime_test health_observation_test safety_supervisor_test recovery_manager_test safety_pipeline_test flight_state_snapshot_test sensor_manager_test transport_compile_test sensor_manager_compile_test flight_app_compile_test camera_provider_compile_test
