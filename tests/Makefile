CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra -std=c11 -D_DEFAULT_SOURCE
CPPFLAGS += -I../src/platform/camera -I../src/sensors/mtf02 -I../include/interfaces -I../include/transport/msp
TARGET_SEARCH_SOURCES = ../src/mission/target_search_common.c ../src/mission/target_monitor.c ../src/mission/search_coordinator.c ../src/mission/target_research.c ../src/mission/target_search_service.c
MIDTERM_SOURCES = ../src/mission/midterm_assessment.c $(TARGET_SEARCH_SOURCES) ../src/mission/flight_runtime.c ../src/mission/mission_task.c
STARTUP_SOURCES = ../src/app/mission_startup.c ../src/app/startup_store_file.c ../src/mission/target_search_common.c
VISION_CPPFLAGS = -I../src/perception -I../src/perception/red_lamp
VISION_FIXTURE_FLAGS = -DVISION_WIDTH=320 -DVISION_HEIGHT=240 -DVISION_Y_SCALE=1.0f
RED_LAMP_CORE = ../src/perception/red_lamp/vision.c
RED_LAMP_PROVIDER = ../src/perception/red_lamp_vision.c $(RED_LAMP_CORE) ../src/platform/camera/raw10.c

all: mission_startup_test target_vision_adapter_test application_supervisor_test startup_file_store_test red_lamp_detector_test red_lamp_raw10_test red_lamp_vision_test red_lamp_vision_320_test flight_entry

.PHONY: all clean
all: mtf02_test raw10_test doorframe_profile_test impact_detector_test impact_recovery_test position_hold_adapter_test msp2_proto_test msp_tele_test msp_control_output_test mission_task_test flight_runtime_test target_monitor_test target_research_test target_search_runtime_test midterm_assessment_test flight_state_snapshot_test sensor_manager_test transport_compile_test sensor_manager_compile_test flight_app_compile_test camera_provider_compile_test

mtf02_test: unit/mtf02_test.c ../src/sensors/mtf02/mtf02.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

raw10_test: unit/raw10_test.c ../src/platform/camera/raw10.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

mission_startup_test: unit/mission_startup_test.c $(STARTUP_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -pthread -o $@ $^ -lm

target_vision_adapter_test: unit/target_vision_adapter_test.c ../src/perception/target_vision_adapter.c ../src/mission/target_search_common.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $(VISION_CPPFLAGS) -I../src/mission -o $@ $^ -lm

application_supervisor_test: unit/application_supervisor_test.c ../src/app/application_supervisor.c ../src/app/mission_startup.c ../src/perception/target_vision_adapter.c $(MIDTERM_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) $(VISION_CPPFLAGS) -I../src/app -I../src/mission -o $@ $^ -lm

startup_file_store_test: unit/startup_file_store_test.c $(STARTUP_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -pthread -o $@ $^ -lm

flight_entry: ../apps/flight/main.c ../src/app/application_supervisor.c ../src/app/mission_startup.c ../src/app/startup_store_file.c $(MIDTERM_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/app -I../src/app -I../src/mission -pthread -o $@ $^ -lm

red_lamp_detector_test: unit/red_lamp_detector_test.c $(RED_LAMP_CORE)
	$(CC) $(CFLAGS) $(CPPFLAGS) $(VISION_CPPFLAGS) $(VISION_FIXTURE_FLAGS) -o $@ $^ -lm

red_lamp_raw10_test: unit/red_lamp_raw10_test.c $(RED_LAMP_CORE) ../src/platform/camera/raw10.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $(VISION_CPPFLAGS) $(VISION_FIXTURE_FLAGS) -o $@ $^ -lm

red_lamp_vision_test: unit/red_lamp_vision_test.c $(RED_LAMP_PROVIDER) ../src/mission/flight_runtime.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $(VISION_CPPFLAGS) -o $@ $^ -lm

red_lamp_vision_320_test: unit/red_lamp_vision_test.c $(RED_LAMP_PROVIDER) ../src/mission/flight_runtime.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) $(VISION_CPPFLAGS) $(VISION_FIXTURE_FLAGS) -o $@ $^ -lm

.PHONY: clean_startup red_lamp_fixture_test
red_lamp_fixture_test: red_lamp_detector_test red_lamp_raw10_test
	./red_lamp_raw10_test fixtures/red_lamp/sc3336-320x240.raw10
	@for sample in fixtures/red_lamp/*.nv12; do ./red_lamp_detector_test $$sample 0 || exit 1; done

clean: clean_startup
clean_startup:
	rm -f mission_startup_test target_vision_adapter_test application_supervisor_test startup_file_store_test red_lamp_detector_test red_lamp_raw10_test red_lamp_vision_test red_lamp_vision_320_test flight_entry

doorframe_profile_test: unit/doorframe_profile_test.c ../src/mission/doorframe_profile.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

impact_recovery_test: unit/impact_recovery_test.c ../src/mission/impact_recovery.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

impact_detector_test: unit/impact_detector_test.c ../src/mission/impact_detector.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm
position_hold_adapter_test: unit/position_hold_adapter_test.c ../src/control/position_hold/position_hold_adapter.c ../src/control/position_hold/drone_position_hold_core.c ../src/control/position_hold/drone_vertical_estimator.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/control/position_hold -I../src/sensors/mtf02 -o $@ $^ -lm

msp2_proto_test: unit/msp2_proto_test.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

msp_tele_test: unit/msp_tele_test.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

msp_control_output_test: unit/msp_control_output_test.c ../src/transport/msp/msp_control_output.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/interfaces -o $@ $^ -lm

mission_task_test: unit/mission_task_test.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/interfaces -o $@ $^

flight_runtime_test: unit/flight_runtime_test.c ../src/mission/flight_runtime.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../include/interfaces -o $@ $^

target_monitor_test: unit/target_monitor_test.c ../src/mission/target_monitor.c ../src/mission/target_search_common.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

target_research_test: unit/target_research_test.c $(TARGET_SEARCH_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

target_search_runtime_test: unit/target_search_runtime_test.c $(TARGET_SEARCH_SOURCES) ../src/mission/flight_runtime.c ../src/mission/mission_task.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

midterm_assessment_test: unit/midterm_assessment_test.c $(MIDTERM_SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

flight_state_snapshot_test: unit/flight_state_snapshot_test.c ../src/sensors/flight_state/flight_state.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors/flight_state -o $@ $^ -lm

sensor_manager_test: unit/sensor_manager_test.c ../src/sensors/sensor_manager.c ../src/sensors/mtf02/mtf_link.c ../src/sensors/mtf02/mtf02.c ../src/sensors/flight_state/flight_state.c ../src/transport/msp/msp_snapshot.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_proto.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -pthread -o $@ $^ -lm

transport_compile_test: ../src/transport/msp/msp_proto.c ../src/transport/msp/msp_io.c ../src/transport/msp/msp_client.c ../src/transport/msp/msp_tele.c ../src/transport/msp/msp_snapshot.c ../src/sensors/flight_state/flight_state.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c).o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors/flight_state -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

sensor_manager_compile_test: ../src/sensors/sensor_manager.c ../src/sensors/mtf02/mtf_link.c ../src/sensors/flight_state/flight_state.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c)_manager.o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/sensors -I../src/sensors/mtf02 -I../src/sensors/flight_state -pthread -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

flight_app_compile_test: ../src/app/flight_app.c ../src/mission/flight_runtime.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c)_app.o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/app -I../src/mission -I../src/sensors -I../src/sensors/mtf02 -pthread -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

camera_provider_compile_test: ../src/platform/camera/v4l2_raw10.c
	@for src in $^; do obj=/tmp/luckfox_$$(basename $$src .c)_camera.o; $(CC) $(CFLAGS) $(CPPFLAGS) -I../src/platform/camera -I../src/sensors -pthread -c $$src -o $$obj || exit 1; rm -f $$obj; done
	@touch $@

clean:
	rm -f mtf02_test raw10_test doorframe_profile_test impact_detector_test impact_recovery_test position_hold_adapter_test msp2_proto_test msp_tele_test msp_control_output_test mission_task_test flight_runtime_test target_monitor_test target_research_test target_search_runtime_test midterm_assessment_test flight_state_snapshot_test sensor_manager_test transport_compile_test sensor_manager_compile_test flight_app_compile_test camera_provider_compile_test
