CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra -std=c11
CPPFLAGS += -I../src/platform/camera -I../src/sensors/mtf02

.PHONY: all clean
all: mtf02_test raw10_test doorframe_profile_test impact_recovery_test

mtf02_test: unit/mtf02_test.c ../src/sensors/mtf02/mtf02.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^

raw10_test: unit/raw10_test.c ../src/platform/camera/raw10.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $^ -lm

doorframe_profile_test: unit/doorframe_profile_test.c ../src/mission/doorframe_profile.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

impact_recovery_test: unit/impact_recovery_test.c ../src/mission/impact_recovery.c
	$(CC) $(CFLAGS) $(CPPFLAGS) -I../src/mission -o $@ $^ -lm

clean:
	rm -f mtf02_test raw10_test doorframe_profile_test impact_recovery_test
