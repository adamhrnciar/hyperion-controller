# SPDX-License-Identifier: GPL-3.0-or-later
# Runs the unmodified firmware on a model of the board. Needs a host C compiler
# and the assembled PIO program (pioasm, built by the normal firmware build).
#   make -C firmware/sim -j4            # variants in parallel
#   make -C firmware/sim PIOASM=/path/to/pioasm
#   build/failsafe_sbus -v dropout      # one scenario, with the firmware console

CC      ?= cc
CFLAGS  ?= -std=gnu11 -O2 -g -Wall -Wextra -Wno-unused-parameter
SRC     := ../src
BUILD   := build
PIOASM  ?= $(firstword $(wildcard ../build/pioasm/pioasm) $(shell command -v pioasm 2>/dev/null))

FW_SRCS := main.c bringup.c demo.c drive.c motor.c servo_out.c sense.c imu.c attitude.c rc_input.c sbus_pio.c \
           crsf_uart.c ibus_uart.c rc_pwm.c core/rc.c core/sbus.c core/crsf.c core/ibus.c \
           core/acc_scale.c core/ahrs.c core/arming.c core/assist.c core/mixer.c
SIM_SRCS := simhw.c scenarios.c

# name:MODE:PROTOCOL[:extra defines, joined with +]
VARIANTS := failsafe_sbus:FAILSAFE:SBUS failsafe_crsf:FAILSAFE:CRSF failsafe_pwm:FAILSAFE:PWM \
            failsafe_ibus:FAILSAFE:IBUS drive_ibus:DRIVE:IBUS \
            drive_sbus:DRIVE:SBUS \
            cutoff_sbus:DRIVE:SBUS:DRIVE_LOW_VBAT_MV=6400+DRIVE_STALL_MA=1200 \
            armswitch_sbus:FAILSAFE:SBUS:RC_CH_ARM=4 \
            armswitch_crsf:FAILSAFE:CRSF:RC_CH_ARM=4 \
            reversible_esc:FAILSAFE:SBUS:RC_WEAPON_ARM_MAX_US=1550 \
            gyro_pwm:DRIVE:PWM:GYRO_STEER=2 \
            mount_down:DRIVE:SBUS:IMU_UP_AXIS=-3 mount_edge:DRIVE:SBUS:IMU_UP_AXIS=1 \
            rc_sbus:RC:SBUS rc_crsf:RC:CRSF rc_ibus:RC:IBUS rc_pwm:RC:PWM \
            blink:BLINK:SBUS adc:ADC:SBUS imu:IMU:SBUS motor:MOTOR:SBUS thermal:THERMAL:SBUS \
            thermal_short:THERMAL:SBUS:THERMAL_TEST_MAX_S=3 demo:DEMO:SBUS
NAMES   := $(foreach v,$(VARIANTS),$(word 1,$(subst :, ,$(v))))

RUNS    := $(addprefix run-,$(NAMES))
MAKEFLAGS += --output-sync=target

.PHONY: test clean $(RUNS)
test: $(RUNS)
	@if ls $(BUILD)/*.failed >/dev/null 2>&1; then echo "FAILURES:" $(BUILD)/*.failed; exit 1; \
	else echo "ALL PASSED"; fi

# Every variant runs to the end, also after a failure in another one.
$(RUNS): run-%: $(BUILD)/%
	@rm -f $(BUILD)/$*.failed; echo "== $*"; $(BUILD)/$* 2>&1 || touch $(BUILD)/$*.failed

$(BUILD)/sbus_rx.pio.h: $(SRC)/sbus_rx.pio
	@mkdir -p $(BUILD)
	@test -n "$(PIOASM)" || { echo "pioasm not found: build the firmware first or pass PIOASM=..."; exit 1; }
	$(PIOASM) -o c-sdk $< $@

define VARIANT_RULE
$(BUILD)/$(1): $(addprefix $(SRC)/,$(FW_SRCS)) $(SIM_SRCS) $(BUILD)/sbus_rx.pio.h \
               $(wildcard $(SRC)/*.h $(SRC)/core/*.h *.h include/*.h include/hardware/*.h include/pico/*.h)
	$(CC) $(CFLAGS) -Iinclude -I. -I$(SRC) -I$(BUILD) -include include/simhw.h -Dmain=firmware_main \
	    -DHYPERION_MODE=HYPERION_MODE_$(2) -DRC_PROTOCOL=RC_PROTOCOL_$(3) $(addprefix -D,$(subst +, ,$(4))) \
	    -o $$@ $(addprefix $(SRC)/,$(FW_SRCS)) $(SIM_SRCS) -lm
endef
$(foreach v,$(VARIANTS),$(eval $(call VARIANT_RULE,$(word 1,$(subst :, ,$(v))),$(word 2,$(subst :, ,$(v))),$(word 3,$(subst :, ,$(v))),$(word 4,$(subst :, ,$(v))))))

clean:
	rm -rf $(BUILD)
