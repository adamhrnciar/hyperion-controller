// SPDX-License-Identifier: GPL-3.0-or-later
#include "drive.h"

#include <stdio.h>

#include "config.h"
#include "console.h"
#include "core/arming.h"
#include "core/mixer.h"
#include "led.h"
#include "motor.h"
#include "rc_input.h"
#include "sense.h"
#include "servo_out.h"

#include "hardware/watchdog.h"
#include "pico/stdlib.h"
#include "tusb.h"

#define LOOP_PERIOD_US  1000
#define TELEMETRY_MS    500
#define STATUS_LINE_MAX 160

// PWM input carries only CH1/CH2; the other channels are filler, never sent to the weapon.
static bool weapon_present(const rc_frame_t *f) {
    return RC_CH_WEAPON < f->count;
}

static bool weapon_low(const rc_frame_t *f) {
    return !weapon_present(f) || f->us[RC_CH_WEAPON] <= RC_WEAPON_ARM_MAX_US;
}

// Running from USB with the battery removed (see DRIVE_USB_MIN_VBAT_MV).
static bool battery_missing(uint32_t now_ms) {
    static uint32_t last_ok_ms;
    if (!tud_ready() || sense_vbat_mv() >= DRIVE_USB_MIN_VBAT_MV) {
        last_ok_ms = now_ms;
    }
    return now_ms - last_ok_ms >= DRIVE_SUPPLY_LOST_MS;
}

// Optional low-battery cut-off (see DRIVE_LOW_VBAT_MV).
static bool battery_low(uint32_t now_ms) {
#if DRIVE_LOW_VBAT_MV > 0
    static uint32_t last_ok_ms;
    if (sense_vbat_mv() >= DRIVE_LOW_VBAT_MV) {
        last_ok_ms = now_ms;
    }
    return now_ms - last_ok_ms >= DRIVE_LOW_VBAT_MS;
#else
    (void)now_ms;
    return false;
#endif
}

// Optional stall cut-off (see DRIVE_STALL_MA): returns the command to use for this motor.
static int16_t stall_guard(motor_id_t m, int16_t cmd, uint32_t now_ms) {
#if DRIVE_STALL_MA > 0
    static uint32_t last_ok_ms[MOTOR_COUNT];
    static bool cut[MOTOR_COUNT];
    if (cmd == 0) {
        cut[m] = false;
    }
    if (cmd == 0 || sense_motor_ma(m) < DRIVE_STALL_MA) {
        last_ok_ms[m] = now_ms;
    }
    if (now_ms - last_ok_ms[m] >= DRIVE_STALL_MS) {
        cut[m] = true;
    }
    return cut[m] ? 0 : cmd;
#else
    (void)m;
    (void)now_ms;
    return cmd;
#endif
}

void drive_run(bool verbose) {
    arming_t arm;
    arming_init(&arm, ARM_NEUTRAL_HOLD_MS, ARM_RESUME_MS);
    arm_state_t prev = arm.state;
    uint32_t last_status_ms = 0;
    uint32_t last_telemetry_ms = 0;
    uint32_t last_good_frame_ms = 0;
    bool link_was_ok = false;
    bool no_battery_was = false;
    bool low_battery_was = false;
    bool weapon_unlocked = false;   // weapon stick seen low since the last (re-)arming

    rc_input_init();
    printf("drive: receiver %s, timeout %d ms, neutral hold %d ms, resume window %d ms\n",
           rc_input_protocol_name(), RC_TIMEOUT_MS, ARM_NEUTRAL_HOLD_MS, ARM_RESUME_MS);

    while (true) {
        uint32_t loop_start = time_us_32();
        uint32_t now = to_ms_since_boot(get_absolute_time());
        watchdog_update();

        rc_frame_t f;
        uint32_t age_ms;
        bool arm_off_seen = rc_input_take_arm_off();
        bool have = rc_input_latest(&f, &age_ms);
        bool link_ok = have && !f.failsafe && age_ms <= RC_TIMEOUT_MS;
        if (link_ok && !(RC_LOST_HOLD_MS > 0 && f.frame_lost)) {
            last_good_frame_ms = now - age_ms;
        }

        int16_t thr = 0, steer = 0;
        if (link_ok) {
            thr = mixer_us_to_cmd(f.us[RC_CH_THROTTLE], RC_DEADBAND_US);
            steer = mixer_us_to_cmd(f.us[RC_CH_STEER], RC_DEADBAND_US);
        }
        bool no_battery = battery_missing(now);
        bool low_battery = battery_low(now);
        arming_input_t in = {
            .link_ok = link_ok,
            .sticks_neutral = thr == 0 && steer == 0 && weapon_low(&f),
            .arm_switch = link_ok && rc_arm_switch_on(&f),
            .disarm = no_battery || low_battery || arm_off_seen,
            .link_age_ms = now - last_good_frame_ms,
        };
        arming_update(&arm, &in, now);
        motor_arm(arming_motors_enabled(&arm));

        // Printed after the motors are off: a stalled USB terminal can block for a few ms.
        if (no_battery != no_battery_was) {
            printf("%10lu ms  battery %s\n", (unsigned long)now,
                   no_battery ? "missing (USB power only), motors off" : "back, centre the sticks to arm");
            no_battery_was = no_battery;
        }
        if (low_battery != low_battery_was) {
            printf("%10lu ms  battery %s\n", (unsigned long)now,
                   low_battery ? "low, motors off" : "above the limit, centre the sticks to arm");
            low_battery_was = low_battery;
        }

        if (arming_motors_enabled(&arm)) {
            int16_t left, right;
            mixer_tank(thr, steer, &left, &right);
            const motor_id_t left_m = MOTOR_LEFT == 0 ? MOTOR_A : MOTOR_B;
            const motor_id_t right_m = MOTOR_LEFT == 0 ? MOTOR_B : MOTOR_A;
            motor_set(left_m, stall_guard(left_m, left, now));
            motor_set(right_m, stall_guard(right_m, right, now));
            // After a short dropout the robot drives on at once, but the weapon must not
            // spin up by itself.
            weapon_unlocked = weapon_unlocked || weapon_low(&f);
            servo_out_set_us(0, weapon_unlocked && weapon_present(&f) ? f.us[RC_CH_WEAPON]
                                                                      : SERVO_FAILSAFE_US);
        } else {
            weapon_unlocked = false;
            servo_out_off_all();    // motors already braking via motor_arm(false)
            stall_guard(MOTOR_A, 0, now);
            stall_guard(MOTOR_B, 0, now);
        }

        led_show_arm_state(arm.state, now);

        if (verbose && arm.state != prev) {
            // Time from the last good frame to this transition = failsafe reaction time.
            printf("%10lu ms  %-12s -> %-12s  frame age %lu ms, since last good frame %lu ms, %s\n",
                   (unsigned long)now, arming_state_name(prev), arming_state_name(arm.state),
                   (unsigned long)(have ? age_ms : 0),
                   (unsigned long)(now - last_good_frame_ms),
                   !have ? "no frame yet" : f.failsafe ? "receiver failsafe flag" :
                   age_ms > RC_TIMEOUT_MS ? "timeout" : "link ok");
        }
        if (verbose && link_ok != link_was_ok) {
            printf("%10lu ms  link %s\n", (unsigned long)now, link_ok ? "UP" : "DOWN");
        }
        prev = arm.state;
        link_was_ok = link_ok;

        // Failsafe test: 'w' hangs the loop with the motors running; the watchdog
        // must reset the MCU within WATCHDOG_MS and the bridges must coast.
        if (verbose && getchar_timeout_us(0) == 'w') {
            printf("%10lu ms  hanging main loop, expect watchdog reset in %d ms\n",
                   (unsigned long)now, WATCHDOG_MS);
            while (true) {
                tight_loop_contents();
            }
        }

        if (now - last_telemetry_ms >= TELEMETRY_MS) {
            last_telemetry_ms = now;
            rc_input_send_battery(sense_vbat_mv(),
                                  sense_motor_ma(MOTOR_A) + sense_motor_ma(MOTOR_B));
        }

        // A terminal that does not read must not hold up the loop: wait for room in the buffer.
        if (now - last_status_ms >= (verbose ? 200u : 1000u) && console_has_room(STATUS_LINE_MAX)) {
            last_status_ms = now;
            rc_stats_t st;
            rc_input_stats(&st);
            printf("%10lu ms  %-12s thr %5d steer %5d  A %4lu mA  B %4lu mA  VBAT %5lu mV  "
                   "frames %lu err %lu\n",
                   (unsigned long)now, arming_state_name(arm.state), thr, steer,
                   (unsigned long)sense_motor_ma(MOTOR_A), (unsigned long)sense_motor_ma(MOTOR_B),
                   (unsigned long)sense_vbat_mv(), (unsigned long)st.frames,
                   (unsigned long)st.errors);
        }

        // A new frame starts the next pass at once, so the sticks do not wait for the period.
        while (!rc_input_fresh() && time_us_32() - loop_start < LOOP_PERIOD_US) {
            tight_loop_contents();
        }
    }
}
