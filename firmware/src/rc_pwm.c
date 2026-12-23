// SPDX-License-Identifier: GPL-3.0-or-later
// Servo-pulse (PWM) receiver input: CH1 on the RC_RX pad, CH2 on the RC_TX pad.
// Pulse widths are timed with GPIO edge interrupts. Every pulse updates the frame,
// which is as old as its oldest channel: one dead wire stops the robot RC_TIMEOUT_MS
// after the last pulse on it. CH1 pulses count as frames in the statistics.
// Unused channels read 1500 us.

#include "rc_input.h"

#include <stdlib.h>

#include "config.h"
#include "pins.h"

#include "hardware/gpio.h"
#include "pico/time.h"

#define PWM_CHANNELS        2
#define PWM_MIN_US          800
#define PWM_MAX_US          2200
#define PWM_CH_TIMEOUT_US   (RC_TIMEOUT_MS * 1000u)
#define PWM_JUMP_US         150     // a larger change needs a second pulse to confirm it

static const uint pwm_pins[PWM_CHANNELS] = {PIN_RC_RX, PIN_RC_TX};
static uint32_t rise_us[PWM_CHANNELS];
static uint64_t good_us[PWM_CHANNELS];   // 64-bit: must not wrap while a channel is dead
static uint16_t width_us[PWM_CHANNELS];
static bool seen[PWM_CHANNELS];
static int8_t jump_dir[PWM_CHANNELS];    // direction of an unconfirmed jump, 0 = none
static uint64_t jump_us[PWM_CHANNELS];
static uint32_t errors;

// A wire that breaks (or makes contact) during a pulse cuts it short: 1500 us can read as
// 1000 us, full reverse. A large change therefore waits for a second pulse that changed the
// same way, one frame later. A pulse at centre stops the channel and is never delayed.
static bool pulse_confirmed(int ch, uint16_t w, uint64_t now64) {
    int delta = (int)w - width_us[ch];
    if (!seen[ch] || abs(delta) <= PWM_JUMP_US || abs((int)w - RC_CENTER_US) <= RC_DEADBAND_US) {
        jump_dir[ch] = 0;
        return true;
    }
    int8_t dir = delta < 0 ? -1 : 1;
    bool second = jump_dir[ch] == dir && now64 - jump_us[ch] <= PWM_CH_TIMEOUT_US;
    jump_dir[ch] = second ? 0 : dir;
    jump_us[ch] = now64;
    return second;
}

static void rc_pwm_edge(uint gpio, uint32_t events) {
    uint64_t now64 = time_us_64();
    uint32_t now = (uint32_t)now64;
    int ch = gpio == PIN_RC_RX ? 0 : 1;

    if (events & GPIO_IRQ_EDGE_RISE) {
        rise_us[ch] = now;
    }
    if (!(events & GPIO_IRQ_EDGE_FALL)) {
        return;
    }
    uint32_t w = now - rise_us[ch];
    if (w < PWM_MIN_US || w > PWM_MAX_US) {
        errors++;
        rc_input_count_errors(errors);
        return;
    }
    if (!pulse_confirmed(ch, (uint16_t)w, now64)) {
        return;
    }
    width_us[ch] = (uint16_t)w;
    good_us[ch] = now64;
    seen[ch] = true;

    rc_frame_t f = {.count = PWM_CHANNELS};
    for (int i = 0; i < RC_MAX_CHANNELS; i++) {
        f.us[i] = RC_CENTER_US;
    }
    uint64_t oldest = now64;
    for (int i = 0; i < PWM_CHANNELS; i++) {
        f.us[i] = width_us[i];
        if (good_us[i] < oldest) {
            oldest = good_us[i];
        }
        if (!seen[i] || now64 - good_us[i] > PWM_CH_TIMEOUT_US) {
            f.failsafe = true;
        }
    }
    rc_input_update(&f, oldest);
    if (ch == 0) {
        rc_input_count_frame();
    }
}

void rc_pwm_init(void) {
    for (int i = 0; i < PWM_CHANNELS; i++) {
        gpio_init(pwm_pins[i]);
        gpio_set_dir(pwm_pins[i], GPIO_IN);
        gpio_pull_down(pwm_pins[i]);
    }
    gpio_set_irq_enabled_with_callback(pwm_pins[0], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                                       true, rc_pwm_edge);
    gpio_set_irq_enabled(pwm_pins[1], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
}
