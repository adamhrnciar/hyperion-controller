// SPDX-License-Identifier: GPL-3.0-or-later
// Servo-pulse (PWM) receiver input: CH1 on the RC_RX pad, CH2 on the RC_TX pad.
// Pulse widths are timed with GPIO edge interrupts. Every pulse publishes a frame, so neither
// stick waits for the other channel (two frames per receiver period). The frame is as old as its
// older pulse: when one wire dies, the link times out RC_TIMEOUT_MS after that channel's last
// pulse. Nothing is published before both channels have been seen. Unused channels read 1500 us.

#include "rc_input.h"

#include "pins.h"

#include "hardware/gpio.h"
#include "pico/time.h"

#define PWM_CHANNELS        2
#define PWM_MIN_US          800
#define PWM_MAX_US          2200

static const uint pwm_pins[PWM_CHANNELS] = {PIN_RC_RX, PIN_RC_TX};
static uint32_t rise_us[PWM_CHANNELS];
static uint64_t good_us[PWM_CHANNELS];   // 64-bit: must not wrap while a channel is dead
static uint16_t width_us[PWM_CHANNELS];  // 0 = no pulse since boot
static uint32_t errors;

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
    width_us[ch] = (uint16_t)w;
    good_us[ch] = now64;
    if (width_us[0] == 0 || width_us[1] == 0) {
        return;
    }
    rc_frame_t f = {.count = PWM_CHANNELS};
    for (int i = 0; i < RC_MAX_CHANNELS; i++) {
        f.us[i] = i < PWM_CHANNELS ? width_us[i] : RC_CENTER_US;
    }
    rc_input_publish(&f, good_us[0] < good_us[1] ? good_us[0] : good_us[1]);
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
