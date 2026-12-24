// SPDX-License-Identifier: GPL-3.0-or-later
#include "motor.h"

#include "config.h"
#include "pins.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

// Do not start writing a compare pair this close to a wrap (counts, 2 us at 150 MHz).
#define WRAP_GUARD 300u

typedef struct {
    uint in1;
    uint in2;
    bool reversed;
} motor_pins_t;

static const motor_pins_t motors[MOTOR_COUNT] = {
    [MOTOR_A] = {PIN_MA_IN1, PIN_MA_IN2, MOTOR_A_REVERSED},
    [MOTOR_B] = {PIN_MB_IN1, PIN_MB_IN2, MOTOR_B_REVERSED},
};

static uint16_t pwm_top;
static volatile bool armed;

// level 0 = always low, pwm_top + 1 = always high.
// Both inputs must change at the same wrap. With one new and one old value, brake -> coast
// would drive the motor at full power for one PWM period. In RAM, so that a flash cache miss
// cannot come between the writes.
static void __not_in_flash_func(set_levels)(motor_id_t m, uint32_t in1, uint32_t in2) {
    uint pin1 = motors[m].in1, pin2 = motors[m].in2;
    uint slice = pwm_gpio_to_slice_num(pin1);
    if (slice == pwm_gpio_to_slice_num(pin2)) {
        // Motor B: one slice, one register write.
        bool in1_is_a = (pin1 & 1u) == 0;
        pwm_set_both_levels(slice, (uint16_t)(in1_is_a ? in1 : in2), (uint16_t)(in1_is_a ? in2 : in1));
        return;
    }
    // Motor A: two slices that count in phase. Write both well before the next wrap.
    uint32_t irq = save_and_disable_interrupts();
    while ((uint32_t)pwm_top - pwm_get_counter(slice) < WRAP_GUARD) {
        tight_loop_contents();
    }
    pwm_set_gpio_level(pin1, (uint16_t)in1);
    pwm_set_gpio_level(pin2, (uint16_t)in2);
    restore_interrupts(irq);
}

void motor_init(void) {
    uint32_t slice_mask = 0;
    uint32_t wrap = clock_get_hz(clk_sys) / MOTOR_PWM_HZ - 1;
    // 16-bit counter: 150 MHz / 20 kHz = 7500 counts, fits without a divider.
    pwm_top = (uint16_t)(wrap > 0xFFFE ? 0xFFFE : wrap);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, pwm_top);
    pwm_config_set_clkdiv_int(&cfg, 1);

    for (int m = 0; m < MOTOR_COUNT; m++) {
        uint pins[2] = {motors[m].in1, motors[m].in2};
        for (int i = 0; i < 2; i++) {
            uint slice = pwm_gpio_to_slice_num(pins[i]);
            if (!(slice_mask & (1u << slice))) {
                pwm_init(slice, &cfg, false);
                slice_mask |= 1u << slice;
            }
            pwm_set_gpio_level(pins[i], 0);
            gpio_set_function(pins[i], GPIO_FUNC_PWM);
        }
    }
    // Motor A uses slices 1 and 3, motor B slice 4. Start them in phase.
    pwm_set_mask_enabled(pwm_hw->en | slice_mask);
    armed = false;
}

static void disarmed_output(motor_id_t m) {
    if (MOTOR_DISARMED_BRAKE) {
        motor_brake(m);
    } else {
        motor_coast(m);
    }
}

void motor_arm(bool on) {
    armed = on;
    if (!on) {
        for (int m = 0; m < MOTOR_COUNT; m++) {
            disarmed_output((motor_id_t)m);
        }
    }
}

bool motor_is_armed(void) {
    return armed;
}

void motor_set_decay(motor_id_t m, int16_t cmd, bool slow_decay) {
    if (!armed) {
        disarmed_output(m);
        return;
    }
    if (cmd > 1000) {
        cmd = 1000;
    } else if (cmd < -1000) {
        cmd = -1000;
    }
    if (motors[m].reversed) {
        cmd = (int16_t)-cmd;
    }
    if (cmd == 0) {
        if (MOTOR_NEUTRAL_BRAKE) {
            motor_brake(m);
        } else {
            motor_coast(m);
        }
        return;
    }

    uint32_t full = (uint32_t)pwm_top + 1;
    uint32_t mag = (uint32_t)(cmd < 0 ? -cmd : cmd);
    uint32_t on = full * mag / 1000;
    if (slow_decay) {
        // Forward: IN1 high, IN2 high only during the off (brake) phase.
        uint32_t off = full - on;
        if (cmd > 0) {
            set_levels(m, full, off);
        } else {
            set_levels(m, off, full);
        }
    } else {
        // Forward: IN1 PWM, IN2 low; the off phase coasts.
        if (cmd > 0) {
            set_levels(m, on, 0);
        } else {
            set_levels(m, 0, on);
        }
    }
}

void motor_set(motor_id_t m, int16_t cmd) {
    motor_set_decay(m, cmd, MOTOR_SLOW_DECAY);
}

void motor_coast(motor_id_t m) {
    set_levels(m, 0, 0);
}

void motor_brake(motor_id_t m) {
    uint32_t full = (uint32_t)pwm_top + 1;
    set_levels(m, full, full);
}

void motor_coast_all(void) {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        motor_coast((motor_id_t)m);
    }
}

// Reload the PWM slices of one motor with both inputs low, then start them in phase.
static void start_slices(motor_id_t m, uint32_t clkdiv, uint16_t top, bool invert_in2,
                         uint16_t in1, uint16_t in2) {
    uint s1 = pwm_gpio_to_slice_num(motors[m].in1);
    uint s2 = pwm_gpio_to_slice_num(motors[m].in2);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, top);
    pwm_config_set_clkdiv_int(&cfg, clkdiv);
    // IN2 is channel B of its slice on both motors.
    pwm_config_set_output_polarity(&cfg, false, invert_in2);
    pwm_init(s1, &cfg, false);
    if (s2 != s1) {
        pwm_init(s2, &cfg, false);
    }
    set_levels(m, in1, in2);
    pwm_set_mask_enabled(pwm_hw->en | (1u << s1) | (1u << s2));
}

void motor_tone(motor_id_t m, uint32_t hz, uint16_t permille) {
    if (!armed || hz == 0) {
        return;
    }
    if (permille > 450) {
        permille = 450;
    }
    uint32_t clk = clock_get_hz(clk_sys);
    uint32_t div = clk / (hz * 65000u) + 1;
    if (div > 255) {
        return;
    }
    uint32_t period = clk / div / hz;
    uint32_t on = period * permille / 1000;
    // IN1 is high at the start of the period; inverted IN2 is high at its end.
    start_slices(m, div, (uint16_t)(period - 1), true, (uint16_t)on, (uint16_t)(period - on));
}

void motor_tone_stop(motor_id_t m) {
    start_slices(m, 1, pwm_top, false, 0, 0);
}
