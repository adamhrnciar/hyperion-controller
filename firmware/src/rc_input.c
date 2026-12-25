// SPDX-License-Identifier: GPL-3.0-or-later
#include "rc_input.h"

#include "config.h"

#include "hardware/sync.h"
#include "pico/time.h"

static rc_frame_t latest;
// 64-bit: the 32-bit microsecond timer wraps every 71.6 minutes, and a frame that old
// must not look fresh again.
static uint64_t latest_us;
static bool have_frame;
static volatile bool fresh;
static uint64_t fresh_us;       // last frame without the frame-lost flag
static bool have_fresh;
static uint32_t frames;
static uint32_t errors;
static bool arm_off_seen;

void rc_input_init(void) {
    switch (RC_PROTOCOL) {
    case RC_PROTOCOL_SBUS: sbus_rx_init(); break;
    case RC_PROTOCOL_CRSF: crsf_rx_init(); break;
    case RC_PROTOCOL_IBUS: ibus_rx_init(); break;
    case RC_PROTOCOL_PWM:  rc_pwm_init();  break;
    }
}

const char *rc_input_protocol_name(void) {
    switch (RC_PROTOCOL) {
    case RC_PROTOCOL_SBUS: return "SBUS (PIO, inverted)";
    case RC_PROTOCOL_CRSF: return "CRSF (UART0 420k)";
    case RC_PROTOCOL_IBUS: return "iBUS (UART0 115k2)";
    case RC_PROTOCOL_PWM:  return "PWM (CH1 RC_RX, CH2 RC_TX)";
    }
    return "?";
}

void rc_input_send_battery(uint32_t vbat_mv, uint32_t motor_ma) {
    if (RC_PROTOCOL == RC_PROTOCOL_CRSF) {
        crsf_send_battery(vbat_mv, motor_ma);
    }
}

bool rc_arm_switch_on(const rc_frame_t *f) {
#if RC_CH_ARM < 0
    (void)f;
    return true;
#else
    return RC_CH_ARM < f->count && f->us[RC_CH_ARM] >= RC_ARM_THRESHOLD_US;
#endif
}

bool rc_input_take_arm_off(void) {
    uint32_t irq = save_and_disable_interrupts();
    bool seen = arm_off_seen;
    arm_off_seen = false;
    restore_interrupts(irq);
    return seen;
}

// These are called from interrupt context.
void rc_input_update(const rc_frame_t *f, uint64_t received_us) {
    latest = *f;
    latest_us = received_us;
    have_frame = true;
    fresh = true;
    if (f->failsafe) {
        have_fresh = false;
    } else if (!f->frame_lost) {
        fresh_us = latest_us;
        have_fresh = true;
    }
    if (!f->failsafe && !rc_arm_switch_on(f)) {
        arm_off_seen = true;
    }
}

void rc_input_publish(const rc_frame_t *f, uint64_t received_us) {
    rc_input_update(f, received_us);
    frames++;
}

void rc_input_link_lost(void) {
    latest.failsafe = true;
    fresh = true;
}

void rc_input_count_errors(uint32_t errors_total) {
    errors = errors_total;
}

bool rc_input_latest(rc_frame_t *out, uint32_t *age_ms) {
    uint32_t irq = save_and_disable_interrupts();
    bool have = have_frame;
    *out = latest;
    uint64_t t = latest_us;
    fresh = false;
    bool held_only = !have_fresh;
    uint64_t t_fresh = fresh_us;
    restore_interrupts(irq);

    uint64_t now = time_us_64();
    if (RC_LOST_HOLD_MS > 0 && out->frame_lost && (held_only || now - t_fresh > RC_LOST_HOLD_MS * 1000u)) {
        out->failsafe = true;
    }
    uint64_t age = (now - t) / 1000u;
    *age_ms = !have || age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
    return have;
}

bool rc_input_fresh(void) {
    return fresh;
}

void rc_input_stats(rc_stats_t *out) {
    uint32_t irq = save_and_disable_interrupts();
    out->frames = frames;
    out->errors = errors;
    restore_interrupts(irq);
}
