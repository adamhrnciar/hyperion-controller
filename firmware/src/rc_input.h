// SPDX-License-Identifier: GPL-3.0-or-later
// Receiver input. The protocol is chosen at build time (RC_PROTOCOL in config.h).
// Backends decode in interrupt context and publish complete frames here.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "core/rc.h"

typedef struct {
    uint32_t frames;        // good frames since boot
    uint32_t errors;        // parser errors (parity, CRC, framing, truncated)
} rc_stats_t;

void rc_input_init(void);
const char *rc_input_protocol_name(void);

// Copy the newest frame. Returns false if no frame has arrived since boot.
// *age_ms is the time since that frame was received.
bool rc_input_latest(rc_frame_t *out, uint32_t *age_ms);
// True when a frame has arrived since the last rc_input_latest() call.
bool rc_input_fresh(void);
void rc_input_stats(rc_stats_t *out);

// Battery voltage and motor current to the transmitter. Never waits. Only CRSF has a way back;
// with SBUS and PWM input this does nothing.
void rc_input_send_battery(uint32_t vbat_mv, uint32_t motor_ma);

// A configured arm switch that the receiver does not send counts as off.
bool rc_arm_switch_on(const rc_frame_t *f);

// True if any frame since the last call had the arm switch off, also one that a newer frame has
// replaced (USB output can hold up the control loop for longer than a frame period).
bool rc_input_take_arm_off(void);

// Backend interface. received_us: when the oldest data in the frame arrived (time_us_64()).
void rc_input_publish(const rc_frame_t *f, uint64_t received_us);
// The same without counting a frame, for inputs that build one frame from several parts.
void rc_input_update(const rc_frame_t *f, uint64_t received_us);
void rc_input_link_lost(void);      // the receiver reports a lost link: the newest frame is void
void rc_input_count_errors(uint32_t errors_total);

void sbus_rx_init(void);
void crsf_rx_init(void);
void crsf_send_battery(uint32_t vbat_mv, uint32_t motor_ma);
void ibus_rx_init(void);
void rc_pwm_init(void);
