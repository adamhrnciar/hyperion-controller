// SPDX-License-Identifier: GPL-3.0-or-later
#include "ibus.h"

#include <string.h>

#define IBUS_SYNC_LOST 0xFF

void ibus_parser_init(ibus_parser_t *p, uint16_t used_mask) {
    memset(p, 0, sizeof(*p));
    p->pos = IBUS_SYNC_LOST;
    p->used_mask = used_mask;
}

static bool checksum_ok(const uint8_t *f) {
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < IBUS_FRAME_LEN - 2; i++) {
        sum = (uint16_t)(sum - f[i]);
    }
    return f[30] == (sum & 0xFF) && f[31] == (sum >> 8);
}

static bool in_servo_range(uint16_t us) {
    return us >= IBUS_MIN_US && us <= IBUS_MAX_US;
}

// Upper four bits of three slots in a row form one of channels 15..18.
static bool upper_bits_ok(const uint8_t *f) {
    for (int ch = 0; ch < 4; ch++) {
        const uint8_t *hi = &f[3 + 6 * ch];
        uint16_t us = (uint16_t)((hi[0] >> 4) | (hi[2] & 0xF0) | ((hi[4] & 0xF0) << 4));
        if (us != 0 && !in_servo_range(us)) {
            return false;
        }
    }
    return true;
}

static void decode(const ibus_parser_t *p, rc_frame_t *out) {
    const uint8_t *f = p->buf;
    out->count = IBUS_CHANNELS;
    out->frame_lost = false;
    out->failsafe = !upper_bits_ok(f);
    for (int i = 0; i < RC_MAX_CHANNELS; i++) {
        bool sent = i < IBUS_CHANNELS;
        uint16_t us = sent ? (uint16_t)(f[2 + 2 * i] | ((f[3 + 2 * i] & 0x0F) << 8)) : RC_CENTER_US;
        out->us[i] = us;
        if ((p->used_mask & (1u << i)) && (!sent || !in_servo_range(us))) {
            out->failsafe = true;
        }
    }
}

bool ibus_parser_feed(ibus_parser_t *p, uint8_t byte, uint32_t now_us, rc_frame_t *out) {
    bool gap = !p->started || (uint32_t)(now_us - p->last_byte_us) > IBUS_GAP_US;
    p->started = true;
    p->last_byte_us = now_us;

    if (gap) {
        if (p->pos != IBUS_SYNC_LOST && p->pos != 0) {
            p->errors++;    // truncated frame
        }
        p->pos = 0;
    }
    if (p->pos == IBUS_SYNC_LOST) {
        return false;
    }
    if ((p->pos == 0 && byte != IBUS_LENGTH) || (p->pos == 1 && byte != IBUS_COMMAND)) {
        p->errors++;
        p->pos = IBUS_SYNC_LOST;
        return false;
    }

    p->buf[p->pos++] = byte;
    if (p->pos < IBUS_FRAME_LEN) {
        return false;
    }
    p->pos = IBUS_SYNC_LOST;    // next frame starts after the next gap

    if (!checksum_ok(p->buf)) {
        p->errors++;
        return false;
    }
    decode(p, out);
    p->frames++;
    return true;
}
