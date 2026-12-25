// SPDX-License-Identifier: GPL-3.0-or-later
// Host unit tests for the portable code in src/core (no Pico SDK needed).
// Run: make -C firmware/test

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "acc_scale.h"
#include "ahrs.h"
#include "arming.h"
#include "assist.h"
#include "crsf.h"
#include "ibus.h"
#include "mixer.h"
#include "rc.h"
#include "sbus.h"

static int failures;
static int checks;

#define CHECK(cond) do { \
    checks++; \
    if (!(cond)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

// Pack 16 x 11-bit values little-endian into 22 bytes.
static void pack11(const uint16_t *ch, uint8_t *dst) {
    memset(dst, 0, 22);
    for (int i = 0; i < 16; i++) {
        for (int b = 0; b < 11; b++) {
            if (ch[i] & (1u << b)) {
                int bit = i * 11 + b;
                dst[bit / 8] |= (uint8_t)(1u << (bit % 8));
            }
        }
    }
}

static void make_sbus(uint8_t *f, const uint16_t *raw, uint8_t flags, uint8_t end) {
    f[0] = SBUS_HEADER;
    pack11(raw, &f[1]);
    f[23] = flags;
    f[24] = end;
}

static bool feed_sbus(sbus_parser_t *p, const uint8_t *f, uint32_t *t, rc_frame_t *out) {
    bool got = false;
    for (int i = 0; i < SBUS_FRAME_LEN; i++) {
        got = sbus_parser_feed(p, f[i], true, *t, out);
        *t += 120;
    }
    *t += 4000;   // inter-frame gap
    return got;
}

static void test_unpack_and_scale(void) {
    uint16_t raw[16], out[16];
    uint8_t packed[22];
    for (int i = 0; i < 16; i++) {
        raw[i] = (uint16_t)(172 + i * 100);
    }
    pack11(raw, packed);
    rc_unpack_11bit(packed, out, 16);
    CHECK(memcmp(raw, out, sizeof(raw)) == 0);

    CHECK(rc_raw11_to_us(992) == 1500);
    CHECK(rc_raw11_to_us(172) == 987);
    CHECK(rc_raw11_to_us(1811) == 2011);
}

static void test_sbus(void) {
    sbus_parser_t p;
    rc_frame_t f;
    uint8_t frame[SBUS_FRAME_LEN];
    uint16_t raw[16];
    uint32_t t = 1000;
    for (int i = 0; i < 16; i++) {
        raw[i] = 992;
    }
    raw[0] = 1811;
    raw[1] = 172;

    sbus_parser_init(&p);
    make_sbus(frame, raw, 0x00, 0x00);
    CHECK(feed_sbus(&p, frame, &t, &f));
    CHECK(f.us[0] == 2011 && f.us[1] == 987 && f.us[2] == 1500);
    CHECK(!f.failsafe && !f.frame_lost);
    CHECK(p.frames == 1 && p.errors == 0);

    // Failsafe and frame-lost flags, SBUS2 end byte.
    make_sbus(frame, raw, 0x0C, 0x14);
    CHECK(feed_sbus(&p, frame, &t, &f));
    CHECK(f.failsafe && f.frame_lost);

    // Parity error in the middle: frame dropped, next frame decodes.
    make_sbus(frame, raw, 0x00, 0x00);
    bool got = false;
    for (int i = 0; i < SBUS_FRAME_LEN; i++) {
        got |= sbus_parser_feed(&p, frame[i], i != 10, t, &f);
        t += 120;
    }
    t += 4000;
    CHECK(!got);
    CHECK(feed_sbus(&p, frame, &t, &f));

    // Join mid-frame (no gap before first byte seen): bytes are ignored until a gap.
    sbus_parser_init(&p);
    p.started = true;
    p.last_byte_us = t - 100;
    got = false;
    for (int i = 12; i < SBUS_FRAME_LEN; i++) {
        got |= sbus_parser_feed(&p, frame[i], true, t, &f);
        t += 120;
    }
    t += 4000;
    CHECK(!got);
    CHECK(feed_sbus(&p, frame, &t, &f));

    // A 0x0F inside channel data is not taken as a header without a gap.
    sbus_parser_init(&p);
    raw[0] = 0x0F;
    make_sbus(frame, raw, 0x00, 0x00);
    CHECK(feed_sbus(&p, frame, &t, &f));
    CHECK(p.errors == 0);

    // Truncated frame (gap after 10 bytes) counts as an error and decodes nothing.
    got = false;
    for (int i = 0; i < 10; i++) {
        got |= sbus_parser_feed(&p, frame[i], true, t, &f);
        t += 120;
    }
    t += 4000;
    CHECK(!got);
    CHECK(feed_sbus(&p, frame, &t, &f));
    CHECK(p.errors == 1);

    // Bad end byte.
    make_sbus(frame, raw, 0x00, 0x55);
    CHECK(!feed_sbus(&p, frame, &t, &f));

    CHECK(sbus_parity_ok(0x00, 0));
    CHECK(!sbus_parity_ok(0x00, 1));
    CHECK(sbus_parity_ok(0x01, 1));
    CHECK(sbus_parity_ok(0x0F, 0));
    CHECK(!sbus_parity_ok(0x07, 0));
}

static int make_crsf(uint8_t *f, uint8_t type, const uint8_t *payload, int n) {
    f[0] = CRSF_SYNC_FC;
    f[1] = (uint8_t)(n + 2);
    f[2] = type;
    memcpy(&f[3], payload, (size_t)n);
    f[3 + n] = crsf_crc8(&f[2], n + 1);
    return n + 4;
}

static crsf_result_t feed_crsf(crsf_parser_t *p, const uint8_t *f, int n, uint32_t *t, rc_frame_t *out) {
    crsf_result_t r = CRSF_NONE;
    for (int i = 0; i < n; i++) {
        crsf_result_t ri = crsf_parser_feed(p, f[i], *t, out);
        if (ri != CRSF_NONE) {
            r = ri;
        }
        *t += 24;
    }
    *t += 2000;
    return r;
}

static void test_crsf(void) {
    crsf_parser_t p;
    rc_frame_t f;
    uint8_t frame[CRSF_MAX_FRAME];
    uint8_t payload[22];
    uint16_t raw[16];
    uint32_t t = 0;
    for (int i = 0; i < 16; i++) {
        raw[i] = 992;
    }
    raw[3] = 1811;
    pack11(raw, payload);

    // Known CRC-8/DVB-S2 check value for "123456789".
    CHECK(crsf_crc8((const uint8_t *)"123456789", 9) == 0xBC);

    crsf_parser_init(&p);
    int n = make_crsf(frame, CRSF_TYPE_RC, payload, 22);
    CHECK(feed_crsf(&p, frame, n, &t, &f) == CRSF_GOT_RC);
    CHECK(f.us[3] == 2011 && f.us[0] == 1500 && !f.failsafe);

    // Corrupt CRC.
    frame[10] ^= 0x01;
    CHECK(feed_crsf(&p, frame, n, &t, &f) == CRSF_NONE);
    CHECK(p.errors == 1);
    frame[10] ^= 0x01;

    // Link statistics with LQ 0 marks following RC frames as failsafe.
    uint8_t link[10] = {50, 50, 0, 5, 0, 4, 1, 60, 100, 8};
    int ln = make_crsf(frame, CRSF_TYPE_LINK, link, 10);
    CHECK(feed_crsf(&p, frame, ln, &t, &f) == CRSF_GOT_LINK);
    CHECK(p.uplink_lq == 0);
    n = make_crsf(frame, CRSF_TYPE_RC, payload, 22);
    CHECK(feed_crsf(&p, frame, n, &t, &f) == CRSF_GOT_RC);
    CHECK(f.failsafe);

    link[2] = 100;
    ln = make_crsf(frame, CRSF_TYPE_LINK, link, 10);
    feed_crsf(&p, frame, ln, &t, &f);
    n = make_crsf(frame, CRSF_TYPE_RC, payload, 22);
    CHECK(feed_crsf(&p, frame, n, &t, &f) == CRSF_GOT_RC);
    CHECK(!f.failsafe);

    // Garbage before the frame, and a bad length byte, are skipped.
    uint8_t junk[] = {0x00, 0x55, CRSF_SYNC_FC, 0xFF};
    feed_crsf(&p, junk, sizeof(junk), &t, &f);
    CHECK(feed_crsf(&p, frame, n, &t, &f) == CRSF_GOT_RC);
}

static void ibus_set_checksum(uint8_t *f) {
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) {
        sum = (uint16_t)(sum - f[i]);
    }
    f[30] = (uint8_t)(sum & 0xFF);
    f[31] = (uint8_t)(sum >> 8);
}

static void make_ibus(uint8_t *f, const uint16_t *us) {
    f[0] = 0x20;
    f[1] = 0x40;
    for (int i = 0; i < 14; i++) {
        f[2 + 2 * i] = (uint8_t)(us[i] & 0xFF);
        f[3 + 2 * i] = (uint8_t)(us[i] >> 8);
    }
    ibus_set_checksum(f);
}

static bool feed_ibus(ibus_parser_t *p, const uint8_t *f, int n, uint32_t *t, rc_frame_t *out) {
    bool got = false;
    for (int i = 0; i < n; i++) {
        got |= ibus_parser_feed(p, f[i], *t, out);
        *t += 87;
    }
    *t += 4200;   // inter-frame gap
    return got;
}

static void test_ibus(void) {
    ibus_parser_t p;
    rc_frame_t f;
    uint8_t frame[IBUS_FRAME_LEN];
    uint16_t us[14];
    uint32_t t = 1000;
    for (int i = 0; i < 14; i++) {
        us[i] = 1500;
    }

    // All channels at 1500 us, checksum worked out by hand:
    // 0xFFFF - (0x20 + 0x40 + 14 * (0xDC + 0x05)) = 0xF351.
    static const uint8_t centred[IBUS_FRAME_LEN] = {
        0x20, 0x40, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0x51, 0xF3};
    ibus_parser_init(&p, 0x0007);
    CHECK(feed_ibus(&p, centred, IBUS_FRAME_LEN, &t, &f));
    CHECK(f.us[0] == 1500 && f.us[13] == 1500 && f.count == 14);
    CHECK(!f.failsafe && !f.frame_lost);

    us[0] = 1000;
    us[1] = 2000;
    us[13] = 1234;
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f));
    CHECK(f.us[0] == 1000 && f.us[1] == 2000 && f.us[2] == 1500 && f.us[13] == 1234);
    CHECK(f.us[14] == 1500 && f.us[15] == 1500);    // not sent: centred filler
    CHECK(p.frames == 2 && p.errors == 0);

    // Any single flipped byte is rejected and leaves *out alone; the next frame decodes.
    bool accepted = false;
    for (int i = 0; i < IBUS_FRAME_LEN; i++) {
        frame[i] ^= 0x08;
        accepted |= feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f);
        frame[i] ^= 0x08;
    }
    CHECK(!accepted);
    CHECK(p.errors == IBUS_FRAME_LEN);
    CHECK(f.us[0] == 1000);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f));

    // Truncated frame: nothing decoded, one error, next frame decodes.
    ibus_parser_init(&p, 0x0007);
    CHECK(!feed_ibus(&p, frame, 20, &t, &f));
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f));
    CHECK(p.errors == 1);

    // Join mid-frame: ignored until a gap, even though the header bytes appear in the data.
    us[5] = 0x0420;
    us[6] = 0x0440;
    make_ibus(frame, us);
    ibus_parser_init(&p, 0x0007);
    p.started = true;
    p.last_byte_us = t - 100;
    CHECK(!feed_ibus(&p, &frame[12], IBUS_FRAME_LEN - 12, &t, &f));
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f));
    CHECK(p.errors == 0);
    us[5] = us[6] = 1500;

    // Bytes read from the UART FIFO in blocks of 4 share a timestamp.
    make_ibus(frame, us);
    bool got = false;
    for (int i = 0; i < IBUS_FRAME_LEN; i++) {
        got |= ibus_parser_feed(&p, frame[i], t + (uint32_t)(i / 4) * 347, &f);
    }
    t += 7000;
    CHECK(got);

    // The microsecond timer wraps inside a frame.
    t = 0xFFFFFF00u;
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f));

    // A used channel outside the servo range is failsafe: 0 would mean full reverse.
    us[1] = 0;
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && f.failsafe);
    us[1] = 799;
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && f.failsafe);
    us[1] = 2201;
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && f.failsafe);
    us[1] = 900;    // -120 % end point
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && !f.failsafe);
    us[1] = 1500;

    // An unused channel may hold anything; a used channel that iBUS does not carry may not.
    us[7] = 0;
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && !f.failsafe);
    us[7] = 1500;
    make_ibus(frame, us);
    ibus_parser_init(&p, 1u << 14);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && f.failsafe);

    // Upper bits: channels 15..18 (here channel 15 = 1500 = 0x5DC) do not disturb the others.
    ibus_parser_init(&p, 0x0007);
    make_ibus(frame, us);
    frame[3] |= 0xC0;
    frame[5] |= 0xD0;
    frame[7] |= 0x50;
    ibus_set_checksum(frame);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && !f.failsafe);
    CHECK(f.us[0] == 1000 && f.us[1] == 1500 && f.us[2] == 1500);
    // Upper bits that are no channel value: failsafe, in either slot ArduPilot looks at.
    for (int slot = 3; slot <= 9; slot += 6) {
        make_ibus(frame, us);
        frame[slot] |= 0xF0;
        ibus_set_checksum(frame);
        CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && f.failsafe);
    }
    // The flag clears with the next normal frame.
    make_ibus(frame, us);
    CHECK(feed_ibus(&p, frame, IBUS_FRAME_LEN, &t, &f) && !f.failsafe);
}

static void test_mixer(void) {
    CHECK(mixer_us_to_cmd(1500, 25) == 0);
    CHECK(mixer_us_to_cmd(1525, 25) == 0);
    CHECK(mixer_us_to_cmd(1475, 25) == 0);
    CHECK(mixer_us_to_cmd(2000, 25) == 1000);
    CHECK(mixer_us_to_cmd(1000, 25) == -1000);
    CHECK(mixer_us_to_cmd(2012, 25) == 1000);
    CHECK(mixer_us_to_cmd(900, 25) == -1000);
    CHECK(mixer_us_to_cmd(1762, 25) == 498);
    CHECK(mixer_us_to_cmd(1527, 25) > 0 && mixer_us_to_cmd(1527, 25) < 10);

    int16_t l, r;
    mixer_tank(500, 0, &l, &r);
    CHECK(l == 500 && r == 500);
    mixer_tank(0, 400, &l, &r);
    CHECK(l == 400 && r == -400);
    mixer_tank(1000, 1000, &l, &r);
    CHECK(l == 1000 && r == 0);
    mixer_tank(1000, 500, &l, &r);
    CHECK(l == 1000 && r == 333);
    mixer_tank(-1000, -1000, &l, &r);
    CHECK(l == -1000 && r == 0);
}

static void test_arming(void) {
    arming_t a;
    arming_input_t in = {.link_ok = false, .sticks_neutral = true, .arm_switch = true};
    arming_init(&a, 500, 0);    // resume disabled: every reconnect needs neutral

    CHECK(arming_update(&a, &in, 0) == ARM_NO_LINK);
    CHECK(!arming_motors_enabled(&a));

    // Link up with sticks neutral: arms only after the hold time.
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 1000) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 1499) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 1500) == ARM_ARMED);
    CHECK(arming_motors_enabled(&a));

    // Sticks moved while armed: stays armed.
    in.sticks_neutral = false;
    CHECK(arming_update(&a, &in, 1600) == ARM_ARMED);

    // Link lost while driving: disarm immediately.
    in.link_ok = false;
    CHECK(arming_update(&a, &in, 1700) == ARM_NO_LINK);

    // Link back with stick still held: must not arm.
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 1800) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 5000) == ARM_WAIT_NEUTRAL);

    // Stick released, but a brief deflection restarts the hold timer.
    in.sticks_neutral = true;
    CHECK(arming_update(&a, &in, 5100) == ARM_WAIT_NEUTRAL);
    in.sticks_neutral = false;
    CHECK(arming_update(&a, &in, 5400) == ARM_WAIT_NEUTRAL);
    in.sticks_neutral = true;
    CHECK(arming_update(&a, &in, 5500) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 5999) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 6000) == ARM_ARMED);

    // Arm switch off disarms; switching back on needs neutral again.
    in.arm_switch = false;
    CHECK(arming_update(&a, &in, 6100) == ARM_SWITCH_OFF);
    in.arm_switch = true;
    in.sticks_neutral = false;
    CHECK(arming_update(&a, &in, 6200) == ARM_WAIT_NEUTRAL);
    in.sticks_neutral = true;
    CHECK(arming_update(&a, &in, 6300) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 6800) == ARM_ARMED);

    // Repeated values: the timer runs on, but only a new neutral frame arms.
    arming_init(&a, 500, 0);
    CHECK(arming_update(&a, &in, 0) == ARM_WAIT_NEUTRAL);
    in.held = true;
    CHECK(arming_update(&a, &in, 100) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 900) == ARM_WAIT_NEUTRAL);
    in.held = false;
    CHECK(arming_update(&a, &in, 901) == ARM_ARMED);
    in.held = true;     // while armed it changes nothing
    CHECK(arming_update(&a, &in, 910) == ARM_ARMED);
    in.held = false;

    // millis() wrap-around during the hold.
    arming_init(&a, 500, 0);
    CHECK(arming_update(&a, &in, 0xFFFFFF00u) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 0x000000F0u) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 0x00000100u) == ARM_ARMED);
}

static void arm_now(arming_t *a, arming_input_t *in, uint32_t t) {
    in->link_ok = true;
    in->arm_switch = true;
    in->sticks_neutral = true;
    arming_update(a, in, t);
    arming_update(a, in, t + 500);
}

static void test_arming_resume(void) {
    arming_t a;
    arming_input_t in = {0};
    arming_init(&a, 500, 1000);

    // Never armed: a link that comes up with the stick held must not arm.
    in.link_ok = true;
    in.arm_switch = true;
    CHECK(arming_update(&a, &in, 0) == ARM_WAIT_NEUTRAL);
    in.link_ok = false;
    arming_update(&a, &in, 100);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 200) == ARM_WAIT_NEUTRAL);

    // Short dropout while driving: brake during the dropout, re-arm at once with the stick held.
    arm_now(&a, &in, 1000);
    CHECK(a.state == ARM_ARMED);
    in.sticks_neutral = false;
    in.link_ok = false;
    CHECK(arming_update(&a, &in, 2000) == ARM_NO_LINK);
    CHECK(arming_update(&a, &in, 2300) == ARM_NO_LINK);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 2999) == ARM_ARMED);

    // Several dropouts in a row each resume.
    in.link_ok = false;
    arming_update(&a, &in, 3000);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 3100) == ARM_ARMED);
    in.link_ok = false;
    arming_update(&a, &in, 3200);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 3300) == ARM_ARMED);

    // Long outage (transmitter off and on): needs neutral again.
    in.link_ok = false;
    arming_update(&a, &in, 4000);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 5000) == ARM_WAIT_NEUTRAL);
    // ... and the expired resume does not fire later either.
    in.link_ok = false;
    arming_update(&a, &in, 5100);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 5200) == ARM_WAIT_NEUTRAL);

    // The window starts at the last good frame, not when the timeout noticed the loss.
    arm_now(&a, &in, 6000);
    in.sticks_neutral = false;
    in.link_ok = false;
    in.link_age_ms = 61;
    arming_update(&a, &in, 7061);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 7999) == ARM_ARMED);
    in.link_ok = false;
    arming_update(&a, &in, 8061);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 9000) == ARM_WAIT_NEUTRAL);
    in.link_age_ms = 0;

    // A resume that expired stays expired when the millisecond counter wraps (49.7 days).
    arm_now(&a, &in, 9500);
    in.sticks_neutral = false;
    in.link_ok = false;
    arming_update(&a, &in, 10100);
    arming_update(&a, &in, 11100);
    arming_update(&a, &in, 0x80000000u);
    arming_update(&a, &in, 10050);      // one wrap later
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 10200) == ARM_WAIT_NEUTRAL);
    in.link_ok = false;
    arming_update(&a, &in, 10300);

    // Arm switch turned off during a dropout: no resume.
    arm_now(&a, &in, 16000);
    CHECK(a.state == ARM_ARMED);
    in.sticks_neutral = false;
    in.link_ok = false;
    arming_update(&a, &in, 17000);
    in.link_ok = true;
    in.arm_switch = false;
    CHECK(arming_update(&a, &in, 17100) == ARM_SWITCH_OFF);
    in.arm_switch = true;
    CHECK(arming_update(&a, &in, 17200) == ARM_WAIT_NEUTRAL);

    // Battery missing: stops at once, no resume, never arms while it lasts, then needs neutral.
    arm_now(&a, &in, 18000);
    CHECK(a.state == ARM_ARMED);
    in.disarm = true;
    CHECK(arming_update(&a, &in, 19000) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 20000) == ARM_WAIT_NEUTRAL);
    in.disarm = false;
    CHECK(arming_update(&a, &in, 20100) == ARM_WAIT_NEUTRAL);
    CHECK(arming_update(&a, &in, 20600) == ARM_ARMED);
    // ... also when it happens during a dropout.
    in.sticks_neutral = false;
    in.link_ok = false;
    arming_update(&a, &in, 21000);
    in.disarm = true;
    arming_update(&a, &in, 21100);
    in.disarm = false;
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 21200) == ARM_WAIT_NEUTRAL);

    // Resume window across millis() wrap-around.
    arm_now(&a, &in, 0xFFFFF000u);
    CHECK(a.state == ARM_ARMED);
    in.sticks_neutral = false;
    in.link_ok = false;
    arming_update(&a, &in, 0xFFFFFF00u);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 0x00000100u) == ARM_ARMED);
}

static void test_crsf_battery(void) {
    // Worked out by hand: 7.43 V rounds to 74 = 0x004A, 1.26 A to 13 = 0x000D.
    static const uint8_t want[11] = {0xC8, 10, 0x08, 0x00, 0x4A, 0x00, 0x0D, 0, 0, 0, 0};
    uint8_t f[CRSF_BATTERY_FRAME_LEN];
    crsf_battery_frame(f, 7430, 1260);
    CHECK(memcmp(f, want, sizeof(want)) == 0);
    CHECK(crsf_crc8(&f[2], 10) == 0);       // a CRC over data plus its CRC is zero
    crsf_battery_frame(f, 25600, 0);
    CHECK(f[3] == 0x01 && f[4] == 0x00);    // big-endian

    // Our own parser accepts the frame and does not take it for channels.
    crsf_parser_t p;
    rc_frame_t out;
    uint32_t t = 0;
    crsf_parser_init(&p);
    CHECK(feed_crsf(&p, f, sizeof(f), &t, &out) == CRSF_NONE);
    CHECK(p.frames == 1 && p.errors == 0);
}

// --- orientation filter ---------------------------------------------------------------------
#define IMU_DT (1.0f / 960.0f)

static float tilt_error_deg(const ahrs_t *a, const float acc[3]) {
    float up[3];
    ahrs_up(a, up);
    float cx = up[1] * acc[2] - up[2] * acc[1], cy = up[2] * acc[0] - up[0] * acc[2],
          cz = up[0] * acc[1] - up[1] * acc[0];
    float dot = up[0] * acc[0] + up[1] * acc[1] + up[2] * acc[2];
    return atan2f(sqrtf(cx * cx + cy * cy + cz * cz), dot) * 57.29578f;
}

static float yaw_deg(const ahrs_t *a) {
    const float *q = a->q;
    return atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) *
           57.29578f;
}

static void run_ahrs(ahrs_t *a, float ax, float ay, float az, float gx, float gy, float gz,
                     float seconds) {
    const float acc[3] = {ax, ay, az}, gyro[3] = {gx, gy, gz};
    int n = (int)lroundf(seconds / IMU_DT);
    for (int i = 0; i < n; i++) {
        ahrs_update(a, acc, gyro, IMU_DT);
    }
}

static void test_ahrs_levelling(void) {
    // From any resting position, exactly upside down included, level within the first second.
    static const float rest[][3] = {{0, 0, 1}, {0, 0.7071f, 0.7071f}, {1, 0, 0}, {0, -1, 0},
                                    {0.6f, 0, -0.8f}, {0, 0.05f, -0.99875f}, {0, 0, -1}};
    for (size_t i = 0; i < sizeof(rest) / sizeof(rest[0]); i++) {
        ahrs_t a;
        ahrs_init(&a);
        run_ahrs(&a, rest[i][0], rest[i][1], rest[i][2], 0, 0, 0, 1.0f);
        CHECK(tilt_error_deg(&a, rest[i]) < 2.0f);
        float n = 0;
        for (int k = 0; k < 4; k++) {
            n += a.q[k] * a.q[k];
        }
        CHECK(fabsf(n - 1.0f) < 1e-4f);
    }
    // Known direction: +45 degrees about X puts gravity on +Y and +Z.
    ahrs_t a;
    ahrs_init(&a);
    run_ahrs(&a, 0, 0.7071f, 0.7071f, 0, 0, 0, 3.0f);
    CHECK(fabsf(a.q[0] - 0.9239f) < 0.005f && fabsf(a.q[1] - 0.3827f) < 0.005f);
}

static void test_ahrs_bias(void) {
    ahrs_t a;
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 1.4f, -0.7f, 2.5f, 0.4f);
    CHECK(!a.bias_ok);                      // the first still window is 0.5 s
    run_ahrs(&a, 0, 0, 1, 1.4f, -0.7f, 2.5f, 0.2f);
    CHECK(a.bias_ok && a.still);
    CHECK(fabsf(a.bias_dps[0] - 1.4f) < 0.01f && fabsf(a.bias_dps[1] + 0.7f) < 0.01f &&
          fabsf(a.bias_dps[2] - 2.5f) < 0.01f);
    float yaw = yaw_deg(&a);
    run_ahrs(&a, 0, 0, 1, 1.4f, -0.7f, 2.5f, 20.0f);
    CHECK(fabsf(yaw_deg(&a) - yaw) < 0.2f);  // 50 degrees without the correction
    // The bias moves with temperature: follow it.
    run_ahrs(&a, 0, 0, 1, 1.4f, -0.7f, 3.0f, 10.0f);
    CHECK(fabsf(a.bias_dps[2] - 3.0f) < 0.01f);
    // Real rotation is not bias: neither a steady spin nor a shaking hand.
    run_ahrs(&a, 0, 0, 1, 1.4f, -0.7f, 60.0f, 2.0f);
    CHECK(!a.still && fabsf(a.bias_dps[2] - 3.0f) < 0.01f);
    for (int i = 0; i < 20; i++) {
        run_ahrs(&a, 0, 0, 1, i % 2 ? 8.0f : -5.0f, 0, 3.0f, 0.1f);
    }
    CHECK(!a.still && fabsf(a.bias_dps[0] - 1.4f) < 0.05f);
}

static void test_ahrs_rotation(void) {
    ahrs_t a;
    // Heading: a quarter turn about the vertical axis, right way up.
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 2.0f);
    float yaw = yaw_deg(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 90, 1.0f);
    CHECK(fabsf(yaw_deg(&a) - yaw - 90.0f) < 0.5f);

    // Tilt by gyro alone: 90 degrees about X in 0.1 s while the accelerometer is outside its gate.
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 2.0f);
    run_ahrs(&a, 0, 0, 3, 900, 0, 0, 0.1f);
    const float side[3] = {0, 1, 0};
    CHECK(tilt_error_deg(&a, side) < 1.0f);

    // A sideways 3 g push must not tilt the estimate; at rest gravity pulls a wrong tilt back.
    ahrs_init(&a);
    const float flat[3] = {0, 0, 1};
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 2.0f);
    run_ahrs(&a, 3, 0, 1, 0, 0, 0, 1.0f);
    CHECK(tilt_error_deg(&a, flat) < 0.5f);
    run_ahrs(&a, 0, 0, 0, 200, 0, 0, 0.1f);     // free fall, 20 degrees turned
    CHECK(fabsf(tilt_error_deg(&a, flat) - 20.0f) < 0.5f);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 6.0f);
    CHECK(tilt_error_deg(&a, flat) < 0.5f);
}

// --- accelerometer variant ---------------------------------------------------------------------
static bool run_scale(acc_scale_t *s, float ax, float ay, float az, float gz, int n) {
    const float acc[3] = {ax, ay, az}, gyro[3] = {0, 0, gz};
    bool changed = false;
    for (int i = 0; i < n; i++) {
        changed = acc_scale_update(s, acc, gyro) || changed;
    }
    return changed;
}

static void test_acc_scale(void) {
    acc_scale_t s;
    acc_scale_init(&s);
    CHECK(!run_scale(&s, 0, 0, 1, 0, 1000) && s.scale == 1.0f);          // 32X
    acc_scale_init(&s);
    CHECK(!run_scale(&s, 0, 0, -2, 0, 200) && s.scale == 1.0f);          // too early
    CHECK(run_scale(&s, 0, 0, -2, 0, 100) && s.scale == 0.5f);           // 16X, upside down
    CHECK(!run_scale(&s, 1.414f, 0, 1.414f, 0, 1000) && s.scale == 0.5f);
    CHECK(!run_scale(&s, 0, 0, 3, 0, 1000) && s.scale == 0.5f);          // steady push: no verdict
    // 2 g while moving is no proof: vibration, or a spin.
    acc_scale_init(&s);
    for (int i = 0; i < 1000; i++) {
        run_scale(&s, 0, 0, i % 2 ? 2.15f : 1.85f, 0, 1);
    }
    CHECK(s.scale == 1.0f);
    for (int i = 0; i < 1000; i++) {
        run_scale(&s, 0, 0, 2, i % 2 ? 5.0f : 0.0f, 1);
    }
    CHECK(s.scale == 1.0f);
    CHECK(!run_scale(&s, 0, 0, 2, 200, 1000) && s.scale == 1.0f);        // steady spin
    CHECK(run_scale(&s, 0, 0, 2, 0, 500) && s.scale == 0.5f);            // settles once at rest
}

// --- wrong attitude after a hit ------------------------------------------------------------------
static void test_ahrs_relevel(void) {
    const float flat[3] = {0, 0, 1}, back[3] = {0, 0, -1};
    ahrs_t a;
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 0.9f);
    CHECK(!ahrs_settled(&a));
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 0.2f);
    CHECK(ahrs_settled(&a));
    // Turned over without the gyro seeing it: in doubt at once, right again after a second.
    run_ahrs(&a, 0, 0, -1, 0, 0, 0, 0.05f);
    CHECK(!ahrs_settled(&a));
    run_ahrs(&a, 0, 0, -1, 0, 0, 0, 1.0f);
    CHECK(ahrs_settled(&a) && tilt_error_deg(&a, back) < 8.0f);
    // The same with the sensor on edge, for every direction of "up".
    static const float side[][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, -1}};
    for (size_t i = 0; i < sizeof(side) / sizeof(side[0]); i++) {
        const float *u = side[i], over[3] = {-u[0], -u[1], -u[2]};
        ahrs_init(&a);
        run_ahrs(&a, u[0], u[1], u[2], 0, 0, 0, 2.0f);
        CHECK(ahrs_settled(&a) && tilt_error_deg(&a, u) < 1.0f);
        run_ahrs(&a, over[0], over[1], over[2], 0, 0, 0, 1.5f);
        CHECK(ahrs_settled(&a) && tilt_error_deg(&a, over) < 8.0f);
    }
    // Turned over, and shaken so hard that gravity is hidden: not settled until it is visible.
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 2.0f);
    run_ahrs(&a, 0, 0, -1, 0, 0, 0, 0.16f);
    run_ahrs(&a, 0, 0, -2, 0, 0, 0, 5.0f);
    CHECK(!ahrs_settled(&a));
    run_ahrs(&a, 0, 0, -1, 0, 0, 0, 1.0f);
    CHECK(ahrs_settled(&a) && tilt_error_deg(&a, back) < 8.0f);
    // Turned over again just before re-levelling ends: never settled on the wrong side.
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 2.0f);
    run_ahrs(&a, 0, 0, -1, 0, 0, 0, 0.93f);
    CHECK(!ahrs_settled(&a) && tilt_error_deg(&a, back) < 45.0f);
    bool trusted_wrong = false;
    for (int i = 0; i < 1920; i++) {
        run_ahrs(&a, 0, 0, 1, 0, 0, 0, IMU_DT);
        trusted_wrong = trusted_wrong || (ahrs_settled(&a) && tilt_error_deg(&a, flat) > 46.0f);
    }
    CHECK(!trusted_wrong);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 1.5f);       // the last 45 degrees go at the normal speed
    CHECK(ahrs_settled(&a) && tilt_error_deg(&a, flat) < 8.0f);
    // Hard driving (0.55 g sideways, just inside the 1 g gate) is not a wrong attitude.
    ahrs_init(&a);
    run_ahrs(&a, 0, 0, 1, 0, 0, 0, 1.5f);
    for (int i = 0; i < 40; i++) {
        run_ahrs(&a, i % 2 ? 0.55f : -0.55f, 0, 1, 0, 0, 0, 0.1f);
        CHECK(ahrs_settled(&a));
    }
    CHECK(tilt_error_deg(&a, flat) < 10.0f);
}

// --- auto-invert and gyro steering ---------------------------------------------------------------
static const assist_cfg_t acfg = {.auto_invert = true, .flip_s = 0.1f, .max_dps = 720.0f,
                                  .ff = 0.5f, .kp = 1.0f, .kh = 20.0f};

static assist_in_t assist_input(float up, float yaw, int16_t thr, int16_t steer) {
    return (assist_in_t){.attitude_ok = true, .up = up, .yaw_dps = yaw, .armed = true,
                         .gyro_on = true, .throttle = thr, .steer = steer};
}

static void run_assist(assist_t *a, assist_in_t in, int ms) {
    for (int i = 0; i < ms; i++) {
        assist_update(a, &acfg, &in, 0.001f);
    }
}

static void test_auto_invert(void) {
    assist_t a;
    assist_init(&a);
    run_assist(&a, assist_input(1, 0, 500, 0), 200);
    CHECK(!a.inverted && a.throttle == 500 && a.steer == 0);
    run_assist(&a, assist_input(-1, 0, 500, 200), 90);
    CHECK(!a.inverted && a.throttle == 500);
    run_assist(&a, assist_input(1, 0, 500, 200), 5);        // a short bounce starts the time again
    run_assist(&a, assist_input(-1, 0, 500, 200), 90);
    CHECK(!a.inverted);
    run_assist(&a, assist_input(-1, 0, 500, 200), 15);
    CHECK(a.inverted && a.throttle == -500 && a.steer == 200);
    run_assist(&a, assist_input(0, 0, 500, 0), 1000);       // on its side: as before
    CHECK(a.inverted);
    assist_in_t in = assist_input(1, 0, 500, 0);
    in.attitude_ok = false;                                 // no trusted attitude: as before
    run_assist(&a, in, 1000);
    CHECK(a.inverted && a.throttle == -500);
    run_assist(&a, assist_input(1, 0, 1000, 0), 110);
    CHECK(!a.inverted && a.throttle == 1000);

    assist_cfg_t off = acfg;
    off.auto_invert = false;
    in = assist_input(-1, 0, 500, 0);
    for (int i = 0; i < 200; i++) {
        assist_update(&a, &off, &in, 0.001f);
    }
    CHECK(a.inverted && a.throttle == 500);
}

static void test_gyro_direction_check(void) {
    assist_t a;
    assist_init(&a);
    // Not proven: plain steering, whatever the gyro says.
    run_assist(&a, assist_input(1, 300, 500, 0), 1000);
    CHECK(a.gyro == ASSIST_GYRO_CHECKING && a.steer == 0);
    // Right turn = clockwise = negative about the top axis.
    run_assist(&a, assist_input(1, -300, 0, 500), 200);
    CHECK(a.gyro == ASSIST_GYRO_CHECKING && a.steer == 500);
    run_assist(&a, assist_input(1, -300, 0, 500), 100);
    CHECK(a.gyro == ASSIST_GYRO_READY);
    // Centred sticks: nothing, even while something turns the robot.
    run_assist(&a, assist_input(1, 400, 0, 0), 500);
    CHECK(a.steer == 0 && a.throttle == 0);
    // Not armed: nothing.
    assist_in_t in = assist_input(1, 400, 500, 0);
    in.armed = false;
    run_assist(&a, in, 10);
    CHECK(a.steer == 0);
    // Correction pushes against the turn: turning left (positive) needs right (positive).
    run_assist(&a, assist_input(1, 100, 500, 0), 1);
    CHECK(a.steer == 100);
    run_assist(&a, assist_input(1, -100, 500, 0), 1);
    CHECK(a.steer == -100);
    // Lost attitude or lying on its side: plain steering.
    run_assist(&a, assist_input(0.2f, 100, 500, 50), 1);
    CHECK(a.steer == 50);
    in = assist_input(1, 100, 500, 50);
    in.attitude_ok = false;
    run_assist(&a, in, 1);
    CHECK(a.steer == 50);
    // The robot spins against full correction (sign of the attitude is wrong): hands back.
    int ms = 0;
    in = assist_input(1, 900, 500, 0);
    while (a.gyro == ASSIST_GYRO_READY && ms < 2000) {
        run_assist(&a, in, 1);
        ms++;
    }
    CHECK(ms <= 310);
    run_assist(&a, in, 5);
    CHECK(a.steer == 0);

    // Wired the wrong way round: never takes over, and says so.
    assist_init(&a);
    run_assist(&a, assist_input(1, 300, 0, 500), 1000);
    CHECK(a.gyro == ASSIST_GYRO_WRONG_WAY && a.steer == 500);
    // Upside down the same rate about the top axis is a right turn.
    assist_init(&a);
    run_assist(&a, assist_input(-1, 300, 0, 500), 100);     // follows the flip first
    run_assist(&a, assist_input(-1, 300, 0, 500), 260);
    CHECK(a.inverted && a.gyro == ASSIST_GYRO_READY);
}

static void test_heading_hold(void) {
    assist_t a;
    assist_init(&a);
    run_assist(&a, assist_input(1, -300, 0, 500), 300);
    CHECK(a.gyro == ASSIST_GYRO_READY);
    // Stick released while still turning: brakes the turn, stores no heading error from it.
    run_assist(&a, assist_input(1, -300, 500, 0), 50);
    CHECK(a.steer == -300);
    run_assist(&a, assist_input(1, 0, 500, 0), 10);
    CHECK(a.steer == 0);
    // 10 degrees to the left, then no more rate: steers right by kh * 10.
    run_assist(&a, assist_input(1, 100, 500, 0), 100);
    run_assist(&a, assist_input(1, 0, 500, 0), 1);
    CHECK(a.steer >= 195 && a.steer <= 205);
    // A large knock is limited, not wound up.
    run_assist(&a, assist_input(1, 200, 500, 0), 150);
    run_assist(&a, assist_input(1, 200, 500, 0), 100);
    run_assist(&a, assist_input(1, 0, 500, 0), 1);
    CHECK(a.steer == 500);
    run_assist(&a, assist_input(1, -200, 500, 0), 50);      // 10 degrees back
    run_assist(&a, assist_input(1, 0, 500, 0), 1);
    CHECK(a.steer >= 295 && a.steer <= 305);
    // Pinned while steering right, then the stick jumps to the left: no push to the right.
    run_assist(&a, assist_input(1, 0, 500, 1000), 100);
    CHECK(a.steer == 1000);
    run_assist(&a, assist_input(1, 0, 500, -200), 1);
    CHECK(a.steer < 0);
    // Full stick at the full rate leaves only the direct share.
    run_assist(&a, assist_input(1, 0, 0, 0), 1);
    run_assist(&a, assist_input(1, -720, 0, 1000), 20);
    CHECK(a.steer >= 499 && a.steer <= 501);
}

int main(void) {
    test_unpack_and_scale();
    test_sbus();
    test_crsf();
    test_crsf_battery();
    test_ibus();
    test_mixer();
    test_arming();
    test_arming_resume();
    test_ahrs_levelling();
    test_ahrs_bias();
    test_ahrs_rotation();
    test_ahrs_relevel();
    test_auto_invert();
    test_gyro_direction_check();
    test_heading_hold();
    test_acc_scale();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
