// SPDX-License-Identifier: GPL-3.0-or-later
// Host unit tests for the portable code in src/core (no Pico SDK needed).
// Run: make -C firmware/test

#include <stdio.h>
#include <string.h>

#include "arming.h"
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

    // Arm switch turned off during a dropout: no resume.
    arm_now(&a, &in, 6000);
    CHECK(a.state == ARM_ARMED);
    in.sticks_neutral = false;
    in.link_ok = false;
    arming_update(&a, &in, 7000);
    in.link_ok = true;
    in.arm_switch = false;
    CHECK(arming_update(&a, &in, 7100) == ARM_SWITCH_OFF);
    in.arm_switch = true;
    CHECK(arming_update(&a, &in, 7200) == ARM_WAIT_NEUTRAL);

    // Resume window across millis() wrap-around.
    arm_now(&a, &in, 0xFFFFF000u);
    CHECK(a.state == ARM_ARMED);
    in.sticks_neutral = false;
    in.link_ok = false;
    arming_update(&a, &in, 0xFFFFFF00u);
    in.link_ok = true;
    CHECK(arming_update(&a, &in, 0x00000100u) == ARM_ARMED);
}

int main(void) {
    test_unpack_and_scale();
    test_sbus();
    test_crsf();
    test_ibus();
    test_mixer();
    test_arming();
    test_arming_resume();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
