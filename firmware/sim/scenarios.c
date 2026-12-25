// SPDX-License-Identifier: GPL-3.0-or-later
// Scenarios run against the unmodified firmware (one binary per mode and
// receiver protocol, see the Makefile). Each scenario runs in its own process.
// They follow BRINGUP.md: what is checked here on the model is checked again
// on the real board there.

#define _GNU_SOURCE
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "sim.h"

// The firmware sources are built with printf and main redirected; not this file.
#undef printf
#undef main

#include "../src/config.h"
#include "../src/motor.h"
#include "../src/pins.h"

#define IS_DRIVE (HYPERION_MODE == HYPERION_MODE_DRIVE || HYPERION_MODE == HYPERION_MODE_FAILSAFE)

int firmware_main(void);
static void fw(void) { firmware_main(); }

#pragma GCC diagnostic ignored "-Wunused-function"   // each build uses a subset of the helpers

// --- checks -------------------------------------------------------------------------
static int failures;
static void check(bool ok, const char *file, int line, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));
static void check(bool ok, const char *file, int line, const char *fmt, ...) {
    if (ok) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "  FAIL %s:%d at %.3f ms: ", file, line, sim_now_ms());
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
    failures++;
}
#define EXPECT(cond, ...) check((cond), __FILE__, __LINE__, __VA_ARGS__)

static double ms_of(uint64_t tk) { return (double)tk / (double)MS(1); }

static bool near(int a, int b, int tol) { return abs(a - b) <= tol; }

static void expect_bridge(int m, int fwd, int rev, int brake, int coast, const char *what,
                          int line) {
    bridge_t b = sim_bridge(m);
    check(near(b.fwd, fwd, 2) && near(b.rev, rev, 2) && near(b.brake, brake, 2) &&
              near(b.coast, coast, 2),
          __FILE__, line, "%s: motor %c is fwd %u rev %u brake %u coast %u, expected %d %d %d %d",
          what, 'A' + m, b.fwd, b.rev, b.brake, b.coast, fwd, rev, brake, coast);
}
#define BRIDGE(m, f, r, b, c, what) expect_bridge(m, f, r, b, c, what, __LINE__)
#define VBAT_FROM_USB_MV 4950   // measured on board 1

// First time at or after `from` when both bridges are fully in the given state. 0 = never.
static uint64_t both_bridges(uint64_t from, bool brake) {
    const bridge_ev_t *ev;
    size_t n = sim_bridge_trace(&ev);
    bridge_t cur[2] = {{0, 0, 0, 1000}, {0, 0, 0, 1000}};
    for (size_t i = 0; i <= n; i++) {
        uint64_t until = i < n ? ev[i].tk : UINT64_MAX;
        bool ok = brake ? cur[0].brake == 1000 && cur[1].brake == 1000
                        : cur[0].coast == 1000 && cur[1].coast == 1000;
        if (ok && until > from) {
            uint64_t since = i ? ev[i - 1].tk : 0;
            return since > from ? since : from;
        }
        if (i < n) {
            cur[ev[i].motor] = ev[i].b;
        }
    }
    return 0;
}

// True if either motor was driven (any forward or reverse time) in [from, to).
static bool driven_between(uint64_t from, uint64_t to) {
    const bridge_ev_t *ev;
    size_t n = sim_bridge_trace(&ev);
    bridge_t cur[2] = {{0, 0, 0, 1000}, {0, 0, 0, 1000}};
    for (size_t i = 0; i <= n; i++) {
        uint64_t until = i < n ? ev[i].tk : UINT64_MAX;
        uint64_t since = i ? ev[i - 1].tk : 0;
        bool on = cur[0].fwd || cur[0].rev || cur[1].fwd || cur[1].rev;
        if (on && until > from && since < to) {
            return true;
        }
        if (i < n) {
            cur[ev[i].motor] = ev[i].b;
        }
    }
    return false;
}

static bool armed_now(void) {
    // ARMED with neutral sticks coasts; disarmed brakes (MOTOR_DISARMED_BRAKE = 1).
    bridge_t a = sim_bridge(0), b = sim_bridge(1);
    return a.brake != 1000 || b.brake != 1000;
}

// --- receiver model -------------------------------------------------------------------
typedef enum {
    FS_NO_PULSES,   // output stops when the radio link is lost
    FS_FLAG,        // output continues: SBUS failsafe flag / CRSF link quality 0 /
                    // iBUS (no flag) arm channel at its failsafe value, the rest held
    FS_LOST,        // output continues with the last values and the SBUS frame-lost flag only
    FS_HOLD,        // output continues with the last values and no flag (worst case)
} rx_fs_t;

static struct {
    bool powered, tx_on;
    bool cut[2];            // PWM: channel wire broken
    rx_fs_t fs;
    uint16_t ch[16];
    uint32_t period_us;
    double baud_scale;
    uint64_t last_end;      // end of the last frame sent with the link up (PWM: of the CH1 pulse)
    uint64_t first_end;
    uint64_t tick;          // start of the last frame
    uint64_t ch_end[2];     // PWM: end of the last pulse on each channel
    uint32_t frames;
    int flags;              // SBUS: flag byte sent instead of the normal one, -1 = normal
    uint32_t break_at_us;   // PWM: 20 us contact break this far into the next CH2 pulse, 0 = none
} rx = {.period_us = 9000, .baud_scale = 1.0, .flags = -1};

static uint16_t us_to_raw(uint16_t us) {
    return (uint16_t)lround(((double)us - 880.0) * 8.0 / 5.0);
}

static void pack11(const uint16_t *us, uint8_t *dst) {
    uint32_t bits = 0;
    int nbits = 0;
    for (int i = 0; i < 16; i++) {
        bits |= (uint32_t)(us_to_raw(us[i]) & 0x7FF) << nbits;
        nbits += 11;
        while (nbits >= 8) {
            *dst++ = (uint8_t)bits;
            bits >>= 8;
            nbits -= 8;
        }
    }
}

__attribute__((unused)) static uint8_t crc8_dvb_s2(const uint8_t *d, size_t n) {
    uint8_t crc = 0;
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0xD5 : 0));
        }
    }
    return crc;
}

__attribute__((unused)) static void make_ibus(uint8_t *f, const uint16_t *us) {
    uint16_t sum = 0xFFFF;
    f[0] = 0x20;
    f[1] = 0x40;
    for (int i = 0; i < 14; i++) {
        f[2 + 2 * i] = (uint8_t)us[i];
        f[3 + 2 * i] = (uint8_t)(us[i] >> 8);
    }
    for (int i = 0; i < 30; i++) {
        sum = (uint16_t)(sum - f[i]);
    }
    f[30] = (uint8_t)sum;
    f[31] = (uint8_t)(sum >> 8);
}

static uint64_t rx_send(uint64_t t, bool link) {
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
    uint8_t f[25] = {0x0F};
    pack11(rx.ch, &f[1]);
    f[23] = link ? 0x00 : (rx.fs == FS_FLAG ? 0x0C : rx.fs == FS_LOST ? 0x04 : 0x00);
    if (rx.flags >= 0) {
        f[23] = (uint8_t)rx.flags;
    }
    f[24] = 0x00;
    return sim_line_uart(PIN_RC_RX, t, f, sizeof(f), 100000.0 * rx.baud_scale, true, 2, true);
#elif RC_PROTOCOL == RC_PROTOCOL_CRSF
    // ELRS sends link statistics next to the channel frames.
    uint8_t ls[14] = {0xC8, 12, 0x14, 60, 60, (uint8_t)(link || rx.fs == FS_HOLD ? 100 : 0),
                     10, 0, 4, 0, 60, 100, 10};
    ls[13] = crc8_dvb_s2(&ls[2], 11);
    uint8_t f[26] = {0xC8, 24, 0x16};
    pack11(rx.ch, &f[3]);
    f[25] = crc8_dvb_s2(&f[2], 23);
    double baud = 420000.0 * rx.baud_scale;
    if (rx.frames % 10 == 0 || !link) {
        t = sim_uart_rx(t, ls, sizeof(ls), baud);
        if (!link && rx.fs == FS_NO_PULSES) {
            return t;       // ELRS: channel frames stop, link statistics show LQ 0
        }
    }
    return sim_uart_rx(t, f, sizeof(f), baud);
#elif RC_PROTOCOL == RC_PROTOCOL_IBUS
    uint16_t us[16];
    memcpy(us, rx.ch, sizeof(us));
#if RC_CH_ARM >= 0
    if (!link && rx.fs == FS_FLAG) {
        us[RC_CH_ARM] = 1000;
    }
#endif
    uint8_t f[32];
    make_ibus(f, us);
    return sim_uart_rx(t, f, sizeof(f), 115200.0 * rx.baud_scale);
#else
    // Two servo outputs, one pulse after the other, like most PWM receivers.
    (void)link;
    static const uint32_t pin[2] = {PIN_RC_RX, PIN_RC_TX};
    uint64_t end = t;
    for (int i = 0; i < 2; i++) {
        if (!rx.cut[i]) {
            sim_line(pin[i], t, LINE_HIGH);
            if (i == 1 && rx.break_at_us) {
                sim_line(pin[i], t + US(rx.break_at_us), LINE_LOW);
                sim_line(pin[i], t + US(rx.break_at_us + 20), LINE_HIGH);
                rx.break_at_us = 0;
            }
            sim_line(pin[i], t + US(rx.ch[i]), LINE_LOW);
            rx.ch_end[i] = t + US(rx.ch[i]);
            if (i == 0) {
                end = t + US(rx.ch[i]);
            }
        }
        t += US(rx.ch[i]) + US(50);
    }
    return end;
#endif
}

static void rx_tick(void *arg) {
    (void)arg;
    if (!rx.powered) {
        return;
    }
    uint64_t t = sim_now();
    rx.tick = t;
    bool silent = !rx.tx_on && rx.fs == FS_NO_PULSES && RC_PROTOCOL != RC_PROTOCOL_CRSF;
    if (!silent) {
        uint64_t end = rx_send(t, rx.tx_on);
        if (rx.tx_on) {
            rx.last_end = end;
            if (!rx.first_end) {
                rx.first_end = end;
            }
        }
        rx.frames++;
    }
    sim_at(t + US(rx.period_us), rx_tick, NULL);
}

static void rx_lines(int level) {
    if (RC_PROTOCOL == RC_PROTOCOL_CRSF || RC_PROTOCOL == RC_PROTOCOL_IBUS) {
        return;     // CRSF and iBUS bytes go straight to the UART model
    }
    sim_line(PIN_RC_RX, sim_now(), level);
    if (RC_PROTOCOL == RC_PROTOCOL_PWM) {
        sim_line(PIN_RC_TX, sim_now(), level);
    }
}

// Plug the receiver in (idle line driven) or pull its wires (pads float).
static void rx_power(bool on) {
    bool was = rx.powered;
    rx.powered = on;
    rx_lines(on ? LINE_LOW : LINE_HIZ);
    if (on && !was) {
        sim_at(sim_now() + US(200), rx_tick, NULL);
    }
}

static bool gyro_switch __attribute__((unused));     // RC_CH_GYRO
#define HAVE_GYRO (GYRO_STEER == 2 || (GYRO_STEER == 1 && RC_PROTOCOL != RC_PROTOCOL_PWM))

static void sticks(uint16_t steer, uint16_t throttle, uint16_t weapon) {
    for (int i = 0; i < 16; i++) {
        rx.ch[i] = 1500;
    }
    rx.ch[RC_CH_STEER] = steer;
    rx.ch[RC_CH_THROTTLE] = throttle;
#if RC_PROTOCOL != RC_PROTOCOL_PWM
    rx.ch[RC_CH_WEAPON] = weapon;
#if RC_CH_ARM >= 0
    rx.ch[RC_CH_ARM] = 2000;
#endif
#if GYRO_STEER == 1
    rx.ch[RC_CH_GYRO] = gyro_switch ? 2000 : 1000;
#endif
#else
    (void)weapon;
#endif
}

// --- robot model: two wheels, a body that turns, and what the IMU on it measures ----------------
// Robot axes: x forward, y left, z out of the top. Assumed values, not measured on a robot.
#ifndef BOT_YAW_DPS
#define BOT_YAW_DPS     1500.0  // both wheels at full speed in opposite directions
#endif
#define BOT_SPEED_MS    1.5     // both wheels at full speed forward
#ifndef BOT_TAU_S
#define BOT_TAU_S       0.08    // driven or braked
#endif
#define BOT_COAST_TAU_S 0.30

static struct {
    double wheel[2];        // left, right: -1..1, positive = forward with the robot upright
    double right_gain;      // the right motor is this much weaker
    bool swapped;           // left and right motor connected the wrong way round
    double roll, roll_dps;  // degrees; 180 = upside down
    double push_dps;        // something turns the robot, clockwise from above
    double turn_dps;        // clockwise from above
    double heading;         // clockwise from above, degrees
    double speed;           // along the robot's nose, m/s
    double top_dps;         // largest |turn_dps| since it was cleared
} bot = {.right_gain = 1.0};

static double bot_noise(double amplitude) {
    static uint32_t r = 1;
    r = r * 1664525u + 1013904223u;
    return amplitude * ((double)(r >> 8) / 8388608.0 - 1.0);
}

static void bot_imu(double acc_x_g, double yaw_dps) {
    double a = bot.roll * M_PI / 180.0;
    double acc[3] = {acc_x_g * 1000.0, 1000.0 * sin(a), 1000.0 * cos(a)};
    double shake = fabs(bot.speed) > 0.05 || fabs(bot.turn_dps) > 20 ? 5.0 : 0.05;
    double gyro[3] = {bot.roll_dps + bot_noise(shake), bot_noise(shake), yaw_dps + bot_noise(shake)};
    // Mounting: sensor axis `up` lies along the robot's z axis, the others follow in order.
    const int up = abs(IMU_UP_AXIS) - 1;
    const double sign = IMU_UP_AXIS > 0 ? 1.0 : -1.0;
    sim_imu.acc_mg[up] = sign * acc[2];
    sim_imu.acc_mg[(up + 1) % 3] = acc[0];
    sim_imu.acc_mg[(up + 2) % 3] = sign * acc[1];
    sim_imu.gyro_dps[up] = sign * gyro[2];
    sim_imu.gyro_dps[(up + 1) % 3] = gyro[0];
    sim_imu.gyro_dps[(up + 2) % 3] = sign * gyro[1];
}

static void bot_tick(void *arg) {
    (void)arg;
    const double dt = 0.001;
    for (int side = 0; side < 2; side++) {
        bool left = (side == 0) != bot.swapped;
        bridge_t b = sim_bridge(left == (MOTOR_LEFT == 0) ? 0 : 1);
        double u = (b.fwd - b.rev) / 1000.0 * (side == 1 ? bot.right_gain : 1.0);
        bot.wheel[side] += (u - bot.wheel[side]) * dt / (b.coast == 1000 ? BOT_COAST_TAU_S : BOT_TAU_S);
    }
    bot.roll += bot.roll_dps * dt;
    double c = cos(bot.roll * M_PI / 180.0);
    // Upside down the ground touches the other side of the wheels, so each side of the robot
    // moves the other way. On its side no wheel drives it.
    double grip = c > 0.5 ? 1.0 : c < -0.5 ? -1.0 : 0.0;
    double vl = grip * bot.wheel[0], vr = grip * bot.wheel[1];
    double speed = (vl + vr) / 2.0 * BOT_SPEED_MS;
    double yaw = (vr - vl) / 2.0 * BOT_YAW_DPS;         // about the robot's top axis
    double from_above = c >= 0 ? 1.0 : -1.0;
    yaw -= from_above * bot.push_dps;
    bot.turn_dps = -from_above * yaw;
    bot.heading += bot.turn_dps * dt;
    bot.top_dps = fmax(bot.top_dps, fabs(bot.turn_dps));
    double acc_x = (speed - bot.speed) / dt / 9.81;
    bot.speed = speed;
    bot_imu(acc_x, yaw);
    sim_at(sim_now() + MS(1), bot_tick, NULL);
}

static void start(bool tx_on) {
#if IS_DRIVE
    bot_imu(0, 0);
#endif
    rx.period_us = RC_PROTOCOL == RC_PROTOCOL_SBUS ? 9000 : RC_PROTOCOL == RC_PROTOCOL_CRSF ? 4000
                 : RC_PROTOCOL == RC_PROTOCOL_IBUS ? 7000 : 20000;
    sticks(1500, 1500, 1000);
    rx.tx_on = tx_on;
    sim_boot(fw);
    rx_power(true);
}

// Boot with the transmitter on and neutral sticks, and wait until the robot has armed.
static void boot_armed(void) {
    start(true);
    sim_run_ms(700);
    EXPECT(armed_now(), "not armed 700 ms after power-up with neutral sticks");
}

#define HAVE_WEAPON (RC_PROTOCOL != RC_PROTOCOL_PWM)
#define FRAME_MS ((double)rx.period_us / 1000.0)

#if IS_DRIVE
// --- BRINGUP 11.1: transmitter off at power-up ------------------------------------------
static void s_boot_no_transmitter(void) {
    start(false);
    sim_run_ms(2000);
    EXPECT(!driven_between(0, sim_now()), "a motor was driven with no transmitter");
    BRIDGE(0, 0, 0, 1000, 0, "disarmed");
    BRIDGE(1, 0, 0, 1000, 0, "disarmed");
    for (int i = 0; i < 4; i++) {
        EXPECT(sim_servo(i).pulse_us == 0, "PWM%d sends pulses while disarmed", i + 1);
    }
    uint64_t t_brake = both_bridges(0, true);
    EXPECT(t_brake && ms_of(t_brake) < 5.0, "bridges brake %.2f ms after reset, expected < 5 ms",
           ms_of(t_brake));
    // NO_LINK: the green LED blinks at 5 Hz.
    int toggles = 0;
    bool led = sim_led();
    for (int i = 0; i < 1000; i++) {
        sim_run_ms(1);
        toggles += sim_led() != led;
        led = sim_led();
    }
    EXPECT(toggles >= 9 && toggles <= 11, "LED toggled %d times in 1 s, expected 10 (5 Hz)", toggles);
}

// --- no receiver connected at all: the pad pulls must give an idle line -----------------
static void s_no_receiver(void) {
    sim_boot(fw);
    sim_run_ms(1500);
    EXPECT(!driven_between(0, sim_now()), "a motor was driven with no receiver");
    BRIDGE(0, 0, 0, 1000, 0, "no receiver");
    const char *line = NULL;
    EXPECT(sim_log_find("frames 0 err 0", MS(1000), &line),
           "floating receiver pad produced frames or errors");
}

// --- BRINGUP 11.2 and 11.12: arming, directions, mixing ----------------------------------
static void s_arm_and_drive(void) {
    start(true);
    sim_run_ms(400);
    EXPECT(!armed_now(), "armed after only 400 ms of neutral sticks");
    sim_run_ms(300);
    EXPECT(armed_now(), "not armed after 700 ms of neutral sticks");
    BRIDGE(0, 0, 0, 0, 1000, "armed, neutral");
    BRIDGE(1, 0, 0, 0, 1000, "armed, neutral");
    EXPECT(sim_led(), "LED not solid while armed");

    const int L = MOTOR_LEFT == 0 ? 0 : 1, R = 1 - L;
    // 1750 us with a 25 us deadband: (250 - 25) / 475 = 47.3 %. Slow decay: the rest brakes.
    sticks(1500, 1750, 1000);
    sim_run_ms(60);
    BRIDGE(L, 473, 0, 527, 0, "forward 47 %");
    BRIDGE(R, 473, 0, 527, 0, "forward 47 %");
    sticks(1500, 2000, 1000);
    sim_run_ms(60);
    BRIDGE(L, 1000, 0, 0, 0, "full forward");
    BRIDGE(R, 1000, 0, 0, 0, "full forward");
    sticks(1500, 1000, 1000);
    sim_run_ms(60);
    BRIDGE(L, 0, 1000, 0, 0, "full reverse");
    BRIDGE(R, 0, 1000, 0, 0, "full reverse");
    // Stick right: the left side runs forward, the right side backward.
    sticks(1750, 1500, 1000);
    sim_run_ms(60);
    BRIDGE(L, 473, 0, 527, 0, "turn right");
    BRIDGE(R, 0, 473, 527, 0, "turn right");
    // Full forward and full right: the mixer scales, the left side keeps 100 %.
    sticks(2000, 2000, 1000);
    sim_run_ms(60);
    BRIDGE(L, 1000, 0, 0, 0, "forward + right");
    BRIDGE(R, 0, 0, 0, 1000, "forward + right");
    // Outside the nominal range the command is clamped.
    sticks(1500, 2100, 1000);
    sim_run_ms(60);
    BRIDGE(L, 1000, 0, 0, 0, "over-range forward");
    sticks(1500, 1510, 1000);
    sim_run_ms(60);
    BRIDGE(L, 0, 0, 0, 1000, "inside the deadband");
    EXPECT(sim_log_count("err 0") > 0 && !sim_log_find("WATCHDOG", 0, NULL), "receiver errors logged");
}

// --- stick to motor: a frame acts at once, not on the next 1 ms loop pass ----------------
static void stick_latency(bool throttle) {
    boot_armed();
    rx.period_us += 130;            // slide the frames through every phase of the loop
    // The first step from centre is larger than RC_PWM_CONFIRM_US, so a PWM receiver needs two
    // pulses for it. The steps measured below are smaller.
    sticks(throttle ? 1500 : 1800, throttle ? 1800 : 1500, 1000);
    sim_run_ms(60);
    double worst = -INFINITY, sum = 0;
    const int n = 40;
    for (int i = 0; i < n; i++) {
        const bridge_ev_t *ev;
        size_t before = sim_bridge_trace(&ev);
        uint32_t sent = rx.frames;
        uint16_t us = i % 2 ? 1800 : 1700;
        sticks(throttle ? 1500 : us, throttle ? us : 1500, 1000);
        while (rx.frames == sent) {
            sim_run_ms(1);
        }
        // With PWM input the throttle is the second pulse of the receiver period.
        uint64_t end = throttle && RC_PROTOCOL == RC_PROTOCOL_PWM ? rx.ch_end[1] : rx.last_end;
        sim_run_until(end + MS(3));
        size_t after = sim_bridge_trace(&ev);
        EXPECT(after > before, "frame %d did not reach the motors within 3 ms", i);
        if (after > before) {
            // Slightly negative for SBUS: the last byte is complete before its stop bits end.
            double d = ms_of(ev[before].tk) - ms_of(end);
            sum += d;
            worst = fmax(worst, d);
        }
    }
    printf("    end of frame -> bridge: mean %.3f ms, worst %.3f ms\n", sum / n, worst);
    EXPECT(worst < 0.25, "a frame took %.3f ms to reach the motors", worst);
}
static void s_stick_latency(void) { stick_latency(false); }
static void s_throttle_latency(void) { stick_latency(true); }

// --- a USB terminal that is open but stops reading must not hold up the control loop ------
static void s_usb_stalled(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(1000);
    EXPECT(sim_usb_wait_max() == 0, "a status line waited %.2f ms for a reading terminal",
           ms_of(sim_usb_wait_max()));
    sim_usb_stalled = true;
    sim_run_ms(8000);
    EXPECT(sim_usb_wait_max() == 0, "the control loop waited %.2f ms for a stalled terminal",
           ms_of(sim_usb_wait_max()));
    BRIDGE(0, 263, 0, 737, 0, "driving with a stalled terminal");
    sim_usb_stalled = false;
    uint64_t t = sim_now();
    sim_run_ms(1500);
    EXPECT(sim_log_find("VBAT", t, NULL), "status lines did not come back");
}

// --- CRSF: battery telemetry to the transmitter -------------------------------------------
#if RC_PROTOCOL == RC_PROTOCOL_CRSF
static void s_battery_telemetry(void) {
    sim_vbat_mv = 7430;
    sim_motor_ma[0] = 700;
    sim_motor_ma[1] = 400;
    boot_armed();
    sim_run_ms(2000);
    const uint8_t *d;
    size_t n = sim_uart_tx(&d);
    EXPECT(n % 12 == 0 && n / 12 >= 4 && n / 12 <= 6, "%zu telemetry bytes in 2.7 s", n);
    for (size_t i = 0; i + 12 <= n; i += 12) {
        const uint8_t *f = &d[i];
        EXPECT(f[0] == 0xC8 && f[1] == 10 && f[2] == 0x08, "frame header %02X %02X %02X", f[0], f[1], f[2]);
        EXPECT(crc8_dvb_s2(&f[2], 9) == f[11], "bad telemetry CRC");
        EXPECT((f[3] << 8 | f[4]) == 74, "voltage %d, expected 74 (7.4 V)", f[3] << 8 | f[4]);
        EXPECT((f[5] << 8 | f[6]) == 11, "current %d, expected 11 (1.1 A)", f[5] << 8 | f[6]);
    }
    EXPECT(sim_log_find("err 0", sim_now() - MS(250), NULL), "receive errors while sending");
}
#endif

// --- BRINGUP 11.3: stick held at power-up -------------------------------------------------
static void s_stick_held_at_power_up(void) {
    start(true);
    sticks(1500, 1800, 1000);
    sim_run_ms(2500);
    EXPECT(!driven_between(0, sim_now()), "robot moved with the stick held at power-up");
    EXPECT(!armed_now(), "armed with the stick held");
    sticks(1500, 1500, 1000);
    uint64_t t0 = sim_now();
    sim_run_ms(450);
    EXPECT(!armed_now(), "armed %.0f ms after the stick was released, hold is %d ms",
           ms_of(sim_now() - t0), ARM_NEUTRAL_HOLD_MS);
    sim_run_ms(100 + 2 * (uint32_t)FRAME_MS);
    EXPECT(armed_now(), "not armed after the stick was released");
#if HAVE_WEAPON
    // Same for the weapon stick.
    rx.tx_on = false;
    sim_run_ms(3000);
    sticks(1500, 1500, 1600);
    rx.tx_on = true;
    sim_run_ms(2500);
    EXPECT(!armed_now(), "armed with the weapon stick up");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon pulses before arming");
    sticks(1500, 1500, 1000);
    sim_run_ms(600);
    EXPECT(armed_now(), "not armed after the weapon stick went down");
#endif
}

// --- BRINGUP 11.9: weapon output only while armed -------------------------------------------
#if HAVE_WEAPON
static void s_weapon_output(void) {
    boot_armed();
    servo_t s = sim_servo(0);
    EXPECT(s.pulse_us == 1000 && s.period_us == 20000, "PWM1 %u us / %u us, expected 1000 / 20000",
           s.pulse_us, s.period_us);
    sticks(1500, 1500, 1800);
    sim_run_ms(60);
    EXPECT(sim_servo(0).pulse_us == 1800, "PWM1 %u us, expected 1800", sim_servo(0).pulse_us);
    for (int i = 1; i < 4; i++) {
        EXPECT(sim_servo(i).pulse_us == 0, "PWM%d active", i + 1);
    }
    rx.tx_on = false;
    sim_run_ms(RC_TIMEOUT_MS + (uint32_t)FRAME_MS + 5);
    EXPECT(sim_servo(0).pulse_us == 0, "weapon still gets %u us pulses after link loss",
           sim_servo(0).pulse_us);
    // Back within the resume window with both sticks still held: the robot drives on, the
    // weapon stays off until its stick has been low once.
    sticks(1500, 1650, 1800);
    rx.tx_on = true;
    uint64_t t_back = sim_now();
    sim_run_ms(500);
    BRIDGE(0, 263, 0, 737, 0, "driving again after a short dropout");
    const servo_ev_t *ev;
    size_t n = sim_servo_trace(&ev);
    for (size_t i = 0; i < n; i++) {
        EXPECT(ev[i].tk < t_back || ev[i].idx != 0 || ev[i].s.pulse_us == 0,
               "weapon restarted by itself after a short dropout: %u us", ev[i].s.pulse_us);
    }
    sticks(1500, 1650, 1000);
    sim_run_ms(RC_TIMEOUT_MS + 80);
    EXPECT(sim_servo(0).pulse_us == 1000, "PWM1 %u us with the weapon stick low, expected 1000",
           sim_servo(0).pulse_us);
    sticks(1500, 1650, 1800);
    sim_run_ms(60);
    EXPECT(sim_servo(0).pulse_us == 1800, "weapon does not follow the stick after it was low");
}

// Everything that counts as "low" for arming must be off for the ESC too.
static void s_weapon_low_range_is_off(void) {
    start(true);
    sticks(1500, 1500, RC_WEAPON_ARM_MAX_US - 10);
    sim_run_ms(700);
    EXPECT(armed_now(), "not armed with the weapon stick in the low range");
#if RC_WEAPON_ARM_MAX_US < 1300
    EXPECT(sim_servo(0).pulse_us == 1000, "PWM1 %u us, expected 1000", sim_servo(0).pulse_us);
#else   // reversible ESC: 1000 us would be full reverse
    EXPECT(sim_servo(0).pulse_us >= RC_WEAPON_ARM_MAX_US - 11, "PWM1 %u us, expected the stick value",
           sim_servo(0).pulse_us);
#endif
    sticks(1500, 1500, RC_WEAPON_ARM_MAX_US + 50);
    sim_run_ms(60);
    EXPECT(sim_servo(0).pulse_us >= RC_WEAPON_ARM_MAX_US + 49, "PWM1 %u us above the low range",
           sim_servo(0).pulse_us);
}
#endif

// --- BRINGUP 11.4: transmitter switched off, receiver stops sending -------------------------
static void s_tx_off_no_pulses(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    rx.fs = FS_NO_PULSES;
    rx.tx_on = false;
    uint64_t t_off = sim_now();
    sim_run_ms(300);
    uint64_t t_stop = both_bridges(t_off, true);
    double dt = t_stop ? ms_of(t_stop - rx.last_end) : INFINITY;
    printf("    last frame -> both bridges braking: %.2f ms\n", dt);
    EXPECT(t_stop != 0, "motors never stopped");
    EXPECT(dt <= RC_TIMEOUT_MS + 2.1, "stop took %.2f ms after the last frame, limit %d ms", dt,
           RC_TIMEOUT_MS + 2);
    if (RC_PROTOCOL == RC_PROTOCOL_CRSF) {
        // The link statistics report link quality 0 one frame period later.
        EXPECT(dt <= FRAME_MS + 2.0, "stop took %.2f ms, link quality 0 was ignored", dt);
    } else {
        EXPECT(dt >= RC_TIMEOUT_MS, "stopped %.2f ms after the last frame, before the timeout", dt);
    }
    EXPECT(!driven_between(t_stop, sim_now()), "motor driven again after failsafe");
#if HYPERION_MODE == HYPERION_MODE_FAILSAFE
    EXPECT(sim_log_find("ARMED        -> NO_LINK", t_off, NULL), "transition not logged");
#endif
    // Transmitter back after more than the resume window with the stick still held: no motion.
    sim_run_ms(1500);
    rx.tx_on = true;
    sim_run_ms(1500);
    EXPECT(!driven_between(t_stop, sim_now()), "robot jumped on reconnect with the stick held");
    sticks(1500, 1500, 1000);
    sim_run_ms(700);
    EXPECT(armed_now(), "did not re-arm after the stick was centred");
}

// --- BRINGUP 11.4: receiver keeps sending and raises its failsafe flag ------------------------
#if RC_PROTOCOL != RC_PROTOCOL_PWM
static void s_tx_off_failsafe_flag(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    rx.fs = FS_FLAG;
    rx.tx_on = false;
    uint64_t t_off = sim_now();
    sim_run_ms(200);
    uint64_t t_stop = both_bridges(t_off, true);
    double dt = t_stop ? ms_of(t_stop - rx.last_end) : INFINITY;
    printf("    last good frame -> both bridges braking: %.2f ms\n", dt);
    // The first frame carrying the flag ends one frame period after the last good one.
    EXPECT(t_stop && dt <= FRAME_MS + 2.0, "stop took %.2f ms, expected within %.1f ms", dt,
           FRAME_MS + 2.0);
    sim_run_ms(3000);
    EXPECT(!driven_between(t_stop, sim_now()), "motor driven while the failsafe flag is set");
}
#endif

// --- BRINGUP 11.6 and 11.13: signal wire pulled, short and long --------------------------------
static void s_dropout_resume(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    rx_power(false);
    uint64_t t_cut = sim_now();
    sim_run_ms(500);
    uint64_t t_stop = both_bridges(t_cut, true);
    EXPECT(t_stop && ms_of(t_stop - t_cut) <= RC_TIMEOUT_MS + FRAME_MS + 2.1,
           "stop took %.2f ms after the wire was pulled", ms_of(t_stop - t_cut));
    rx_power(true);
    uint64_t t_back = sim_now();
    sim_run_ms(2 * (uint32_t)FRAME_MS + 10);
    BRIDGE(0, 263, 0, 737, 0, "resumed after a 0.5 s dropout");
    printf("    wire back -> driving again within %.0f ms\n", ms_of(sim_now() - t_back));

    // 2 s outage: longer than ARM_RESUME_MS, so neutral sticks are needed again.
    rx_power(false);
    sim_run_ms(2000);
    rx_power(true);
    t_back = sim_now();
    sim_run_ms(1500);
    EXPECT(!driven_between(t_back, sim_now()), "robot drove after a 2 s outage with the stick held");
    sticks(1500, 1500, 1000);
    sim_run_ms(700);
    EXPECT(armed_now(), "did not re-arm after the stick was centred");
}

// --- the resume window (ARM_RESUME_MS) is measured from the last good frame ----------------------
static void dropout_of(uint32_t ms) {
    while (sim_now() < rx.last_end) {
        sim_run_until(sim_now() + US(50));      // pull the wire between two frames
    }
    uint64_t t_last = rx.last_end;
    rx_power(false);
    sim_run_until(t_last + MS(ms));
    rx_power(true);
}

static void s_resume_window_length(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(200);
    dropout_of(ARM_RESUME_MS - 100);
    sim_run_ms(2 * (uint32_t)FRAME_MS + 10);
    BRIDGE(0, 263, 0, 737, 0, "resumed just inside the window");
    sim_run_ms(300);
    dropout_of(ARM_RESUME_MS + 10);
    uint64_t t_back = sim_now();
    sim_run_ms(1500);
    EXPECT(!driven_between(t_back, sim_now()), "robot drove after an outage longer than %d ms",
           ARM_RESUME_MS);
    EXPECT(sim_servo(0).pulse_us == 0, "weapon resumed after an outage longer than %d ms",
           ARM_RESUME_MS);
}

// --- battery pulled and put back while USB keeps the controller and the receiver alive -----------
static void s_battery_removed_on_usb(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    sim_vbat_mv = VBAT_FROM_USB_MV;
    uint64_t t = sim_now();
    sim_run_ms(1000);
    uint64_t t_stop = both_bridges(t, true);
    EXPECT(t_stop && ms_of(t_stop - t) <= DRIVE_SUPPLY_LOST_MS + 5.0,
           "still driving 1 s after the battery was removed");
    sim_vbat_mv = 7400;
    sim_run_ms(2000);
    EXPECT(!driven_between(t + MS(DRIVE_SUPPLY_LOST_MS + 5), sim_now()),
           "robot drove when the battery came back with the stick held");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon runs after the battery came back");
    sticks(1500, 1500, 1000);
    sim_run_ms(700);
    EXPECT(armed_now(), "did not re-arm after the sticks were centred");
}

// A stalled terminal must not delay the stop.
static void s_battery_removed_slow_terminal(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(205);                    // clear of the periodic status line
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    sim_print_stall_us = 5000;          // PICO_STDIO_USB_STDOUT_TIMEOUT_US
    sim_vbat_mv = VBAT_FROM_USB_MV;
    uint64_t t = sim_now();
    sim_run_ms(200);
    uint64_t t_stop = both_bridges(t, true);
    uint64_t t_msg = sim_log_find("battery missing", t, NULL);
    // The new duty starts at the next PWM period, so allow a little more than 50 us.
    EXPECT(t_stop && t_msg && t_stop <= t_msg + US(100), "motors stopped %.1f ms after the message",
           t_stop && t_msg ? ms_of(t_stop) - ms_of(t_msg) : INFINITY);
}

static void s_no_arming_on_usb_power(void) {
    sim_vbat_mv = VBAT_FROM_USB_MV;
    start(true);
    sim_run_ms(2000);
    EXPECT(!armed_now(), "armed on USB power without a battery");
}

// --- optional cut-offs: low battery and stalled motor --------------------------------------------
#if DRIVE_LOW_VBAT_MV > 0
static void s_low_battery_cutoff(void) {
    boot_armed();
    sim_usb_host = false;
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    sticks(1500, 1650, 1800);
    uint64_t t = sim_now();
    sim_vbat_mv = DRIVE_LOW_VBAT_MV - 100;
    sim_run_ms(DRIVE_LOW_VBAT_MS - 100);
    sim_vbat_mv = 7400;
    sim_run_ms(50);
    sim_vbat_mv = DRIVE_LOW_VBAT_MV - 100;
    sim_run_ms(DRIVE_LOW_VBAT_MS - 100);
    EXPECT(!both_bridges(t, true), "a sag shorter than %d ms stopped the robot", DRIVE_LOW_VBAT_MS);
    BRIDGE(0, 263, 0, 737, 0, "short sag");
#if HAVE_WEAPON
    EXPECT(sim_servo(0).pulse_us != 0, "a short sag stopped the weapon");
#endif
    sim_run_ms(110);
    uint64_t t_stop = both_bridges(t, true);
    EXPECT(t_stop, "still driving after %d ms on a low battery", DRIVE_LOW_VBAT_MS + 10);
    sim_run_ms(30);
    EXPECT(sim_servo(0).pulse_us == 0, "weapon runs on a low battery");
    sim_vbat_mv = 7400;             // the pack recovers without load
    sim_run_ms(1500);
    EXPECT(!driven_between(t_stop, sim_now()), "drove again with the stick held");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon came back by itself");
    sticks(1500, 1500, 1000);
    sim_run_ms(700);
    EXPECT(armed_now(), "did not re-arm after the sticks were centred");
}
#else
// Without USB a low battery must not stop the robot: the cut-off is off by default.
static void s_low_battery_without_usb(void) {
    boot_armed();
    sim_usb_host = false;
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    sim_vbat_mv = VBAT_FROM_USB_MV;
    sim_run_ms(1000);
    BRIDGE(0, 263, 0, 737, 0, "low battery in a match");
}
#endif

static void s_stalled_motor(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    sim_motor_ma[1] = 1450;
    sim_run_ms(DRIVE_STALL_MS - 100);
    sim_motor_ma[1] = 300;
    sim_run_ms(20);
    sim_motor_ma[1] = 1450;
    sim_run_ms(DRIVE_STALL_MS - 100);
    BRIDGE(1, 263, 0, 737, 0, "short stall");
    sim_run_ms(110);
#if DRIVE_STALL_MA > 0
    BRIDGE(1, 0, 0, 0, 1000, "stalled motor is cut");
    BRIDGE(0, 263, 0, 737, 0, "the other motor keeps running");
    sim_motor_ma[1] = 0;
    sticks(1500, 1350, 1000);
    sim_run_ms(500);
    BRIDGE(1, 0, 0, 0, 1000, "stays off until its command is zero");
    BRIDGE(0, 0, 263, 737, 0, "the other motor reverses");
    sticks(1500, 1500, 1000);
    sim_run_ms(60);
    sticks(1500, 1650, 1000);
    sim_run_ms(60);
#endif
    BRIDGE(1, 263, 0, 737, 0, DRIVE_STALL_MA > 0 ? "runs again after zero" : "no stall cut-off");
}

// --- worst case: a receiver that holds the last sticks without any flag ------------------------
// The firmware cannot detect this. The scenario documents it, and passes when the motors keep running.
static void s_receiver_hold_without_flag(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    rx.fs = FS_HOLD;
    rx.tx_on = false;
    sim_run_ms(1000);
    BRIDGE(0, 263, 0, 737, 0, "receiver in hold mode (undetectable)");
}

// --- BRINGUP 11.8: main loop hangs ------------------------------------------------------------
#if HYPERION_MODE == HYPERION_MODE_FAILSAFE
static void s_watchdog(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    sim_key('w');
    uint64_t t_key = sim_now();
    sim_run_ms(400);
    uint64_t t_wd = sim_watchdog_fired_at();
    EXPECT(t_wd != 0, "watchdog did not reset a hung loop");
    double dt = ms_of(t_wd - t_key);
    printf("    hang -> watchdog reset: %.1f ms\n", dt);
    EXPECT(dt <= WATCHDOG_MS + 2.0, "watchdog took %.1f ms, configured %d ms", dt, WATCHDOG_MS);
    BRIDGE(0, 0, 0, 0, 1000, "after watchdog reset");
    BRIDGE(1, 0, 0, 0, 1000, "after watchdog reset");
    EXPECT(sim_pad_out(PIN_MA_IN1) == LINE_HIZ, "motor pad still driven after reset");
}
#endif

// --- a debugger halts the CPU while driving: the PWM keeps running, the watchdog must end it ----
static void s_debug_halt_while_driving(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    sim_debug_halt();
    uint64_t t_halt = sim_now();
    sim_run_ms(2 * WATCHDOG_MS);
    uint64_t t_stop = both_bridges(t_halt, false);
    EXPECT(t_stop && ms_of(t_stop - t_halt) <= WATCHDOG_MS + 2.0,
           "motors still driven %d ms after a debug halt", 2 * WATCHDOG_MS);
    EXPECT(sim_servo(0).pulse_us == 0, "weapon still gets %u us pulses after a debug halt",
           sim_servo(0).pulse_us);
}

// --- the 32-bit microsecond timer wraps every 71.6 minutes --------------------------------------
static void s_timer_wrap_while_driving(void) {
    // Power up 3 s before the wrap and drive across it.
    sim_set_time(US(0x100000000ull) - MS(3000));
    uint64_t t0 = sim_now();
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(1000);
    uint64_t t1 = sim_now();
    sim_run_ms(3000);
    EXPECT(sim_now() > US(0x100000000ull), "test did not reach the wrap");
    BRIDGE(0, 263, 0, 737, 0, "driving across the timer wrap");
    uint64_t t_stop = both_bridges(t1, true);
    EXPECT(t_stop == 0, "motors stopped at %.1f ms after boot while crossing the wrap",
           ms_of(t_stop - t0));
}

static void s_timer_wrap_after_link_loss(void) {
    // Link lost while driving. 71.6 minutes later the 32-bit frame age wraps back to
    // zero: the stale frame must not look fresh again.
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(300);
    rx_power(false);
    sim_run_ms(1000);
    uint64_t t_quiet = sim_now();
    sim_set_quantum(US(250));
    sim_run_until(rx.last_end + US(0x100000000ull) - MS(200));
    sim_set_quantum(US(1));
    sim_run_ms(600);
    EXPECT(!driven_between(t_quiet, sim_now()), "motor driven by a stale frame after the timer wrap");
    EXPECT(!armed_now(), "armed from a stale frame");
    const char *line = NULL;
    uint64_t up = sim_log_find("link UP", t_quiet, &line);
    if (!up) {
        up = sim_log_find("WAIT_NEUTRAL", t_quiet, &line);
    }
    EXPECT(up == 0, "firmware saw a link %.1f min after the last frame: \"%s\"",
           ms_of(up - rx.last_end) / 60000.0, line ? line : "");
}

// --- SBUS: baud rate tolerance of the PIO decoder -------------------------------------------------
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
static void s_sbus_baud_tolerance(void) {
    static const double scale[] = {0.97, 0.985, 1.0, 1.015, 1.03};
    start(true);
    sim_run_ms(700);
    for (size_t i = 0; i < sizeof(scale) / sizeof(scale[0]); i++) {
        rx.baud_scale = scale[i];
        sticks(1500, (uint16_t)(1600 + 50 * i), 1000);
        sim_run_ms(300);
        int mag = (100 + 50 * (int)i - RC_DEADBAND_US) * 1000 / (500 - RC_DEADBAND_US);
        mag = mag * 7500 / 1000 * 1000 / 7500;
        bridge_t b = sim_bridge(0);
        EXPECT(near(b.fwd, mag, 2), "baud %+.1f %%: duty %u, expected %d", (scale[i] - 1) * 100,
               b.fwd, mag);
    }
    EXPECT(sim_log_count("err 0") > 0 && sim_log_find("err 0", sim_now() - MS(250), NULL),
           "decode errors within +-3 %% baud error");
}

#if RC_LOST_HOLD_MS > 0
// Failsafe frames are not good frames: lost frames after them must neither arm nor drive.
static void s_sbus_lost_after_failsafe(void) {
    start(true);
    rx.flags = 0x08;
    sim_run_ms(400);
    rx.flags = 0x04;
    sim_run_ms(1500);
    EXPECT(!sim_log_find("-> ARMED", 0, NULL), "armed without one good frame");
    rx.flags = -1;
    sim_run_ms(700);
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    rx.flags = 0x0C;
    sim_run_ms(100);
    rx.flags = 0x04;
    uint64_t t = sim_now();
    sim_run_ms(500);
    EXPECT(!driven_between(t + MS(20), sim_now()), "drove on held values after a failsafe");
}

// After a dropout with the weapon stick up, one low frame must not unlock the weapon.
static void weapon_low_frame(int flags) {
    boot_armed();
    sticks(1500, 1500, 1800);
    sim_run_ms(200);
    dropout_of(300);
    sim_run_ms(100);
    EXPECT(armed_now() && sim_servo(0).pulse_us == 0, "not armed with the weapon off");
    sticks(1500, 1500, 1000);
    rx.flags = flags;
    sim_run_ms(9);                      // one frame
    sticks(1500, 1500, 1800);
    rx.flags = -1;
    sim_run_ms(300);
    EXPECT(sim_servo(0).pulse_us == 0, "one low frame started the weapon: %u us",
           sim_servo(0).pulse_us);
}
static void s_sbus_weapon_one_low_frame(void) { weapon_low_frame(-1); }
static void s_sbus_weapon_one_low_lost_frame(void) { weapon_low_frame(0x04); }

// One new low frame and then repeats of it: the real stick may be up again.
static void s_sbus_weapon_low_then_lost(void) {
    boot_armed();
    sticks(1500, 1500, 1800);
    sim_run_ms(200);
    dropout_of(300);
    sim_run_ms(100);
    sticks(1500, 1500, 1000);
    sim_run_ms(9);
    rx.flags = 0x04;
    sim_run_ms(130);
    sticks(1500, 1500, 1800);
    rx.flags = -1;
    for (int i = 0; i < 300; i++) {
        sim_run_ms(1);
        EXPECT(sim_servo(0).pulse_us <= 1000, "weapon started: %u us", sim_servo(0).pulse_us);
    }
}

// The time with a low stick starts again after a dropout.
static void s_sbus_weapon_low_before_dropout(void) {
    boot_armed();
    dropout_of(300);
    sim_run_ms(11);                     // one low frame
    sticks(1500, 1500, 1800);
    sim_run_ms(300);
    EXPECT(armed_now() && sim_servo(0).pulse_us == 0, "one low frame after a dropout: PWM1 %u us",
           sim_servo(0).pulse_us);
}

static void s_sbus_lost_frames_from_power_up(void) {
    rx.fs = FS_LOST;
    start(false);
    for (int i = 0; i < 20; i++) {
        sim_run_ms(100);
        EXPECT(!armed_now(), "armed on frames that were all marked lost");
    }
}

// The neutral time must not end on repeated values: the real sticks may be up by then.
static void s_sbus_no_arming_on_held_values(void) {
    start(true);
    sim_run_ms(100);
    rx.fs = FS_LOST;
    rx.tx_on = false;
    sim_run_ms(600);                    // the receiver repeats the neutral values
    EXPECT(!armed_now(), "armed on repeated values");
    sticks(1500, 1800, 1800);
    rx.tx_on = true;
    sim_run_ms(300);
    EXPECT(!driven_between(0, sim_now()), "robot jumped when the link came back");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon started when the link came back");
    // A weak link with every third frame lost must still arm.
    sticks(1500, 1500, 1000);
    for (int i = 0; i < 25; i++) {
        rx.tx_on = i % 3 != 0;
        sim_run_ms(27);
    }
    EXPECT(armed_now(), "did not arm on a weak link");
}

// Frames that only repeat old values (frame lost, no failsafe flag): fine for a short fade,
// not for ever.
static void s_sbus_frame_lost(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(200);
    rx.fs = FS_LOST;
    rx.tx_on = false;
    sim_run_ms(500);
    BRIDGE(0, 263, 0, 737, 0, "0.5 s of lost frames");
    rx.tx_on = true;
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "good frames again");
    rx.tx_on = false;
    uint64_t t_off = sim_now();
    sim_run_ms(RC_LOST_HOLD_MS + 900);
    uint64_t t_stop = both_bridges(t_off, true);
    double dt = t_stop ? ms_of(t_stop - rx.last_end) : INFINITY;
    printf("    last good frame -> braking with lost frames only: %.0f ms\n", dt);
    EXPECT(dt <= RC_LOST_HOLD_MS + 2.1, "lost frames keep the motors running for %.0f ms", dt);
    EXPECT(sim_servo(0).pulse_us == 0, "lost frames keep the weapon running");
    // The resume window counts from the last frame with new data, so it is over too.
    rx.tx_on = true;
    sim_run_ms(500);
    EXPECT(t_stop && !driven_between(t_stop, sim_now()), "robot drove on with the stick held");
}
#endif

// A frame cut short, a bad header and a parity error must each cost only that frame.
static void s_sbus_corrupt_frames(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(100);
    rx_power(false);                    // stop the regular frames, keep the line idle
    sim_line(PIN_RC_RX, sim_now(), LINE_LOW);
    sim_run_ms(5);
    uint64_t t = sim_now();
    uint8_t f[25] = {0x0F};
    uint16_t full[16];
    for (int i = 0; i < 16; i++) {
        full[i] = 2000;                 // would be full throttle if it were accepted
    }
    pack11(full, &f[1]);
    // 1: truncated after 12 bytes. 2: wrong end byte. 3: wrong header.
    sim_line_uart(PIN_RC_RX, t, f, 12, 100000, true, 2, true);
    f[24] = 0x55;
    sim_line_uart(PIN_RC_RX, t + MS(9), f, 25, 100000, true, 2, true);
    f[24] = 0x00;
    f[0] = 0x0E;
    sim_line_uart(PIN_RC_RX, t + MS(18), f, 25, 100000, true, 2, true);
    // 4: odd parity instead of even on every byte.
    f[0] = 0x0F;
    uint64_t tb = t + MS(27);
    for (int i = 0; i < 25; i++) {
        uint8_t b = f[i];
        int ones = __builtin_popcount(b);
        sim_line(PIN_RC_RX, tb, LINE_HIGH);
        for (int k = 0; k < 8; k++) {
            sim_line(PIN_RC_RX, tb + US(10) * (uint64_t)(k + 1), ((b >> k) & 1) ? LINE_LOW : LINE_HIGH);
        }
        sim_line(PIN_RC_RX, tb + US(90), (ones & 1) ? LINE_HIGH : LINE_LOW);
        sim_line(PIN_RC_RX, tb + US(100), LINE_LOW);
        tb += US(120);
    }
    sim_run_ms(50);
    bridge_t b = sim_bridge(0);
    EXPECT(b.fwd < 300, "a corrupt frame was accepted: duty %u", b.fwd);
    sim_run_ms(40);
    EXPECT(!armed_now(), "no failsafe after 90 ms of corrupt frames only");
}
#endif

// --- iBUS ------------------------------------------------------------------------------------------
#if RC_PROTOCOL == RC_PROTOCOL_IBUS
// BRINGUP 9.4.4 and 11.4: transmitter off while driving with the weapon running. The receiver
// keeps sending the held sticks and only the arm channel goes to its failsafe value.
static void s_ibus_tx_off_stops_drive_and_weapon(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    EXPECT(sim_servo(0).pulse_us == 1800, "weapon not running before the test");
    rx.fs = FS_FLAG;
    rx.tx_on = false;
    uint64_t t_off = sim_now();
    sim_run_ms(2 * (uint32_t)FRAME_MS + 3);
    EXPECT(both_bridges(t_off, true), "motors did not brake within two frames");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon still gets %u us pulses", sim_servo(0).pulse_us);
    // Transmitter back at once with the sticks still up: the switch went off, so no resume.
    rx.tx_on = true;
    uint64_t t_on = sim_now();
    sim_run_ms(2000);
    EXPECT(!driven_between(t_on, sim_now()), "robot drove on reconnect with the stick held");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon restarted on reconnect with the stick up");
}

// Signal lost with the weapon running and the drive stick held, wire pulled.
static void s_ibus_wire_pulled_stops_weapon(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(200);
    rx_power(false);
    uint64_t t_cut = sim_now();
    sim_run_ms(RC_TIMEOUT_MS + (uint32_t)FRAME_MS + 5);
    EXPECT(both_bridges(t_cut, true), "motors did not brake");
    EXPECT(sim_servo(0).pulse_us == 0, "weapon still gets %u us pulses", sim_servo(0).pulse_us);
}

// Bad frames only: wrong checksum, truncated, wrong header. None may be accepted, and the
// timeout must stop the robot. A valid frame with a zero channel is failsafe at once.
static void s_ibus_corrupt_frames(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(100);
    rx_power(false);
    sim_run_ms(10);
    uint16_t full[16];
    for (int i = 0; i < 16; i++) {
        full[i] = 2000;                 // would be full throttle if it were accepted
    }
    uint8_t f[32];
    make_ibus(f, full);
    uint64_t t = sim_now();
    for (int i = 0; i < 12; i++) {
        uint8_t bad[32];
        memcpy(bad, f, sizeof(bad));
        size_t len = sizeof(bad);
        switch (i % 3) {
        case 0: bad[30] ^= 0x01; break;
        case 1: len = 20; break;
        case 2: bad[1] = 0x41; break;
        }
        sim_uart_rx(t + MS(7) * (uint64_t)i, bad, len, 115200);
    }
    sim_run_ms(40);
    EXPECT(sim_bridge(0).fwd < 300, "a corrupt frame was accepted: duty %u", sim_bridge(0).fwd);
    sim_run_ms(40);
    EXPECT(!armed_now(), "no failsafe with corrupt frames only");
}

static void s_ibus_zero_channel(void) {
    boot_armed();
    sticks(1500, 0, 1000);              // 0 us would clamp to full reverse
    uint64_t t = sim_now();
    sim_run_ms(500);
    EXPECT(!driven_between(t, sim_now()), "a throttle channel of 0 us drove the motors");
    EXPECT(!armed_now(), "armed with a throttle channel of 0 us");
}

// CH5 is the arm switch by default, so a robot without that setup does not arm.
static void s_ibus_needs_arm_switch(void) {
    start(true);
    rx.ch[4] = 1500;
    sim_run_ms(2000);
    EXPECT(!armed_now(), "armed without the arm switch on CH5");
}
#endif

// --- PWM input: one channel wire breaks ------------------------------------------------------------
#if RC_PROTOCOL == RC_PROTOCOL_PWM
static void pwm_wire_break(int ch) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    rx.cut[ch] = true;
    uint64_t t_cut = sim_now();
    sim_run_ms(300);
    uint64_t t_stop = both_bridges(t_cut, true);
    double dt = t_stop ? ms_of(t_stop - rx.ch_end[ch]) : INFINITY;
    printf("    last CH%d pulse -> braking: %.1f ms\n", ch + 1, dt);
    EXPECT(dt <= RC_TIMEOUT_MS + 2.1, "CH%d broken: stop took %.1f ms", ch + 1, dt);
    sim_run_ms(2000);
    EXPECT(!driven_between(t_stop, sim_now()), "motor driven with CH%d broken", ch + 1);
}

// CH2 dead for 71.6 minutes while CH1 keeps pulsing: its last pulse must not count again.
static void s_pwm_timer_wrap_dead_channel(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(300);
    rx.cut[1] = true;
    uint64_t t_cut = sim_now();
    sim_run_ms(1000);
    sim_set_quantum(US(250));
    sim_run_until(t_cut + US(0x100000000ull) - MS(300));
    sim_set_quantum(US(1));
    sim_run_ms(700);
    EXPECT(!driven_between(t_cut + MS(200), sim_now()), "motor driven by a stale CH2 pulse");
    const char *line = NULL;
    uint64_t up = sim_log_find("link UP", t_cut + MS(200), &line);
    EXPECT(up == 0, "stale CH2 pulse accepted %.1f min after the wire broke: \"%s\"",
           ms_of(up - t_cut) / 60000.0, line ? line : "");
}

// The wire breaks 1000 us into a 1500 us pulse: the pull-down ends the pulse early, and it
// reads as a full-reverse (CH2) or full-turn (CH1) command.
#if RC_PWM_CONFIRM_US > 0
static void pwm_pulse_cut_short(int ch) {
    boot_armed();
    uint64_t tick = rx.tick;
    while (rx.tick == tick) {
        sim_run_until(sim_now() + US(10));
    }
    sim_run_until(rx.tick + (ch ? US(rx.ch[0]) + US(50) : 0) + US(1000));
    rx.cut[ch] = true;
    sim_line(ch ? PIN_RC_TX : PIN_RC_RX, sim_now(), LINE_HIZ);
    uint64_t t_cut = sim_now();
    sim_run_ms(500);
    EXPECT(!driven_between(t_cut, sim_now()), "robot moved when the CH%d wire broke during a pulse",
           ch + 1);
    EXPECT(!armed_now(), "still armed 500 ms after the CH%d wire broke", ch + 1);
}
// A 20 us contact break makes two short pulses out of one: they must not confirm each other.
static void s_pwm_contact_break(void) {
    boot_armed();
    sticks(1500, 2000, 1000);
    sim_run_ms(200);
    rx.break_at_us = 900;
    for (int i = 0; i < 100; i++) {
        sim_run_ms(1);
        EXPECT(sim_bridge(0).rev == 0, "contact break: reverse %u", sim_bridge(0).rev);
    }
    BRIDGE(0, 1000, 0, 0, 0, "full forward after a contact break");
}
static void s_pwm_ch1_pulse_cut_short(void) { pwm_pulse_cut_short(0); }
static void s_pwm_ch2_pulse_cut_short(void) { pwm_pulse_cut_short(1); }
#endif

// Fast stick movements, 200 us per frame, must get through with and without RC_PWM_CONFIRM_US.
static void s_pwm_fast_stick(void) {
    boot_armed();
    sticks(1500, 1700, 1000);
    sim_run_ms(100);
    uint64_t t0 = sim_now();
    for (int i = 0; i < 50; i++) {
        int phase = i % 8;      // 1100, 1300, ... 1900 and back
        sticks((uint16_t)(1900 - 200 * (phase < 4 ? phase : 8 - phase)),
               (uint16_t)(1100 + 200 * (phase < 4 ? phase : 8 - phase)), 1000);
        sim_run_ms(20);
    }
    EXPECT(!both_bridges(t0, true), "failsafe during fast stick movements");
    sticks(1500, 2000, 1000);
    sim_run_ms(20 + 2 * (uint32_t)FRAME_MS);
    BRIDGE(0, 1000, 0, 0, 0, "full forward");
    sticks(1500, 1000, 1000);
    sim_run_ms(5 + 2 * (uint32_t)FRAME_MS);
    BRIDGE(0, 0, 1000, 0, 0, "full reverse two frames later");
}

// CH2 breaks, CH1 follows 50 ms later: the CH1 pulses must not make the old CH2 value newer.
static void s_pwm_wires_break_in_turn(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    rx.cut[1] = true;
    sim_run_until(rx.ch_end[1] + MS(50));
    rx.cut[0] = true;
    uint64_t t_cut = sim_now();
    sim_run_ms(300);
    uint64_t t_stop = both_bridges(t_cut, true);
    double dt = t_stop ? ms_of(t_stop - rx.ch_end[1]) : INFINITY;
    printf("    last CH2 pulse -> braking: %.1f ms\n", dt);
    EXPECT(dt <= RC_TIMEOUT_MS + 2.1, "stop took %.1f ms after the last throttle pulse", dt);
}

static void s_pwm_ch1_wire_break(void) { pwm_wire_break(0); }
static void s_pwm_ch2_wire_break(void) { pwm_wire_break(1); }
#endif

// --- IMU driving help -------------------------------------------------------------------------
static void bot_boot(double roll) {
    bot.roll = roll;
    bot_tick(NULL);
    start(true);
    sim_run_ms(1500);           // the attitude filter needs its first second
    EXPECT(armed_now(), "not armed");
}

static void bot_roll(double degrees, double dps) {
    bot.roll_dps = degrees > 0 ? dps : -dps;
    sim_run_ms((uint32_t)lround(fabs(degrees) / dps * 1000.0));
    bot.roll_dps = 0;
}

#if AUTO_INVERT
// Forward must stay forward and right must stay right, whichever side is up.
static void expect_sticks_work(const char *what) {
    sticks(1500, 1800, 1000);
    sim_run_ms(500);
    EXPECT(bot.speed > 0.5, "%s: stick forward drives at %.2f m/s", what, bot.speed);
    sticks(1500, 1200, 1000);
    sim_run_ms(500);
    EXPECT(bot.speed < -0.5, "%s: stick back drives at %.2f m/s", what, bot.speed);
    sticks(1700, 1500, 1000);
    sim_run_ms(500);
    EXPECT(bot.turn_dps > 100, "%s: stick right turns at %.0f deg/s", what, bot.turn_dps);
    sticks(1300, 1500, 1000);
    sim_run_ms(500);
    EXPECT(bot.turn_dps < -100, "%s: stick left turns at %.0f deg/s", what, bot.turn_dps);
    sticks(1500, 1500, 1000);
    sim_run_ms(500);
}

static void s_invert_flips(void) {
    bot_boot(0);
    expect_sticks_work("upright");
    bot_roll(180, 900);
    sim_run_ms(300);
    expect_sticks_work("upside down");
    bot_roll(180, 900);
    sim_run_ms(300);
    expect_sticks_work("upright again");
    EXPECT(sim_log_count("robot upside down") == 1 && sim_log_count("robot upright") == 1,
           "%d + %d side changes logged", sim_log_count("robot upside down"),
           sim_log_count("robot upright"));
}

static void s_invert_at_power_up(void) {
    bot_boot(180);
    expect_sticks_work("powered up on its back");
}

static void s_invert_delay(void) {
    bot_boot(0);
    sticks(1500, 1800, 1000);
    sim_run_ms(300);
    bot_roll(180, 1800);
    uint64_t landed = sim_now();
    int ms = 0;
    while (sim_bridge(0).rev == 0 && ms < 1000) {
        sim_run_ms(1);
        ms++;
    }
    printf("    throttle reversed %.0f ms after landing on its back\n", ms_of(sim_now() - landed));
    EXPECT(ms <= AUTO_INVERT_MS + 5, "took %d ms", ms);
}

// Tipped onto its side, or thrown over and back within a moment: the direction must not change.
static void s_invert_not_on_a_bump(void) {
    bot_boot(0);
    sticks(1500, 1800, 1000);
    sim_run_ms(300);
    bot_roll(95, 900);
    sim_run_ms(1000);
    BRIDGE(0, 579, 0, 421, 0, "on its side");
    bot_roll(-95, 900);
    sim_run_ms(300);
    bot_roll(360, 1800);
    sim_run_ms(300);
    BRIDGE(0, 579, 0, 421, 0, "after a full roll");
    EXPECT(sim_log_count("robot upside down") == 0, "changed direction on a bump");
}

static void s_invert_imu_lost(void) {
    bot_boot(180);
    sim_imu.fitted = false;
    sim_run_ms(3000);
    expect_sticks_work("on its back, IMU gone");
    sim_imu.fitted = true;
    sim_run_ms(3000);
    expect_sticks_work("on its back, IMU back");
    EXPECT(sim_log_find("no IMU", 0, NULL), "the lost IMU is not reported");
}
#endif

// A board without a working IMU drives as before.
static void s_no_imu(void) {
    sim_imu.fitted = false;
    gyro_switch = true;
    boot_armed();
    sticks(1500, 1800, 1000);
    sim_run_ms(2000);
    BRIDGE(0, 579, 0, 421, 0, "forward without an IMU");
    BRIDGE(1, 579, 0, 421, 0, "forward without an IMU");
    sticks(1800, 1500, 1000);
    sim_run_ms(500);
    BRIDGE(0, 579, 0, 421, 0, "right without an IMU");
    BRIDGE(1, 0, 579, 421, 0, "right without an IMU");
}

#if HAVE_GYRO
// Turn right and left so the firmware can compare the direction, then centre the sticks.
static void gyro_boot(double roll) {
    gyro_switch = true;
    bot_boot(roll);
    EXPECT(!sim_log_find("gyro steering ready", 0, NULL), "took over before any steering");
    sticks(1800, 1500, 1000);
    sim_run_ms(400);
    sticks(1500, 1500, 1000);
    sim_run_ms(1000);
    EXPECT(sim_log_find("gyro steering ready", 0, NULL), "gyro steering is not ready");
}

static double drift(uint32_t ms) {
    double from = bot.heading;
    sticks(1500, 1800, 1000);
    sim_run_ms(ms);
    return bot.heading - from;
}

static void gyro_straight(double roll) {
    bot.right_gain = 0.85;
    gyro_boot(roll);
    double with = drift(2000);
    EXPECT(bot.speed > 0.5, "does not drive forward: %.2f m/s", bot.speed);
    EXPECT(fabs(bot.turn_dps) < 10, "still turning at %.0f deg/s", bot.turn_dps);
    double end = bot.heading;
    sim_run_ms(2000);
    EXPECT(fabs(bot.heading - end) < 1.0, "heading creeps by %.1f deg in 2 s", bot.heading - end);
    printf("    right motor 15 %% weaker: %.1f deg off after 2 s with the gyro", with);
    EXPECT(fabs(with) < 6, "%.1f deg off course", with);
#if GYRO_STEER == 1
    sticks(1500, 1500, 1000);
    gyro_switch = false;
    sim_run_ms(500);
    double without = drift(2000);
    printf(", %.0f deg without", without);
    EXPECT(fabs(without) > 45, "only %.0f deg without the gyro: the test proves nothing", without);
#endif
    printf("\n");
}
static void s_gyro_straight(void) { gyro_straight(0); }
static void s_gyro_straight_inverted(void) { gyro_straight(180); }

static void gyro_rate(double roll) {
    gyro_boot(roll);
    for (int us = 1200; us <= 1800; us += 100) {
        if (us == 1500) {
            continue;
        }
        sticks((uint16_t)us, 1500, 1000);
        sim_run_ms(600);
        double want = (abs(us - 1500) - RC_DEADBAND_US) / (500.0 - RC_DEADBAND_US) * GYRO_MAX_DPS;
        want = us < 1500 ? -want : want;
        EXPECT(fabs(bot.turn_dps - want) < 25, "stick %d: %.0f deg/s, expected %.0f", us,
               bot.turn_dps, want);
    }
    bot.top_dps = 0;
    sticks(2000, 1500, 1000);
    sim_run_ms(1000);
    EXPECT(bot.top_dps < GYRO_MAX_DPS * 1.25, "full stick overshoots to %.0f deg/s", bot.top_dps);
}
static void s_gyro_turn_rate(void) { gyro_rate(0); }
static void s_gyro_turn_rate_inverted(void) { gyro_rate(180); }

// 1000 deg/s for 60 ms while driving straight. Returns how far the hit alone turned the robot.
static double hit(double *after_1s) {
    drift(1000);
    double before = bot.heading;
    bot.push_dps = 1000;
    sim_run_ms(60);
    bot.push_dps = 0;
    double knocked = bot.heading - before;
    sim_run_ms(1000);
    *after_1s = bot.heading - before;
    return knocked;
}

static void s_gyro_hit(void) {
    double after;
    gyro_boot(0);
    double knocked = hit(&after);
    printf("    knocked %.0f deg off, %.1f deg one second later", knocked, after);
    EXPECT(knocked > 15, "the hit turned the robot only %.0f deg", knocked);
    EXPECT(fabs(after) < 0.5 * knocked && fabs(bot.turn_dps) < 10, "%.0f deg off, turning at %.0f deg/s",
           after, bot.turn_dps);
#if GYRO_STEER == 1
    gyro_switch = false;
    sticks(1500, 1500, 1000);
    sim_run_ms(500);
    knocked = hit(&after);
    printf("; without the gyro %.0f and %.1f deg", knocked, after);
    EXPECT(after > 0.9 * knocked, "came back without the gyro: the test proves nothing");
#endif
    printf("\n");
}

// Sticks centred: nothing may move, however the robot is pushed or carried.
static void s_gyro_never_moves_alone(void) {
    gyro_boot(0);
    uint64_t t = sim_now();
    bot.push_dps = 400;
    sim_run_ms(500);
    bot.push_dps = -400;
    sim_run_ms(500);
    bot.push_dps = 0;
    bot_roll(180, 600);
    sim_run_ms(1000);
    EXPECT(!driven_between(t, sim_now()), "a motor moved with centred sticks");
}

static void s_gyro_wrong_wiring(void) {
    bot.swapped = true;
    gyro_switch = true;
    bot_boot(0);
    sticks(1800, 1500, 1000);
    sim_run_ms(1500);
    EXPECT(sim_log_find("gyro steering WRONG WAY", 0, NULL), "swapped motors not reported");
    EXPECT(!sim_log_find("gyro steering ready", 0, NULL), "took over with swapped motors");
    BRIDGE(0, 579, 0, 421, 0, "swapped motors: plain steering");
    BRIDGE(1, 0, 579, 421, 0, "swapped motors: plain steering");
    bot.top_dps = 0;
    sticks(1500, 1800, 1000);
    sim_run_ms(200);
    bot.push_dps = 200;
    sim_run_ms(1000);
    BRIDGE(0, 579, 0, 421, 0, "swapped motors: straight, pushed");
    BRIDGE(1, 579, 0, 421, 0, "swapped motors: straight, pushed");
}

// Thrown over faster than the gyro can measure: the attitude is wrong at first. The robot must not
// spin up, and must drive straight again once gravity has corrected it.
static void flip_too_fast(double degrees) {
    bot.right_gain = 0.9;
    gyro_boot(0);
    drift(500);
    bot_roll(degrees, 4000);
    bot.roll = round(bot.roll / 180.0) * 180.0;     // falls onto one of its flat sides
    double landed = bot.heading;
    bot.top_dps = 0;
    sim_run_ms(2500);
    printf("    fastest turn after landing: %.0f deg/s, %.0f deg in all\n", bot.top_dps,
           bot.heading - landed);
    EXPECT(bot.top_dps < 500, "spun up to %.0f deg/s", bot.top_dps);
    EXPECT(fabs(bot.heading - landed) < 180, "turned %.0f deg", bot.heading - landed);
    EXPECT(bot.speed > 0.4, "stick forward drives at %.2f m/s", bot.speed);
    // Steer once: this confirms the direction again if the check had handed back.
    sticks(1800, 1800, 1000);
    sim_run_ms(400);
    sticks(1500, 1800, 1000);
    sim_run_ms(1000);
    EXPECT(bot.speed > 0.4 && fabs(bot.turn_dps) < 10, "%.2f m/s, %.0f deg/s after steering",
           bot.speed, bot.turn_dps);
}
static void s_gyro_fast_flip_180(void) { flip_too_fast(180); }
static void s_gyro_fast_flip_270(void) { flip_too_fast(270.1); }
static void s_gyro_fast_flip_360(void) { flip_too_fast(360); }
static void s_gyro_fast_flip_540(void) { flip_too_fast(540); }
static void s_gyro_fast_flip_900(void) { flip_too_fast(900); }

static void gyro_imu_lost(bool *fault, bool value) {
    bot.right_gain = 0.85;
    gyro_boot(0);
    drift(1000);
    EXPECT(sim_bridge(0).fwd + 50 < sim_bridge(1).fwd, "no correction for the weaker motor");
    *fault = value;
    // 20 ms: the data is stale. 3 s: the firmware tries to start the IMU again while driving.
    for (int ms = 20; ms <= 3020; ms += 100) {
        sim_run_ms(ms == 20 ? 20 : 100);
        BRIDGE(0, 579, 0, 421, 0, "IMU gone: plain steering");
        BRIDGE(1, 579, 0, 421, 0, "IMU gone: plain steering");
    }
    EXPECT(sim_watchdog_fired_at() == 0, "watchdog reset without the IMU");
    *fault = !value;
    sim_run_ms(3000);
    EXPECT(sim_bridge(0).fwd + 50 < sim_bridge(1).fwd && fabs(bot.turn_dps) < 10,
           "gyro steering did not come back: %.0f deg/s", bot.turn_dps);
}
static void s_gyro_imu_lost(void) { gyro_imu_lost(&sim_imu.fitted, false); }
static void s_gyro_imu_dead_miso(void) { gyro_imu_lost(&sim_imu.dead_miso, true); }

static void s_gyro_link_loss(void) {
    bot.right_gain = 0.85;
    gyro_boot(0);
    drift(1000);
    rx_power(false);
    sim_run_ms(RC_TIMEOUT_MS + 25);
    BRIDGE(0, 0, 0, 1000, 0, "failsafe with the gyro on");
    BRIDGE(1, 0, 0, 1000, 0, "failsafe with the gyro on");
    bot.push_dps = 500;
    uint64_t t = sim_now();
    sim_run_ms(500);
    EXPECT(!driven_between(t, sim_now()), "the gyro drove a motor in failsafe");
}
#endif

// --- arm switch (built with RC_CH_ARM set) ----------------------------------------------------------
#if RC_CH_ARM >= 0
static void s_arm_switch(void) {
    start(true);
    rx.ch[RC_CH_ARM] = 1000;
    sim_run_ms(1500);
    EXPECT(!armed_now(), "armed with the arm switch off");
    rx.ch[RC_CH_ARM] = 2000;
    sim_run_ms(450);
    EXPECT(!armed_now(), "armed before the neutral hold time");
    sim_run_ms(100);
    EXPECT(armed_now(), "not armed with the switch on");
    sticks(1500, 1650, 1000);
    sim_run_ms(100);
    rx.ch[RC_CH_ARM] = 1000;
    uint64_t t = sim_now();
    sim_run_ms(2 * (uint32_t)FRAME_MS + 3);
    EXPECT(both_bridges(t, true), "switch off did not stop the motors within two frames");
    rx.ch[RC_CH_ARM] = 2000;
    sim_run_ms(1500);
    EXPECT(!driven_between(t + MS(30), sim_now()), "switch back on with the stick held drove the robot");
}

// The console blocks the control loop for 5 ms while a fast receiver sends one frame with the
// switch off and the next one with the switch on again.
#if RC_PROTOCOL == RC_PROTOCOL_CRSF
static void s_arm_switch_off_during_usb_stall(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    rx.period_us = 1000;
    sim_print_stall_us = 5000;      // PICO_STDIO_USB_STDOUT_TIMEOUT_US
    sim_run_ms(500);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    uint64_t t = sim_now(), t_print;
    while ((t_print = sim_log_find("VBAT", t, NULL)) == 0) {
        sim_run_until(sim_now() + US(100));
    }
    rx.ch[RC_CH_ARM] = 1000;
    sim_run_ms(1);                  // one frame
    rx.ch[RC_CH_ARM] = 2000;
    EXPECT(ms_of(sim_now() - t_print) < 2.5, "test missed the stalled print");
    sim_run_ms(300);
    EXPECT(!driven_between(t_print + MS(10), sim_now()), "switch-off during a stalled print was lost");
}
#endif
#endif
#if RC_CH_ARM >= 0
static void s_arm_switch_stops_weapon(void) {
    boot_armed();
    sticks(1500, 1650, 1800);
    sim_run_ms(100);
    EXPECT(sim_servo(0).pulse_us == 1800, "weapon not running before the switch-off");
    rx.ch[RC_CH_ARM] = 1000;
    sim_run_ms(2 * (uint32_t)FRAME_MS + 3);
    EXPECT(sim_servo(0).pulse_us == 0, "weapon still gets %u us after the arm switch went off",
           sim_servo(0).pulse_us);
    rx.ch[RC_CH_ARM] = 2000;
    sim_run_ms(1500);
    EXPECT(sim_servo(0).pulse_us == 0, "weapon restarted with its stick held");
}
#endif
#if RC_PROTOCOL == RC_PROTOCOL_PWM
static void s_pwm_no_weapon_output(void) {
    boot_armed();
    sticks(1500, 1650, 1000);
    sim_run_ms(200);
    BRIDGE(0, 263, 0, 737, 0, "driving 26 %");
    for (int i = 0; i < 4; i++) {
        EXPECT(sim_servo(i).pulse_us == 0, "PWM%d gets %u us without a weapon channel", i + 1,
               sim_servo(i).pulse_us);
    }
}

static void s_pwm_intermittent_wire(void) {
    boot_armed();
    uint64_t t0 = sim_now();
    for (int i = 0; i < 3; i++) {
        uint64_t tick = rx.tick;
        while (rx.tick == tick) {
            sim_run_until(sim_now() + US(10));
        }
        sim_run_until(rx.tick + US(rx.ch[0]) + US(50) + US(1000));
        sim_line(PIN_RC_TX, sim_now(), LINE_HIZ);   // 1500 us pulse cut to 1000 us
        rx.cut[1] = true;
        sim_run_ms(200);
        rx.cut[1] = false;
    }
    EXPECT(!driven_between(t0, sim_now()), "a cut pulse was confirmed by one from 200 ms earlier");
}

static void s_pwm_out_of_range(void) {
    boot_armed();
    uint64_t t0 = sim_now();
    rx.ch[RC_CH_THROTTLE] = 600;
    sim_run_ms(500);
    EXPECT(!driven_between(t0, sim_now()), "600 us pulses drove the robot");
    EXPECT(!armed_now(), "still armed with 600 us pulses only");
}

static void s_pwm_alternating_jumps(void) {
    boot_armed();
    uint64_t t0 = sim_now();
    for (int i = 0; i < 25; i++) {
        sticks(1500, i & 1 ? 2000 : 1000, 1000);
        sim_run_ms(20);
    }
    EXPECT(!driven_between(t0, sim_now()), "pulses jumping both ways drove the robot");
}
#endif
#endif // IS_DRIVE

// --- bring-up modes ------------------------------------------------------------------------------------
#if HYPERION_MODE == HYPERION_MODE_RC
static void s_rc_mode(void) {
    start(true);
    sticks(1235, 1766, 1000);     // values the 11-bit channel format represents exactly
    sim_run_ms(1500);
    const char *line = NULL;
    EXPECT(sim_log_find("OK ", MS(1000), &line), "no OK line in the rc mode output");
    if (line) {
        printf("    %s\n", line);
        EXPECT(strstr(line, "err+0 "), "decode errors: %s", line);
        char want[64];
        snprintf(want, sizeof(want), "CH%d 1235", RC_CH_STEER + 1);
        EXPECT(strstr(line, want), "steer channel wrong: %s", line);
        snprintf(want, sizeof(want), "CH%d 1766", RC_CH_THROTTLE + 1);
        EXPECT(strstr(line, want), "throttle channel wrong: %s", line);
        int fps = 0;
        sscanf(line, "OK %d", &fps);
        int expect = (int)(1000.0 / FRAME_MS);
        EXPECT(abs(fps - expect) <= expect / 10 + 5, "frame rate %d, expected about %d", fps, expect);
    }
    EXPECT(!driven_between(0, sim_now()), "rc mode drove a motor");
    rx.tx_on = false;
    sim_run_ms(500);
    EXPECT(sim_log_find("LOST", sim_now() - MS(250), NULL), "rc mode does not show LOST");
#if RC_PROTOCOL == RC_PROTOCOL_CRSF
    const uint8_t *tx;
    size_t n = sim_uart_tx(&tx);
    EXPECT(n >= 60 && tx[2] == 0x08, "no battery telemetry in rc mode (%zu bytes)", n);
#endif
}
#endif

#if HYPERION_MODE == HYPERION_MODE_IMU
static void imu_mode_reads_true_values(void) {
    sim_imu.acc_mg[0] = 30;
    sim_imu.acc_mg[1] = -20;
    sim_imu.acc_mg[2] = 1000;
    sim_imu.gyro_dps[0] = 1.4;
    sim_imu.gyro_dps[1] = -0.7;
    sim_imu.gyro_dps[2] = 0.35;
    sim_imu.temp_c = 31.5;
    sim_boot(fw);
    sim_run_ms(1500);
    const char *line = NULL;
    EXPECT(sim_log_find("WHO_AM_I 0x70 OK", 0, NULL), "WHO_AM_I check failed");
    EXPECT(sim_log_find("1 g check PASS", 0, NULL), "1 g check did not pass");
    EXPECT(sim_log_find("samples in 1 s", 0, &line), "no bias line");
    int n = 0;
    float bx = 0, by = 0, bz = 0;
    if (line) {
        printf("    %s\n", line);
        sscanf(line, "imu: %d samples in 1 s (expect ~960). Gyro bias %f %f %f", &n, &bx, &by, &bz);
    }
    EXPECT(n >= 950 && n <= 970, "%d samples in 1 s, expected about 960", n);
    EXPECT(fabsf(bx - 1.4f) < 0.08f && fabsf(by + 0.7f) < 0.08f && fabsf(bz - 0.35f) < 0.08f,
           "gyro bias %.2f %.2f %.2f, expected 1.40 -0.70 0.35", bx, by, bz);
    sim_imu.gyro_dps[2] = -720;     // a fast spin about the vertical axis
    sim_run_ms(400);
    EXPECT(sim_log_find("acc ", sim_now() - MS(150), &line), "no data line");
    if (line) {
        printf("    %s\n", line);
        float ax, ay, az, mag, gx, gy, gz, temp;
        int hz = 0;
        int got = sscanf(line, "acc %f %f %f mg |a| %f mg gyro %f %f %f dps T %f C %d Hz", &ax, &ay,
                         &az, &mag, &gx, &gy, &gz, &temp, &hz);
        EXPECT(got == 9, "data line not parsed (%d fields)", got);
        EXPECT(fabsf(ax - 30) < 2 && fabsf(ay + 20) < 2 && fabsf(az - 1000) < 2 && fabsf(mag - 1000) < 3,
               "acceleration %.0f %.0f %.0f |%.0f|, expected 30 -20 1000", ax, ay, az, mag);
        EXPECT(fabsf(gz + 720) < 0.2f && fabsf(gx - 1.4f) < 0.08f, "gyro %.2f %.2f %.2f", gx, gy, gz);
        EXPECT(fabsf(temp - 31.5f) < 0.1f, "temperature %.1f, expected 31.5", temp);
        EXPECT(hz >= 940 && hz <= 980, "sample rate %d Hz", hz);
    }
}

static void s_imu_mode(void) {
    imu_mode_reads_true_values();
    EXPECT(sim_log_find("0x04: LSM6DSV32X (+-32 g)", 0, NULL), "LSM6DSV32X not identified");
    EXPECT(!sim_log_find("WARNING", 0, NULL), "warning with the ordered part fitted");
}

// BRINGUP 10.3: a +-16 g part must read 1000 mg as well, and be reported.
static void s_imu_16g_part(void) {
    sim_imu.ctrl8_reset = 0x00;
    imu_mode_reads_true_values();
    EXPECT(sim_log_find("0x00: LSM6DSV16X or LSM6DSV (+-16 g)", 0, NULL), "16 g part not identified");
    EXPECT(sim_log_find("WARNING", 0, NULL), "no warning about the wrong part");
}

// Full scale: 20 g is inside the range of the LSM6DSV32X only.
static void s_imu_32g_range(void) {
    sim_boot(fw);
    sim_run_ms(1500);
    sim_imu.acc_mg[2] = 20000;
    sim_run_ms(300);
    const char *line = NULL;
    float ax = 0, ay = 0, az = 0;
    EXPECT(sim_log_find("acc ", sim_now() - MS(150), &line), "no data line");
    if (line) {
        sscanf(line, "acc %f %f %f", &ax, &ay, &az);
    }
    EXPECT(fabsf(az - 20000) < 5, "20 g reads %.0f mg", az);
}

// Flashing or a watchdog reset does not power-cycle the IMU: CTRL8 still holds what the
// earlier firmware wrote (4fa5f62 wrote 0x03). Only the value after a software reset counts.
static void s_imu_warm_restart(void) {
    sim_imu.ctrl8_left = 0x03;
    imu_mode_reads_true_values();
    EXPECT(sim_log_find("0x04: LSM6DSV32X (+-32 g)", 0, NULL), "misidentified after a warm restart");
}

static void s_imu_unknown_part(void) {
    sim_imu.ctrl8_reset = 0x10;
    sim_boot(fw);
    sim_run_ms(1500);
    EXPECT(sim_log_find("init FAILED, WHO_AM_I = 0x70 (expect 0x70), CTRL8 after reset = 0x10", 0, NULL),
           "unknown CTRL8 reset value not reported");
    EXPECT(!sim_log_find("acc ", 0, NULL), "data shown for an unknown part");
}

static void s_imu_wrong_1g(void) {
    sim_imu.acc_mg[2] = 1986;       // what board 1 showed with the wrong scale
    sim_boot(fw);
    sim_run_ms(1500);
    EXPECT(sim_log_find("1 g check FAIL", 0, NULL), "2 g at rest passed the 1 g check");
}

static void s_imu_missing(void) {
    sim_imu.fitted = false;
    sim_boot(fw);
    sim_run_ms(2500);
    EXPECT(sim_log_count("init FAILED, WHO_AM_I = 0x00") >= 2, "missing IMU not reported");
    EXPECT(sim_watchdog_fired_at() == 0, "watchdog reset while retrying the IMU");
}

static void s_imu_slow_reset(void) {
    sim_imu.reset_us = 4000;        // far slower than the real part, still inside the 10 ms poll
    sim_boot(fw);
    sim_run_ms(1500);
    EXPECT(sim_log_find("WHO_AM_I 0x70 OK", 0, NULL), "init failed with a 4 ms software reset");
}
#endif

#if HYPERION_MODE == HYPERION_MODE_ADC
static void s_adc_mode(void) {
    sim_vbat_mv = 12600;
    sim_motor_ma[0] = 1000;
    sim_motor_ma[1] = 250;
    sim_mcu_temp_c = 41.0;
    sim_boot(fw);
    sim_run_ms(600);
    const char *line = NULL;
    EXPECT(sim_log_find("VBAT raw", MS(100), &line), "no adc output");
    if (line) {
        printf("    %s\n", line);
        int raw, vbat, pin, ra, ia, rb, ib;
        float temp;
        int got = sscanf(line, "VBAT raw %d = %d mV (pin %d mV) | IPROPI A raw %d = %d mA | "
                               "IPROPI B raw %d = %d mA | MCU %f C", &raw, &vbat, &pin, &ra, &ia, &rb,
                         &ib, &temp);
        EXPECT(got == 8, "adc line not parsed");
        EXPECT(abs(vbat - 12600) <= 40, "VBAT %d mV, expected 12600", vbat);
        EXPECT(abs(ia - 1000) <= 5 && abs(ib - 250) <= 5, "currents %d / %d mA, expected 1000 / 250", ia, ib);
        EXPECT(fabsf(temp - 41.0f) < 1.0f, "MCU temperature %.1f, expected 41", temp);
    }
    BRIDGE(0, 0, 0, 0, 1000, "adc mode");
}
#endif

#if HYPERION_MODE == HYPERION_MODE_BLINK
static void s_blink_mode(void) {
    static const uint32_t pads[4] = {PIN_PWM1, PIN_PWM2, PIN_PWM3, PIN_PWM4};
    int toggles[5] = {0};
    int last[5] = {0};
    sim_boot(fw);
    sim_run_ms(50);
    for (int t = 0; t < 4000; t++) {
        sim_run_ms(1);
        for (int i = 0; i < 5; i++) {
            int v = i < 4 ? sim_pad_out(pads[i]) == LINE_HIGH : sim_led();
            toggles[i] += v != last[i] && t > 0;
            last[i] = v;
        }
    }
    for (int i = 0; i < 4; i++) {
        int expect = 8 << i;    // 1, 2, 4, 8 Hz for 4 s
        EXPECT(abs(toggles[i] - expect) <= 1, "PWM%d toggled %d times in 4 s, expected %d", i + 1,
               toggles[i], expect);
    }
    EXPECT(abs(toggles[4] - 8) <= 1, "LED toggled %d times in 4 s, expected 8", toggles[4]);
    EXPECT(sim_log_count("alive") >= 3, "no heartbeat on the console");
}
#endif

#if HYPERION_MODE == HYPERION_MODE_MOTOR
static void s_motor_mode(void) {
    sim_boot(fw);
    sim_run_ms(2100);
    BRIDGE(0, 0, 0, 0, 1000, "idle");
    sim_key('f');
    sim_run_ms(100);
    BRIDGE(0, 100, 0, 900, 0, "A forward 10 % slow decay");
    BRIDGE(1, 0, 0, 0, 1000, "B untouched");
    sim_key('d');
    sim_run_ms(50);
    BRIDGE(0, 100, 0, 0, 900, "A forward 10 % fast decay");
    sim_key('+');
    sim_key('+');
    sim_run_ms(50);
    BRIDGE(0, 200, 0, 0, 800, "A forward 20 %");
    sim_run_ms(MOTOR_TEST_RUN_MS);
    BRIDGE(0, 0, 0, 0, 1000, "auto stop");
    EXPECT(sim_log_find("auto stop", 0, NULL), "auto stop not logged");
    sim_key('b');
    sim_key('d');
    sim_key('r');
    sim_run_ms(100);
    BRIDGE(1, 0, 200, 800, 0, "B reverse 20 % slow decay");
    BRIDGE(0, 0, 0, 0, 1000, "A off while B runs");
    sim_key('x');
    sim_run_ms(20);
    BRIDGE(1, 0, 0, 1000, 0, "B brake");
    sim_key(' ');
    sim_run_ms(20);
    BRIDGE(1, 0, 0, 0, 1000, "B coast");
    for (int i = 0; i < 20; i++) {
        sim_key('+');
    }
    sim_key('f');
    sim_run_ms(100);
    BRIDGE(1, MOTOR_TEST_MAX_PERMILLE, 0, 1000 - MOTOR_TEST_MAX_PERMILLE, 0, "B at the duty limit");
}

// Brake <-> coast with the write at every phase of the PWM period: IN1 and IN2 must change
// together, one old and one new value would be a full-power pulse.
static void fw_brake_coast_sweep(void) {
    motor_init();
    motor_arm(true);
    for (int m = 0; m < MOTOR_COUNT; m++) {
        for (int i = 0; i < 400; i++) {     // moves on by about 20 of the 7500 ticks each time
            motor_brake((motor_id_t)m);
            sim_set_quantum(US(100));
            tight_loop_contents();
            motor_coast((motor_id_t)m);
            tight_loop_contents();
            sim_set_quantum(7390);          // plus the 2 x 65 ticks of the writes
            tight_loop_contents();
        }
    }
    sim_set_quantum(US(1));
    while (true) {
        tight_loop_contents();
    }
}

static void s_motor_paired_compare_writes(void) {
    sim_boot(fw_brake_coast_sweep);
    sim_run_ms(1000);
    const bridge_ev_t *ev;
    size_t n = sim_bridge_trace(&ev);
    int pulses[2] = {0}, brakes[2] = {0};
    for (size_t i = 0; i < n; i++) {
        pulses[ev[i].motor] += ev[i].b.fwd || ev[i].b.rev;
        brakes[ev[i].motor] += ev[i].b.brake == 1000;
    }
    for (int m = 0; m < 2; m++) {
        EXPECT(brakes[m] >= 400, "motor %c: only %d brake phases seen", 'A' + m, brakes[m]);
        EXPECT(pulses[m] == 0, "motor %c: %d drive pulses while switching brake and coast", 'A' + m,
               pulses[m]);
    }
}

// The stop key travels over USB: without a terminal the motor must not keep running.
static void motor_mode_usb_loss(bool *signal) {
    sim_boot(fw);
    sim_run_ms(2100);
    sim_key('f');
    sim_run_ms(100);
    BRIDGE(0, 100, 0, 900, 0, "A forward 10 %");
    *signal = false;
    uint64_t t = sim_now();
    sim_run_ms(100);
    uint64_t t_stop = both_bridges(t, false);
    EXPECT(t_stop && ms_of(t_stop - t) <= 10.0, "motor still driven 100 ms after USB was lost");
    *signal = true;
    sim_run_ms(500);
    EXPECT(!driven_between(t + MS(10), sim_now()), "motor started again when USB came back");
}
static void s_motor_usb_unplugged(void) { motor_mode_usb_loss(&sim_usb_host); }
static void s_motor_terminal_closed(void) { motor_mode_usb_loss(&sim_usb_terminal); }
// A key still in the USB buffer when the terminal closes must not start a motor later.
static void s_motor_stale_key(void) {
    sim_boot(fw);
    sim_run_ms(2100);
    sim_usb_terminal = false;
    sim_key('f');
    sim_run_ms(500);
    sim_usb_terminal = true;
    sim_run_ms(200);
    EXPECT(!driven_between(0, sim_now()), "a key from before the terminal closed started a motor");
    sim_key('f');
    sim_run_ms(100);
    BRIDGE(0, 100, 0, 900, 0, "a new key still works");
}
#endif

#if HYPERION_MODE == HYPERION_MODE_THERMAL
#if THERMAL_TEST_MAX_S >= 10 // this one drives for 7 s
static void s_thermal_mode(void) {
    sim_vbat_mv = 16800;
    sim_boot(fw);
    sim_run_ms(2100);
    sim_key('a');
    sim_run_ms(20);
    BRIDGE(0, 0, 0, 0, 1000, "before confirmation");
    sim_key('y');
    sim_motor_ma[0] = 1450;
    sim_run_ms(5000);
    BRIDGE(0, 1000, 0, 0, 0, "stall test running");
    BRIDGE(1, 0, 0, 0, 1000, "channel B not selected");
    uint64_t t_run = sim_log_find("t_ms,motor", 0, NULL);
    sim_motor_ma[0] = 0;            // thermal shutdown: the bridge goes high-impedance
    uint64_t t_tsd = sim_now();
    sim_run_ms(2000);
    const char *line = NULL;
    EXPECT(sim_log_find("# motor A TSD #1", t_tsd, &line), "thermal shutdown not detected");
    if (line) {
        printf("    %s (injected at %.0f ms)\n", line, ms_of(t_tsd - t_run));
        int at = 0, stall = 0;
        sscanf(line, "# motor A TSD #1 at %d ms (stall avg %d mA)", &at, &stall);
        EXPECT(abs(at - (int)ms_of(t_tsd - t_run)) <= 25, "TSD time %d ms, injected at %.0f ms", at,
               ms_of(t_tsd - t_run));
        EXPECT(abs(stall - 1450) <= 15, "stall current %d mA, expected 1450", stall);
    }
    sim_motor_ma[0] = 1450;
    sim_run_ms(500);
    EXPECT(sim_log_find("# motor A recovered", t_tsd, NULL), "recovery not detected");
    sim_key(' ');
    sim_run_ms(50);
    EXPECT(sim_log_find("aborted by user", 0, NULL), "space did not abort");
    BRIDGE(0, 0, 0, 0, 1000, "after abort");

    // Supply collapses during a run: the test must stop on its own.
    sim_key('2');
    sim_run_ms(20);
    sim_key('y');
    sim_run_ms(1000);
    BRIDGE(1, 1000, 0, 0, 0, "both channels");
    sim_vbat_mv = 5000;
    sim_run_ms(50);
    EXPECT(sim_log_find("VBAT below limit", 0, NULL), "undervoltage abort missing");
    BRIDGE(0, 0, 0, 0, 1000, "after undervoltage abort");
    BRIDGE(1, 0, 0, 0, 1000, "after undervoltage abort");
    EXPECT(sim_watchdog_fired_at() == 0, "watchdog reset during the thermal test");
}
#endif

// Nobody can press space once the port is closed: the stalled motor must not stay on.
static void s_thermal_usb_closed(void) {
    sim_vbat_mv = 7400;
    sim_motor_ma[0] = 1450;
    sim_boot(fw);
    sim_run_ms(100);
    sim_key('a');
    sim_key('y');
    sim_run_ms(1000);
    BRIDGE(0, 1000, 0, 0, 0, "stall test running");
    sim_usb_terminal = false;
    sim_run_ms(20);
    BRIDGE(0, 0, 0, 0, 1000, "USB port closed");
}

// Both channels stalled, A reaches the shutdown limit first: A must stay off while B runs on.
static void s_thermal_limit_per_channel(void) {
    sim_vbat_mv = 16800;
    sim_motor_ma[0] = sim_motor_ma[1] = 1450;
    sim_boot(fw);
    sim_run_ms(2100);
    sim_key('2');
    sim_run_ms(20);
    sim_key('y');
    sim_run_ms(1000);
    for (int i = 0; i < THERMAL_TEST_MAX_TSD; i++) {
        BRIDGE(0, 1000, 0, 0, 0, "A below its limit");
        sim_motor_ma[0] = 0;
        sim_run_ms(100);
        sim_motor_ma[0] = 1450;
        sim_run_ms(100);
    }
    BRIDGE(0, 0, 0, 0, 1000, "A at its limit");
    BRIDGE(1, 1000, 0, 0, 0, "B still running");
    for (int i = 0; i < THERMAL_TEST_MAX_TSD; i++) {
        sim_motor_ma[1] = 0;
        sim_run_ms(100);
        sim_motor_ma[1] = 1450;
        sim_run_ms(100);
    }
    BRIDGE(1, 0, 0, 0, 1000, "B at its limit");
    EXPECT(sim_log_find("stopped: TSD count limit", 0, NULL), "test did not end at the TSD limit");
}

static void s_thermal_usb_unplugged(void) {
    sim_vbat_mv = 16800;
    sim_motor_ma[0] = sim_motor_ma[1] = 1450;
    sim_boot(fw);
    sim_run_ms(2100);
    sim_key('2');
    sim_run_ms(20);
    sim_key('y');
    sim_run_ms(1000);
    BRIDGE(0, 1000, 0, 0, 0, "stall test running");
    sim_usb_host = false;
    uint64_t t = sim_now();
    sim_run_ms(1000);
    uint64_t t_stop = both_bridges(t, false);
    EXPECT(t_stop && ms_of(t_stop - t) <= 10.0, "stall test still running 1 s after USB was unplugged");
    // Unplugged between the selection and the confirmation: the question must be asked again.
    sim_usb_host = true;
    sim_run_ms(20);
    sim_key('a');
    sim_run_ms(20);
    sim_usb_host = false;
    sim_run_ms(20);
    sim_usb_host = true;
    sim_run_ms(20);
    sim_key('y');
    sim_run_ms(200);
    EXPECT(!driven_between(t + MS(10), sim_now()), "a selection from before the unplug was confirmed");
    EXPECT(sim_watchdog_fired_at() == 0, "watchdog reset while waiting for USB");
}
#endif

#if HYPERION_MODE == HYPERION_MODE_DEMO
static void demo_cmd(const char *s) {
    while (*s) {
        sim_key(*s++);
    }
    sim_key('\n');
}

// Keep sending a motor command the way the web page does.
static void demo_hold(const char *cmd, int ms) {
    for (int t = 0; t < ms; t += 50) {
        demo_cmd(cmd);
        sim_run_ms(50);
    }
}

typedef struct {
    float q[4], a[3], g[3], peak, vbat, ia, ib, mcu, imu;
    int da, db;
    unsigned flags;
} demo_t;

static demo_t demo_last(void) {
    demo_t d = {0};
    const char *line = NULL;
    unsigned long ms;
    EXPECT(sim_log_find("$T,", sim_now() - MS(15), &line), "no telemetry line");
    if (line) {
        int n = sscanf(line, "$T,%lu,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%d,%d,%f,%f,%u*",
                       &ms, &d.q[0], &d.q[1], &d.q[2], &d.q[3], &d.a[0], &d.a[1], &d.a[2], &d.g[0],
                       &d.g[1], &d.g[2], &d.peak, &d.vbat, &d.ia, &d.ib, &d.da, &d.db, &d.mcu,
                       &d.imu, &d.flags);
        EXPECT(n == 20, "telemetry line has %d of 20 fields: %s", n, line);
    }
    return d;
}

static void s_demo_telemetry(void) {
    sim_vbat_mv = 6000;
    sim_imu.acc_mg[0] = 0;
    sim_imu.acc_mg[1] = 707;        // rolled 45 degrees about X
    sim_imu.acc_mg[2] = 707;
    sim_imu.gyro_dps[0] = 1.4;
    sim_imu.gyro_dps[1] = 0;
    sim_imu.gyro_dps[2] = -0.7;
    sim_boot(fw);
    sim_run_ms(6000);
    demo_t d = demo_last();
    EXPECT(fabsf(d.q[0] - 0.924f) < 0.02f && fabsf(d.q[1] - 0.383f) < 0.02f,
           "45 deg roll gives q = %.3f %.3f %.3f %.3f", d.q[0], d.q[1], d.q[2], d.q[3]);
    EXPECT(fabsf(d.g[0]) < 0.15f && fabsf(d.g[2]) < 0.15f, "gyro bias left: %.2f %.2f", d.g[0], d.g[2]);
    EXPECT(fabsf(d.vbat - 6000) < 60, "VBAT %.0f mV, expected 6000", d.vbat);
    EXPECT((d.flags & 0x0F) == 0x03, "flags 0x%02X, expected IMU ok + calibrated", d.flags);
    float yaw0 = d.q[3];
    sim_run_ms(5000);
    d = demo_last();
    EXPECT(fabsf(d.q[3] - yaw0) < 0.01f, "heading drifts while still: %.4f to %.4f", yaw0, d.q[3]);
    EXPECT(sim_log_find("$H,hyperion-demo,1,70,9", 0, NULL), "no hello line with a ~960 Hz rate");
    BRIDGE(0, 0, 0, 0, 1000, "no command yet");
    BRIDGE(1, 0, 0, 0, 1000, "no command yet");
}

// LSM6DSV16X fitted instead of the 32X, identified by its CTRL8 reset value.
static void s_demo_imu_16g_part(void) {
    sim_vbat_mv = 6000;
    sim_imu.ctrl8_reset = 0x00;
    sim_imu.acc_mg[0] = sim_imu.acc_mg[1] = 0;
    sim_imu.acc_mg[2] = 1000;
    sim_boot(fw);
    sim_run_ms(4000);
    demo_t d = demo_last();
    EXPECT((d.flags & 0x83) == 0x83, "flags 0x%02X, expected 16 g part + calibrated", d.flags);
    EXPECT(fabsf(d.a[2] - 1000) < 5, "acc %.0f, expected 1000", d.a[2]);
}

// Readings doubled although the part looks like a 32X: gravity at rest corrects them.
static void s_demo_imu_16g(void) {
    sim_vbat_mv = 6000;
    sim_imu.acc_mg[0] = 0;
    sim_imu.acc_mg[1] = 1414;
    sim_imu.acc_mg[2] = 1414;
    sim_imu.gyro_dps[0] = 1.4;
    sim_imu.gyro_dps[1] = sim_imu.gyro_dps[2] = 0;
    sim_boot(fw);
    sim_run_ms(4000);
    demo_t d = demo_last();
    EXPECT((d.flags & 0x83) == 0x83, "flags 0x%02X, expected 16 g part + calibrated", d.flags);
    EXPECT(fabsf(d.a[1] - 707) < 5 && fabsf(d.a[2] - 707) < 5, "acc %.0f %.0f, expected 707 707",
           d.a[1], d.a[2]);
    EXPECT(fabsf(d.q[0] - 0.924f) < 0.02f && fabsf(d.q[1] - 0.383f) < 0.02f, "attitude %.3f %.3f",
           d.q[0], d.q[1]);
    EXPECT(fabsf(d.g[0]) < 0.15f, "gyro bias left: %.2f", d.g[0]);
}

static void s_demo_rotation(void) {
    sim_vbat_mv = 6000;
    sim_imu.acc_mg[0] = sim_imu.acc_mg[1] = 0;
    sim_imu.acc_mg[2] = 1000;
    sim_imu.gyro_dps[0] = sim_imu.gyro_dps[1] = sim_imu.gyro_dps[2] = 0;
    sim_boot(fw);
    sim_run_ms(4000);
    demo_t a = demo_last();
    sim_imu.gyro_dps[2] = 90;       // one second at 90 deg/s about the vertical axis
    sim_run_ms(1000);
    sim_imu.gyro_dps[2] = 0;
    sim_run_ms(100);
    demo_t b = demo_last();
    float deg = 2.0f * (atan2f(b.q[3], b.q[0]) - atan2f(a.q[3], a.q[0])) * 57.29578f;
    EXPECT(fabsf(deg - 90) < 1.5f, "turned %.1f deg, expected 90", deg);
}

static void s_demo_motor(void) {
    sim_vbat_mv = 6000;
    sim_boot(fw);
    sim_run_ms(2500);
    demo_hold("M,0,500", 600);
    BRIDGE(1, 500, 0, 500, 0, "M2 forward 50 %");
    BRIDGE(0, 0, 0, 0, 1000, "M1 untouched");
    demo_hold("M,0,-2000", 1000);
    BRIDGE(1, 0, 1000, 0, 0, "M2 full reverse, command clamped");
    demo_cmd("M,0,300,9x");         // malformed: ignored, does not feed the timeout either
    sim_run_ms(DEMO_HOST_TIMEOUT_MS + 400);
    BRIDGE(1, 0, 0, 0, 1000, "host went quiet");
    demo_hold("M,0,800", 500);
    demo_cmd("S");
    sim_run_ms(5);
    BRIDGE(1, 0, 0, 0, 1000, "stop command");
}

static void s_demo_note(void) {
    sim_vbat_mv = 6000;
    sim_boot(fw);
    sim_run_ms(2500);
    demo_cmd("N,1,440,200,300");
    sim_run_ms(50);
    BRIDGE(1, 200, 200, 0, 600, "M2 note: equal forward and reverse");
    demo_cmd("N,0,1000,150,100");   // motor A spreads over two PWM slices
    sim_run_ms(50);
    BRIDGE(0, 150, 150, 0, 700, "M1 note");
    sim_run_ms(400);
    BRIDGE(0, 0, 0, 0, 1000, "M1 note over");
    BRIDGE(1, 0, 0, 0, 1000, "M2 note over");
    demo_hold("M,250,250", 500);
    BRIDGE(0, 250, 0, 750, 0, "M1 drives normally after a note");
    BRIDGE(1, 250, 0, 750, 0, "M2 drives normally after a note");
    demo_cmd("N,1,100,5000,60000"); // limits: amplitude 400, 2 s
    sim_run_ms(100);
    BRIDGE(1, 400, 400, 0, 200, "note amplitude limit");
    sim_run_ms(2000);
    BRIDGE(1, 0, 0, 0, 1000, "note length limit");
}

// USB alone feeds almost 5 V to VBAT: the motors must not start, and must stop when the battery goes.
static void s_demo_no_battery(void) {
    sim_vbat_mv = VBAT_FROM_USB_MV;
    sim_boot(fw);
    uint64_t t = sim_now();
    sim_run_ms(2500);
    demo_hold("M,0,0", 200);
    demo_hold("M,0,600", 500);
    BRIDGE(1, 0, 0, 0, 1000, "USB power only");
    EXPECT(demo_last().flags & 4, "low battery flag missing on USB power");
    demo_cmd("N,1,440,200,500");
    sim_run_ms(50);
    EXPECT(!driven_between(t, sim_now()), "a motor ran on USB power");
    sim_vbat_mv = 6000;
    demo_hold("M,0,0", 500);
    demo_hold("M,0,600", 500);
    BRIDGE(1, 600, 0, 400, 0, "runs with a battery");
    sim_vbat_mv = VBAT_FROM_USB_MV;
    demo_hold("M,0,600", 300);
    BRIDGE(1, 0, 0, 0, 1000, "battery pulled while driving");
}

static void s_demo_protection(void) {
    sim_vbat_mv = 6000;
    sim_boot(fw);
    sim_run_ms(2500);
    demo_hold("M,0,600", 500);
    sim_motor_ma[1] = 1450;
    demo_hold("M,0,600", DEMO_STALL_MS + 500);
    BRIDGE(1, 0, 0, 0, 1000, "stalled motor is cut");
    EXPECT(demo_last().flags & 8, "stall flag missing");
    sim_motor_ma[1] = 0;
    demo_hold("M,0,600", 500);
    BRIDGE(1, 0, 0, 0, 1000, "stays off until zero is commanded");
    demo_hold("M,0,0", 100);
    demo_hold("M,0,600", 500);
    BRIDGE(1, 600, 0, 400, 0, "runs again after zero");
    sim_vbat_mv = 4000;
    demo_hold("M,0,600", 500);
    BRIDGE(1, 0, 0, 0, 1000, "low battery");
    EXPECT(demo_last().flags & 4, "low battery flag missing");
    demo_cmd("N,1,440,200,500");
    sim_run_ms(50);
    BRIDGE(1, 0, 0, 0, 1000, "no notes on a low battery");
    sim_vbat_mv = 6000;
    demo_hold("M,0,0", 500);
    demo_hold("M,0,600", 500);
    BRIDGE(1, 600, 0, 400, 0, "runs again on a good battery");
    EXPECT(sim_watchdog_fired_at() == 0, "watchdog reset in demo mode");
}

// Battery first, page later: the board must not sit waiting for a terminal.
static void s_demo_boot_without_usb(void) {
    sim_vbat_mv = 6000;
    sim_usb_terminal = false;
    sim_boot(fw);
    sim_run_ms(1000);
    uint64_t first = sim_log_find("$T,", 0, NULL);
    printf("    reset -> first telemetry: %.0f ms\n", first ? ms_of(first) : -1.0);
    EXPECT(first && ms_of(first) < 100, "no telemetry within 100 ms of reset");
    EXPECT((demo_last().flags & 0x03) == 0x03, "gyro not calibrated 1 s after reset");
}

static void s_demo_usb_closed(void) {
    sim_vbat_mv = 6000;
    sim_boot(fw);
    sim_run_ms(2500);
    demo_hold("M,0,600", 500);
    BRIDGE(1, 600, 0, 400, 0, "running before the port closes");
    sim_usb_terminal = false;
    demo_hold("M,0,600", 300);      // commands still in the buffer must not keep it running
    BRIDGE(1, 0, 0, 0, 1000, "USB port closed");
}

// Browser tab open but not reading: motors stay in control, telemetry comes back later.
static void s_demo_usb_stalled(void) {
    sim_vbat_mv = 6000;
    sim_boot(fw);
    sim_run_ms(2500);
    EXPECT(sim_usb_wait_max() == 0, "telemetry held up the loop for %.2f ms", ms_of(sim_usb_wait_max()));
    sim_usb_stalled = true;
    demo_hold("M,0,600", 1000);
    BRIDGE(1, 600, 0, 400, 0, "commands still work");
    demo_cmd("S");
    sim_run_ms(5);
    BRIDGE(1, 0, 0, 0, 1000, "stop still works");
    EXPECT(sim_usb_wait_max() == 0, "a stalled host held up the loop for %.2f ms", ms_of(sim_usb_wait_max()));
    sim_usb_stalled = false;
    sim_run_ms(100);
    demo_last();
}

// The PWM keeps its last output while a debugger halts the CPU: the watchdog must end it.
static void s_demo_debug_halt(void) {
    sim_vbat_mv = 6000;
    sim_boot(fw);
    sim_run_ms(2500);
    demo_hold("M,0,600", 500);
    BRIDGE(1, 600, 0, 400, 0, "running before the halt");
    sim_debug_halt();
    sim_run_ms(WATCHDOG_MS + 10);
    BRIDGE(1, 0, 0, 0, 1000, "debug halt");
}

static void s_demo_no_imu(void) {
    sim_vbat_mv = 6000;
    sim_imu.fitted = false;
    sim_boot(fw);
    sim_run_ms(4000);
    EXPECT(!(demo_last().flags & 1), "IMU reported although it is missing");
    demo_hold("M,0,400", 500);
    BRIDGE(1, 400, 0, 600, 0, "motor works without the IMU");
    // The IMU is retried once per second. A retry must not hold up the motor ramp.
    const bridge_ev_t *ev;
    size_t from = sim_bridge_trace(&ev);
    for (int i = 0; i < 4; i++) {
        demo_hold(i % 2 ? "M,0,1000" : "M,0,-1000", 700);
    }
    size_t to = sim_bridge_trace(&ev);
    int last = 400, jump = 0;
    for (size_t i = from; i < to; i++) {
        if (ev[i].motor == 1) {
            int duty = ev[i].b.fwd - ev[i].b.rev;
            jump = abs(duty - last) > jump ? abs(duty - last) : jump;
            last = duty;
        }
    }
    printf("    largest duty step while retrying the IMU: %d permille\n", jump);
    EXPECT(to > from + 100 && jump <= 3 * DEMO_SLEW_PERMILLE_PER_MS, "duty jumped by %d permille", jump);
    EXPECT(sim_watchdog_fired_at() == 0, "watchdog reset without the IMU");
}
#endif

#if HYPERION_MODE == HYPERION_MODE_MOTOR || HYPERION_MODE == HYPERION_MODE_THERMAL
static void s_test_mode_debug_halt(void) {
    sim_vbat_mv = 16800;
    sim_motor_ma[0] = 1450;
    sim_boot(fw);
    sim_run_ms(2100);
    sim_key(HYPERION_MODE == HYPERION_MODE_MOTOR ? 'f' : 'a');
    sim_run_ms(20);
    sim_key('y');
    sim_run_ms(100);
    uint64_t t = sim_now();
    EXPECT(sim_bridge(0).fwd > 0, "motor A not running");
    sim_debug_halt();
    sim_run_ms(2 * WATCHDOG_MS);
    uint64_t t_stop = both_bridges(t, false);
    EXPECT(t_stop && ms_of(t_stop - t) <= WATCHDOG_MS + 2.0, "motor still driven after a debug halt");
}
#endif
#if HYPERION_MODE == HYPERION_MODE_THERMAL && THERMAL_TEST_MAX_S < 10
static void s_thermal_time_limit(void) {
    sim_vbat_mv = 16800;
    sim_motor_ma[0] = 1450;
    sim_boot(fw);
    sim_run_ms(2100);
    sim_key('a');
    sim_run_ms(20);
    sim_key('y');
    sim_run_ms(THERMAL_TEST_MAX_S * 1000 - 500);
    BRIDGE(0, 1000, 0, 0, 0, "before the time limit");
    sim_run_ms(700);
    BRIDGE(0, 0, 0, 0, 1000, "after the time limit");
}
#endif

// --- runner -------------------------------------------------------------------------------------------------
typedef struct {
    const char *name;
    void (*fn)(void);
} scenario_t;

#define S(f) {#f, f}
static const scenario_t scenarios[] = {
#if IS_DRIVE
    S(s_boot_no_transmitter),
    S(s_no_receiver),
    S(s_arm_and_drive),
    S(s_stick_latency),
    S(s_throttle_latency),
    S(s_usb_stalled),
#if RC_PROTOCOL == RC_PROTOCOL_CRSF
    S(s_battery_telemetry),
#endif
    S(s_stick_held_at_power_up),
#if HAVE_WEAPON
    S(s_weapon_output),
    S(s_weapon_low_range_is_off),
#endif
    S(s_tx_off_no_pulses),
#if RC_PROTOCOL != RC_PROTOCOL_PWM
    S(s_tx_off_failsafe_flag),
#endif
    S(s_dropout_resume),
    S(s_resume_window_length),
    S(s_battery_removed_on_usb),
    S(s_battery_removed_slow_terminal),
    S(s_no_arming_on_usb_power),
#if DRIVE_LOW_VBAT_MV > 0
    S(s_low_battery_cutoff),
#else
    S(s_low_battery_without_usb),
#endif
    S(s_stalled_motor),
    S(s_receiver_hold_without_flag),
    S(s_no_imu),
#if AUTO_INVERT
    S(s_invert_flips),
    S(s_invert_at_power_up),
    S(s_invert_delay),
    S(s_invert_not_on_a_bump),
    S(s_invert_imu_lost),
#endif
#if HAVE_GYRO
    S(s_gyro_straight),
    S(s_gyro_straight_inverted),
    S(s_gyro_turn_rate),
    S(s_gyro_turn_rate_inverted),
    S(s_gyro_hit),
    S(s_gyro_never_moves_alone),
    S(s_gyro_wrong_wiring),
    S(s_gyro_fast_flip_180),
    S(s_gyro_fast_flip_270),
    S(s_gyro_fast_flip_360),
    S(s_gyro_fast_flip_540),
    S(s_gyro_fast_flip_900),
    S(s_gyro_imu_lost),
    S(s_gyro_imu_dead_miso),
    S(s_gyro_link_loss),
#endif
#if HYPERION_MODE == HYPERION_MODE_FAILSAFE
    S(s_watchdog),
#endif
    S(s_debug_halt_while_driving),
    S(s_timer_wrap_while_driving),
    S(s_timer_wrap_after_link_loss),
#if RC_PROTOCOL == RC_PROTOCOL_SBUS
    S(s_sbus_baud_tolerance),
    S(s_sbus_corrupt_frames),
#if RC_LOST_HOLD_MS > 0
    S(s_sbus_frame_lost),
    S(s_sbus_lost_after_failsafe),
    S(s_sbus_no_arming_on_held_values),
    S(s_sbus_weapon_one_low_frame),
    S(s_sbus_weapon_one_low_lost_frame),
    S(s_sbus_weapon_low_then_lost),
    S(s_sbus_weapon_low_before_dropout),
    S(s_sbus_lost_frames_from_power_up),
#endif
#endif
#if RC_PROTOCOL == RC_PROTOCOL_IBUS
    S(s_ibus_tx_off_stops_drive_and_weapon),
    S(s_ibus_wire_pulled_stops_weapon),
    S(s_ibus_corrupt_frames),
    S(s_ibus_zero_channel),
    S(s_ibus_needs_arm_switch),
#endif
#if RC_PROTOCOL == RC_PROTOCOL_PWM
    S(s_pwm_ch1_wire_break),
    S(s_pwm_ch2_wire_break),
    S(s_pwm_wires_break_in_turn),
#if RC_PWM_CONFIRM_US > 0
    S(s_pwm_ch1_pulse_cut_short),
    S(s_pwm_ch2_pulse_cut_short),
    S(s_pwm_contact_break),
#endif
    S(s_pwm_fast_stick),
    S(s_pwm_timer_wrap_dead_channel),
#endif
#if RC_CH_ARM >= 0
    S(s_arm_switch),
#if RC_PROTOCOL == RC_PROTOCOL_CRSF
    S(s_arm_switch_off_during_usb_stall),
#endif
#endif
#endif
#if HYPERION_MODE == HYPERION_MODE_RC
    S(s_rc_mode),
#endif
#if HYPERION_MODE == HYPERION_MODE_IMU
    S(s_imu_mode),
    S(s_imu_16g_part),
    S(s_imu_32g_range),
    S(s_imu_warm_restart),
    S(s_imu_unknown_part),
    S(s_imu_wrong_1g),
    S(s_imu_missing),
    S(s_imu_slow_reset),
#endif
#if HYPERION_MODE == HYPERION_MODE_ADC
    S(s_adc_mode),
#endif
#if HYPERION_MODE == HYPERION_MODE_BLINK
    S(s_blink_mode),
#endif
#if HYPERION_MODE == HYPERION_MODE_MOTOR
    S(s_motor_mode),
    S(s_motor_paired_compare_writes),
    S(s_motor_usb_unplugged),
    S(s_motor_terminal_closed),
    S(s_motor_stale_key),
#endif
#if HYPERION_MODE == HYPERION_MODE_THERMAL
#if THERMAL_TEST_MAX_S >= 10
    S(s_thermal_mode),
#endif
    S(s_thermal_limit_per_channel),
    S(s_thermal_usb_unplugged),
    S(s_thermal_usb_closed),
#endif
#if HYPERION_MODE == HYPERION_MODE_DEMO
    S(s_demo_telemetry),
    S(s_demo_imu_16g),
    S(s_demo_imu_16g_part),
    S(s_demo_rotation),
    S(s_demo_motor),
    S(s_demo_note),
    S(s_demo_no_battery),
    S(s_demo_protection),
    S(s_demo_boot_without_usb),
    S(s_demo_usb_closed),
    S(s_demo_usb_stalled),
    S(s_demo_no_imu),
    S(s_demo_debug_halt),
#endif
#if IS_DRIVE && RC_CH_ARM >= 0
    S(s_arm_switch_stops_weapon),
#endif
#if IS_DRIVE && RC_PROTOCOL == RC_PROTOCOL_PWM
    S(s_pwm_no_weapon_output),
    S(s_pwm_intermittent_wire),
    S(s_pwm_out_of_range),
#if RC_PWM_CONFIRM_US > 0
    S(s_pwm_alternating_jumps),
#endif
#endif
#if HYPERION_MODE == HYPERION_MODE_MOTOR || HYPERION_MODE == HYPERION_MODE_THERMAL
    S(s_test_mode_debug_halt),
#endif
#if HYPERION_MODE == HYPERION_MODE_THERMAL && THERMAL_TEST_MAX_S < 10
    S(s_thermal_time_limit),
#endif
};

int main(int argc, char **argv) {
    const char *only = NULL;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-v") == 0) {
            sim_echo = true;
        } else {
            only = argv[i];
        }
    }
    int failed = 0, ran = 0;
    for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
        if (only && !strstr(scenarios[i].name, only)) {
            continue;
        }
        printf("  %s\n", scenarios[i].name + 2);
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            sim_reset();
            scenarios[i].fn();
            if (sim_faults()) {
                fprintf(stderr, "  FAIL: %d simulator fault(s)\n", sim_faults());
                failures++;
            }
            fflush(stdout);
            _exit(failures ? 1 : 0);
        }
        int st = 0;
        waitpid(pid, &st, 0);
        ran++;
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) {
            printf("  ^^^ FAILED%s\n", WIFEXITED(st) ? "" : " (crashed)");
            failed++;
        }
    }
    printf("%d scenario(s), %d failed\n", ran, failed);
    return failed ? 1 : 0;
}
