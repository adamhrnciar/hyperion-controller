// SPDX-License-Identifier: GPL-3.0-or-later
//
// Line protocol over USB CDC. Every line sent by the board is "$<body>*<XOR of body, 2 hex>".
//
//   $H,hyperion-demo,<version>,<WHO_AM_I hex>,<imu rate Hz>            once per second
//   $T,<ms>,<qw>,<qx>,<qy>,<qz>,<ax>,<ay>,<az> mg,<gx>,<gy>,<gz> dps,<peak |a| mg>,
//      <vbat mV>,<iA mA>,<iB mA>,<dutyA>,<dutyB> permille,<mcu C>,<imu C>,<flags>   100 Hz
//
// Commands, one per line:
//   M,<a>,<b>                motor targets, -1000..1000. Repeat at least every DEMO_HOST_TIMEOUT_MS,
//                            otherwise both motors stop.
//   N,<motor 0|1>,<hz>,<amplitude permille>,<ms>    play a note on a motor winding
//   L,<0 auto|1 off|2 on|3 blink>                   green status LED
//   S                        stop everything now
//
// The motors stop on their own when the host goes quiet, the USB port closes, the battery
// sags or is missing, or a motor stays close to the current limit. After a battery or stall
// stop the host has to command zero before the motor runs again.

#include "demo.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "console.h"
#include "imu.h"
#include "led.h"
#include "motor.h"
#include "sense.h"
#include "core/acc_scale.h"
#include "core/ahrs.h"

#include "hardware/watchdog.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

#define DEMO_VERSION    1
#define TELEMETRY_MS    10
#define IMU_RETRY_MS    1000
#define NOTE_MAX_MS     2000
#define NOTE_MAX_AMPL   400

enum {
    FLAG_IMU_OK     = 1 << 0,
    FLAG_CALIBRATED = 1 << 1,   // gyro bias measured
    FLAG_LOW_BATT   = 1 << 2,   // motors blocked: VBAT too low or missing
    FLAG_STALL      = 1 << 3,   // motors blocked: too long near the current limit
    FLAG_NOTE       = 1 << 4,
    FLAG_HOST       = 1 << 5,   // fresh motor commands from the host
    FLAG_LED        = 1 << 6,
    FLAG_IMU_16G    = 1 << 7,   // the fitted IMU has the +-16 g range (LSM6DSV16X or LSM6DSV)
};

typedef struct {
    int target;         // commanded, permille
    int duty;           // after the slew limit
    float ma;           // filtered current
    uint32_t stall_ms;
    uint32_t note_until;
    bool note;
} demo_motor_t;

static demo_motor_t mot[MOTOR_COUNT];
static bool low_batt, stalled;
static float vbat_mv;
static uint32_t low_ms;
static uint32_t last_cmd_ms;
static bool host_seen;
static int led_mode;

static uint32_t now_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

static int clampi(int v, int lo, int hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

// Dropped when the host does not read: the motors must not wait for it.
static void send_line(const char *body) {
    if (!console_has_room((uint32_t)strlen(body) + 6)) {
        return;
    }
    uint8_t x = 0;
    for (const char *p = body; *p; p++) {
        x ^= (uint8_t)*p;
    }
    printf("$%s*%02X\n", body, x);
}

static void note_stop(int m) {
    if (mot[m].note) {
        mot[m].note = false;
        motor_tone_stop((motor_id_t)m);
    }
}

static void stop_now(void) {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        note_stop(m);
        mot[m].target = 0;
        mot[m].duty = 0;
        motor_coast((motor_id_t)m);
    }
}

// --- commands ----------------------------------------------------------------

// Reads up to n comma-separated integers after the command letter. Returns how many.
static int parse_ints(const char *s, long *out, int n) {
    int got = 0;
    while (got < n && *s == ',') {
        char *end;
        long v = strtol(s + 1, &end, 10);
        if (end == s + 1) {
            break;
        }
        out[got++] = v;
        s = end;
    }
    return *s == '\0' ? got : -1;       // trailing garbage: reject the whole line
}

static void handle_line(const char *s, uint32_t t) {
    long v[4];
    int n = parse_ints(s + 1, v, 4);
    switch (s[0]) {
    case 'M':
        if (n != 2) {
            return;
        }
        for (int m = 0; m < MOTOR_COUNT; m++) {
            mot[m].target = clampi((int)v[m], -DEMO_MAX_PERMILLE, DEMO_MAX_PERMILLE);
        }
        if (mot[0].target == 0 && mot[1].target == 0) {
            stalled = false;
            if (vbat_mv > DEMO_VBAT_OK_MV) {
                low_batt = false;
            }
        }
        last_cmd_ms = t;
        host_seen = true;
        break;
    case 'N':
        if (n != 4 || v[0] < 0 || v[0] >= MOTOR_COUNT || v[1] <= 0 || v[3] <= 0 || low_batt ||
            stalled) {
            return;
        }
        mot[v[0]].target = 0;
        mot[v[0]].duty = 0;
        mot[v[0]].note = true;
        mot[v[0]].note_until = t + (uint32_t)clampi((int)v[3], 1, NOTE_MAX_MS);
        motor_tone((motor_id_t)v[0], (uint32_t)clampi((int)v[1], 100, 5000),
                   (uint16_t)clampi((int)v[2], 0, NOTE_MAX_AMPL));
        break;
    case 'L':
        if (n == 1) {
            led_mode = clampi((int)v[0], 0, 3);
        }
        break;
    case 'S':
        if (n == 0) {
            stop_now();
        }
        break;
    default:
        break;
    }
}

static void poll_commands(uint32_t t) {
    static char line[48];
    static size_t len;
    static bool overflow;
    int c;
    while ((c = getchar_timeout_us(0)) >= 0) {
        if (c == '\n' || c == '\r') {
            line[len] = '\0';
            if (len && !overflow) {
                handle_line(line, t);
            }
            len = 0;
            overflow = false;
        } else if (len < sizeof(line) - 1) {
            line[len++] = (char)c;
        } else {
            overflow = true;
        }
    }
}

// --- motors, once per millisecond ----------------------------------------------

static void motor_tick(uint32_t t, uint32_t dt) {
    vbat_mv += ((float)sense_vbat_mv() - vbat_mv) / 32.0f;
    low_ms = vbat_mv < DEMO_VBAT_MIN_MV ? low_ms + dt : 0;
    if (low_ms > 150) {
        low_batt = true;
    }

    bool host_ok = host_seen && t - last_cmd_ms < DEMO_HOST_TIMEOUT_MS && stdio_usb_connected();
    for (int m = 0; m < MOTOR_COUNT; m++) {
        demo_motor_t *d = &mot[m];
        d->ma += ((float)sense_motor_ma((motor_id_t)m) - d->ma) / 32.0f;
        d->stall_ms = d->ma > DEMO_STALL_MA ? d->stall_ms + dt : 0;
        if (d->stall_ms > DEMO_STALL_MS) {
            stalled = true;
        }
    }
    for (int m = 0; m < MOTOR_COUNT; m++) {
        demo_motor_t *d = &mot[m];
        if (low_batt || stalled) {
            note_stop(m);
            d->target = 0;
            d->duty = 0;
        }
        if (d->note) {
            if ((int32_t)(t - d->note_until) >= 0 || d->target != 0 || !stdio_usb_connected()) {
                note_stop(m);
            } else {
                continue;
            }
        }
        if (!host_ok) {
            d->target = 0;
        }
        // Slew limit: gentle on the batteries and on whatever is bolted to the shaft.
        int step = DEMO_SLEW_PERMILLE_PER_MS * (int)dt;
        d->duty = clampi(d->target, d->duty - step, d->duty + step);
        motor_set((motor_id_t)m, (int16_t)d->duty);
    }
}

// --- main loop -------------------------------------------------------------------

static void led_tick(uint32_t t, bool imu_ok) {
    switch (led_mode) {
    case 1:  led_set(false); break;
    case 2:  led_set(true); break;
    case 3:  led_set((t / 100) % 2); break;
    default: led_set(imu_ok ? t % 2000 < 120 || (t % 2000 > 240 && t % 2000 < 360)  // heartbeat
                            : (t / 100) % 2); break;
    }
}

void mode_demo(void) {
    ahrs_t ahrs;
    acc_scale_t scale;
    imu_raw_t raw = {0};
    bool imu_ok = false;
    uint32_t imu_try = 0, imu_last_ms = 0;
    uint64_t imu_last_us = 0;
    uint32_t samples = 0, rate = 0;
    float peak_mg = 0.0f;

    ahrs_init(&ahrs);
    acc_scale_init(&scale);
    vbat_mv = (float)sense_vbat_mv();
    low_batt = vbat_mv <= DEMO_VBAT_OK_MV;  // on USB power the motors never start
    motor_arm(true);
    uint32_t last_tick = now_ms(), last_tx = last_tick, last_hello = last_tick;

    while (true) {
        watchdog_update();
        uint32_t t = now_ms();
        poll_commands(t);

        if (!imu_ok && (imu_try == 0 || t - imu_try >= IMU_RETRY_MS)) {
            imu_try = t ? t : 1;
            imu_ok = imu_init();
            if (imu_ok) {
                ahrs_init(&ahrs);
                imu_last_us = time_us_64();
                imu_last_ms = t;
            }
        }
        if (imu_ok && imu_data_ready()) {
            imu_read(&raw);
            uint64_t us = time_us_64();
            float dt = (float)(us - imu_last_us) * 1e-6f;
            imu_last_us = us;
            imu_last_ms = t;
            samples++;
            float acc[3], gyro[3];
            for (int i = 0; i < 3; i++) {
                acc[i] = imu_accel_mg(raw.accel[i]) * 0.001f;
                gyro[i] = imu_gyro_dps(raw.gyro[i]);
            }
            if (acc_scale_update(&scale, acc, gyro)) {
                ahrs_init(&ahrs);
            }
            for (int i = 0; i < 3; i++) {
                acc[i] *= scale.scale;
            }
            peak_mg = fmaxf(peak_mg, 1000.0f * sqrtf(acc[0] * acc[0] + acc[1] * acc[1] +
                                                     acc[2] * acc[2]));
            ahrs_update(&ahrs, acc, gyro, dt < 0.02f ? dt : 0.02f);
        } else if (imu_ok && t - imu_last_ms > 200) {
            imu_ok = false;             // no data-ready for 200 ms: start over
        }

        if (t != last_tick) {
            motor_tick(t, t - last_tick);
            led_tick(t, imu_ok);
            last_tick = t;
        }

        char b[224];
        if (t - last_hello >= 1000) {
            rate = samples * 1000u / (t - last_hello);
            samples = 0;
            last_hello = t;
            snprintf(b, sizeof(b), "H,hyperion-demo,%d,%02X,%lu", DEMO_VERSION,
                     imu_ok ? LSM6DSV_WHO_AM_I_VALUE : imu_who_am_i(), (unsigned long)rate);
            send_line(b);
        }
        if (t - last_tx >= TELEMETRY_MS) {
            last_tx = t;
            bool host_ok = host_seen && t - last_cmd_ms < DEMO_HOST_TIMEOUT_MS;
            unsigned flags = (imu_ok ? FLAG_IMU_OK : 0u) | (ahrs.bias_ok ? FLAG_CALIBRATED : 0u) |
                             (low_batt ? FLAG_LOW_BATT : 0u) | (stalled ? FLAG_STALL : 0u) |
                             (mot[0].note || mot[1].note ? FLAG_NOTE : 0u) |
                             (host_ok ? FLAG_HOST : 0u) |
                             (gpio_get(PIN_LED_STATUS) ? FLAG_LED : 0u) |
                             (imu_part() == IMU_PART_LSM6DSV_16G || scale.scale < 1.0f ? FLAG_IMU_16G : 0u);
            snprintf(b, sizeof(b),
                     "T,%lu,%.4f,%.4f,%.4f,%.4f,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,"
                     "%d,%d,%.1f,%.1f,%u",
                     (unsigned long)t, (double)ahrs.q[0], (double)ahrs.q[1], (double)ahrs.q[2],
                     (double)ahrs.q[3], (double)(imu_accel_mg(raw.accel[0]) * scale.scale),
                     (double)(imu_accel_mg(raw.accel[1]) * scale.scale),
                     (double)(imu_accel_mg(raw.accel[2]) * scale.scale),
                     (double)(imu_gyro_dps(raw.gyro[0]) - ahrs.bias_dps[0]),
                     (double)(imu_gyro_dps(raw.gyro[1]) - ahrs.bias_dps[1]),
                     (double)(imu_gyro_dps(raw.gyro[2]) - ahrs.bias_dps[2]), (double)peak_mg,
                     (double)vbat_mv, (double)mot[0].ma, (double)mot[1].ma, mot[0].duty,
                     mot[1].duty, (double)sense_mcu_temp_c(), (double)imu_temp_c(raw.temp), flags);
            send_line(b);
            peak_mg = 0.0f;
        }
    }
}
