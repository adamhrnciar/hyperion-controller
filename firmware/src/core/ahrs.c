// SPDX-License-Identifier: GPL-3.0-or-later
#include "ahrs.h"

#include <math.h>
#include <string.h>

#define DEG2RAD         0.017453293f
#define KP_RUN          0.8f    // accelerometer correction, 1/s
#define KP_START        8.0f    // fast levelling right after power-up
#define START_S         1.0f
#define ACC_GATE_G      0.15f   // trust the accelerometer only when |a| is this close to 1 g

#define STILL_WIN_S     0.5f
#define STILL_RANGE_DPS 2.0f    // peak-to-peak rate allowed in a still window
#define BIAS_MAX_DPS    10.0f   // a larger steady rate is real rotation, not bias

static void window_reset(ahrs_t *a) {
    for (int i = 0; i < 3; i++) {
        a->win_sum[i] = 0.0f;
        a->win_min[i] = 1e9f;
        a->win_max[i] = -1e9f;
    }
    a->win_t = 0.0f;
    a->win_n = 0;
    a->win_acc_ok = true;
}

void ahrs_init(ahrs_t *a) {
    memset(a, 0, sizeof(*a));
    a->q[0] = 1.0f;
    window_reset(a);
}

static void track_bias(ahrs_t *a, const float gyro[3], bool acc_ok, float dt) {
    for (int i = 0; i < 3; i++) {
        a->win_sum[i] += gyro[i];
        a->win_min[i] = fminf(a->win_min[i], gyro[i]);
        a->win_max[i] = fmaxf(a->win_max[i], gyro[i]);
    }
    a->win_acc_ok = a->win_acc_ok && acc_ok;
    a->win_n++;
    a->win_t += dt;
    if (a->win_t < STILL_WIN_S) {
        return;
    }
    bool still = a->win_acc_ok;
    float mean[3];
    for (int i = 0; i < 3; i++) {
        mean[i] = a->win_sum[i] / (float)a->win_n;
        still = still && a->win_max[i] - a->win_min[i] < STILL_RANGE_DPS &&
                fabsf(mean[i]) < BIAS_MAX_DPS;
    }
    a->still = still;
    if (still) {
        float k = a->bias_ok ? 0.3f : 1.0f;     // take the first window as it is, then smooth
        for (int i = 0; i < 3; i++) {
            a->bias_dps[i] += k * (mean[i] - a->bias_dps[i]);
        }
        a->bias_ok = true;
    }
    window_reset(a);
}

void ahrs_update(ahrs_t *a, const float acc[3], const float gyro[3], float dt) {
    float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    bool acc_ok = fabsf(norm - 1.0f) < ACC_GATE_G;
    track_bias(a, gyro, acc_ok, dt);

    float w[3];
    for (int i = 0; i < 3; i++) {
        w[i] = (gyro[i] - a->bias_dps[i]) * DEG2RAD;
    }

    float *q = a->q;
    bool starting = a->age_s < START_S;
    if (acc_ok || (starting && norm > 0.5f)) {
        float ax = acc[0] / norm, ay = acc[1] / norm, az = acc[2] / norm;
        // World "up" seen from the sensor, according to the current estimate.
        float vx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
        float vy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
        float vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
        float kp = starting ? KP_START : KP_RUN;
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;
        if (vx * ax + vy * ay + vz * az < -0.99f) {
            ex += 0.2f;     // exactly upside down: the cross product vanishes, give it a push
        }
        w[0] += kp * ex;
        w[1] += kp * ey;
        w[2] += kp * ez;
    }
    if (starting) {
        a->age_s += dt;
    }

    float h = 0.5f * dt;
    float p0 = q[0], p1 = q[1], p2 = q[2], p3 = q[3];
    q[0] += h * (-p1 * w[0] - p2 * w[1] - p3 * w[2]);
    q[1] += h * (p0 * w[0] + p2 * w[2] - p3 * w[1]);
    q[2] += h * (p0 * w[1] - p1 * w[2] + p3 * w[0]);
    q[3] += h * (p0 * w[2] + p1 * w[1] - p2 * w[0]);
    float n = 1.0f / sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; i++) {
        q[i] *= n;
    }
}
