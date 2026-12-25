// SPDX-License-Identifier: GPL-3.0-or-later
#include "ahrs.h"

#include <math.h>
#include <string.h>

#define DEG2RAD         0.017453293f
#define KP_RUN          0.8f    // accelerometer correction, 1/s
#define KP_START        8.0f    // fast levelling right after power-up
#define START_S         1.0f
#define ACC_GATE_G      0.15f   // trust the accelerometer only when |a| is this close to 1 g
// Driving forces tilt an accelerometer reading that passes the gate by at most 30 degrees. More
// than 45 degrees off for WRONG_S means that the estimate itself is wrong: level fast again.
#define WRONG_COS       0.7f
#define WRONG_S         0.15f
#define RELEVEL_S       0.8f
#define DOUBT_S         0.03f   // not settled after this much contradiction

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

void ahrs_up(const ahrs_t *a, float up[3]) {
    const float *q = a->q;
    up[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    up[1] = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    up[2] = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
}

bool ahrs_settled(const ahrs_t *a) {
    return a->age_s >= START_S && a->relevel_s <= 0.0f && a->wrong_s < DOUBT_S;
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
        float up[3];
        ahrs_up(a, up);
        float vx = up[0], vy = up[1], vz = up[2];
        float agree = vx * ax + vy * ay + vz * az;
        if (!starting && a->relevel_s <= 0.0f) {
            a->wrong_s = agree < WRONG_COS ? a->wrong_s + dt : 0.0f;
            if (a->wrong_s >= WRONG_S) {
                a->wrong_s = 0.0f;
                a->relevel_s = RELEVEL_S;
            }
        }
        float kp = starting || a->relevel_s > 0.0f ? KP_START : KP_RUN;
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;
        if (agree < -0.99f) {
            // Exactly upside down the cross product vanishes: push about an axis across "up".
            if (fabsf(vx) < 0.7f) {
                ex += 0.2f;
            } else {
                ey += 0.2f;
            }
        }
        w[0] += kp * ex;
        w[1] += kp * ey;
        w[2] += kp * ez;
        // Both times run only while gravity is visible, and re-levelling ends only once the
        // estimate agrees with it.
        if (starting) {
            a->age_s += dt;
        } else if (a->relevel_s > dt || agree >= WRONG_COS) {
            a->relevel_s = fmaxf(a->relevel_s - dt, 0.0f);
        }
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
