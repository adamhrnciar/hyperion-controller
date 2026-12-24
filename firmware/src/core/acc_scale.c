// SPDX-License-Identifier: GPL-3.0-or-later
#include "acc_scale.h"

#include <math.h>
#include <string.h>

#define WINDOW          240     // samples, 0.25 s at 960 Hz
#define STILL_ACC_G     0.15f   // peak-to-peak inside a still window
#define STILL_GYRO_DPS  2.0f
#define BIAS_MAX_DPS    10.0f   // a larger steady rate is a spin, not a board at rest

void acc_scale_init(acc_scale_t *s) {
    memset(s, 0, sizeof(*s));
    s->scale = 1.0f;
}

bool acc_scale_update(acc_scale_t *s, const float acc[3], const float gyro[3]) {
    float mag = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (s->n == 0) {
        s->sum = 0.0f;
        s->lo = s->hi = mag;
        memcpy(s->glo, gyro, sizeof(s->glo));
        memcpy(s->ghi, gyro, sizeof(s->ghi));
    }
    s->sum += mag;
    s->lo = fminf(s->lo, mag);
    s->hi = fmaxf(s->hi, mag);
    bool still = s->hi - s->lo < STILL_ACC_G;
    for (int i = 0; i < 3; i++) {
        s->glo[i] = fminf(s->glo[i], gyro[i]);
        s->ghi[i] = fmaxf(s->ghi[i], gyro[i]);
        still = still && s->ghi[i] - s->glo[i] < STILL_GYRO_DPS &&
                s->glo[i] > -BIAS_MAX_DPS && s->ghi[i] < BIAS_MAX_DPS;
    }
    if (++s->n < WINDOW) {
        return false;
    }
    s->n = 0;
    float mean = s->sum / WINDOW;
    float want = s->scale;
    if (still && mean > 1.8f && mean < 2.2f) {
        want = 0.5f;
    } else if (still && mean > 0.9f && mean < 1.1f) {
        want = 1.0f;
    }
    bool changed = want != s->scale;
    s->scale = want;
    return changed;
}
