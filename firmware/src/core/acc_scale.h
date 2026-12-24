// SPDX-License-Identifier: GPL-3.0-or-later
// Tells an LSM6DSV16X from an LSM6DSV32X. Portable, no SDK dependency.
//
// Both parts have the same WHO_AM_I and registers, but the 16X has half the accelerometer
// range for the same setting, so every reading comes out doubled. Only gravity tells them
// apart: a board at rest that reads 2 g carries the 16X.

#pragma once

#include <stdbool.h>

typedef struct {
    float scale;            // multiply readings by this: 1.0 (32X, or not known yet) or 0.5 (16X)
    int n;                  // samples in the current window
    float sum, lo, hi;      // |acc|, g
    float glo[3], ghi[3];   // gyro range, deg/s
} acc_scale_t;

void acc_scale_init(acc_scale_t *s);

// Feed every sample: acc in g at the 32X scale, gyro in deg/s. Returns true when scale changed.
bool acc_scale_update(acc_scale_t *s, const float acc_g[3], const float gyro_dps[3]);
