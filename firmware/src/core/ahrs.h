// SPDX-License-Identifier: GPL-3.0-or-later
// 6-axis orientation filter (Mahony) with automatic gyro bias tracking.
// Portable: no SDK dependency.
//
// Frames: the quaternion rotates sensor coordinates into a world frame with Z up.
// Heading has no absolute reference (no magnetometer), so it starts at 0 and drifts slowly.

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float q[4];             // w, x, y, z
    float bias_dps[3];
    bool bias_ok;           // at least one still window seen since ahrs_init()
    bool still;             // the last completed window was still

    // current still-detection window
    float win_sum[3], win_min[3], win_max[3];
    float win_t;
    uint32_t win_n;
    bool win_acc_ok;
    float age_s;            // time since ahrs_init(), saturates
    float wrong_s;          // how long gravity has contradicted the estimate
    float relevel_s;        // time left of a fast re-levelling
} ahrs_t;

void ahrs_init(ahrs_t *a);

// acc in g, gyro in deg/s (raw, bias not removed), dt in seconds.
void ahrs_update(ahrs_t *a, const float acc_g[3], const float gyro_dps[3], float dt);

// World "up" in sensor coordinates, unit length.
void ahrs_up(const ahrs_t *a, float up[3]);

// False during the first second and while gravity contradicts the estimate, for example after a
// hit that turned the robot faster than the gyro can measure.
bool ahrs_settled(const ahrs_t *a);
