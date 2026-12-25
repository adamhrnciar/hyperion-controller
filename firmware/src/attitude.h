// SPDX-License-Identifier: GPL-3.0-or-later
// IMU with its attitude filter: start-up, retries, range check and orientation.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "imu.h"
#include "core/acc_scale.h"
#include "core/ahrs.h"

typedef struct {
    bool ok;                // the IMU answers and delivers samples
    imu_raw_t raw;
    float acc_g[3];
    float gyro_dps[3];      // bias not removed, see ahrs.bias_dps
    ahrs_t ahrs;
    acc_scale_t scale;
    uint32_t samples;       // counts up with every sample
    uint32_t last_ms;       // time of the last sample

    bool tried;
    uint32_t try_ms;        // time of the last start attempt
    uint64_t last_us;
} attitude_t;

void attitude_init(attitude_t *a);

// Call at least once per millisecond. Reads one sample if there is one and returns true. A missing
// IMU is retried once per second; a retry that finds one takes a few ms.
bool attitude_poll(attitude_t *a, uint32_t now_ms);
