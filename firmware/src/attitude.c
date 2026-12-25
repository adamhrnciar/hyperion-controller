// SPDX-License-Identifier: GPL-3.0-or-later
#include "attitude.h"

#include <string.h>

#include "pico/time.h"

#define RETRY_MS    1000
#define SILENT_MS   200     // no data-ready for this long: start over

// A broken MISO line reads all zeros or all ones while INT1 may go on pulsing.
static bool dead_bus(const imu_raw_t *r) {
    bool zeros = true, ones = true;
    for (int i = 0; i < 3; i++) {
        zeros = zeros && r->gyro[i] == 0 && r->accel[i] == 0;
        ones = ones && r->gyro[i] == -1 && r->accel[i] == -1;
    }
    return zeros || ones;
}

void attitude_init(attitude_t *a) {
    memset(a, 0, sizeof(*a));
    ahrs_init(&a->ahrs);
    acc_scale_init(&a->scale);
}

bool attitude_poll(attitude_t *a, uint32_t now_ms) {
    if (!a->ok && (!a->tried || now_ms - a->try_ms >= RETRY_MS)) {
        a->tried = true;
        a->try_ms = now_ms;
        a->ok = imu_init();
        if (a->ok) {
            ahrs_init(&a->ahrs);
            a->last_us = time_us_64();
            a->last_ms = now_ms;
        }
    }
    if (!a->ok) {
        return false;
    }
    imu_raw_t raw;
    if (!imu_data_ready() || !imu_read(&raw) || dead_bus(&raw)) {
        a->ok = now_ms - a->last_ms <= SILENT_MS;
        return false;
    }
    a->raw = raw;
    uint64_t us = time_us_64();
    float dt = (float)(us - a->last_us) * 1e-6f;
    a->last_us = us;
    a->last_ms = now_ms;
    a->samples++;
    for (int i = 0; i < 3; i++) {
        a->acc_g[i] = imu_accel_mg(a->raw.accel[i]) * 0.001f;
        a->gyro_dps[i] = imu_gyro_dps(a->raw.gyro[i]);
    }
    if (acc_scale_update(&a->scale, a->acc_g, a->gyro_dps)) {
        ahrs_init(&a->ahrs);
    }
    for (int i = 0; i < 3; i++) {
        a->acc_g[i] *= a->scale.scale;
    }
    ahrs_update(&a->ahrs, a->acc_g, a->gyro_dps, dt < 0.02f ? dt : 0.02f);
    return true;
}
