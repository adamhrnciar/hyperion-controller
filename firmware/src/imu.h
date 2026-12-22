// SPDX-License-Identifier: GPL-3.0-or-later
// LSM6DSV32X 6-axis IMU on SPI0 (U6). Register map checked against ST's
// lsm6dsv32x-pid driver (lsm6dsv32x_reg.h) and datasheet DS13511 Rev 2.
//
// The LSM6DSV16X and LSM6DSV fit the same footprint and also answer 0x70 to WHO_AM_I, but
// their accelerometer range is half as large. imu_init() tells them apart by the reset value
// of CTRL8 and sets the range and scale to match, so callers only see mg.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LSM6DSV_WHO_AM_I_VALUE 0x70     // LSM6DSV32X, LSM6DSV16X and LSM6DSV

typedef enum {
    IMU_PART_UNKNOWN = 0,
    IMU_PART_LSM6DSV32X,        // +-32 g, the ordered part
    IMU_PART_LSM6DSV_16G,       // LSM6DSV16X or LSM6DSV, +-16 g
} imu_part_t;

typedef struct {
    int16_t gyro[3];    // x, y, z raw
    int16_t accel[3];   // x, y, z raw
    int16_t temp;       // raw
} imu_raw_t;

// SPI mode 3, soft reset, disable I2C/I3C, BDU on,
// accel 960 Hz at the part's largest range, gyro 960 Hz +-2000 dps, gyro data-ready on INT1.
// Returns false if WHO_AM_I does not read 0x70, the reset does not complete, or CTRL8 has a
// reset value that matches none of the known parts.
bool imu_init(void);
imu_part_t imu_part(void);
const char *imu_part_name(void);
uint8_t imu_ctrl8_reset_value(void);    // as read by the last imu_init()

uint8_t imu_who_am_i(void);
bool imu_data_ready(void);      // INT1 pin high (gyro data ready)
bool imu_read(imu_raw_t *out);  // burst read of temperature, gyro, accel

uint8_t imu_read_reg(uint8_t reg);
void imu_write_reg(uint8_t reg, uint8_t val);

// Conversions for the configured full scales.
float imu_accel_mg(int16_t raw);        // 0 until imu_init() has identified the part
static inline float imu_gyro_dps(int16_t raw) { return (float)raw * 0.070f; }   // +-2000 dps
static inline float imu_temp_c(int16_t raw) { return (float)raw / 256.0f + 25.0f; }
