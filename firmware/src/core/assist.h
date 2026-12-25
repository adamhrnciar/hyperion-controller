// SPDX-License-Identifier: GPL-3.0-or-later
// Driving help from the IMU: auto-invert and gyro steering. Portable, no SDK dependency.
//
// Auto-invert: a robot lying on its back drives on the other side of its wheels, so forward
// becomes backward while left and right stay correct as seen from above. Reversing the throttle
// alone therefore makes the sticks work as before.
//
// Gyro steering: the steering stick sets a turn rate, and with the stick centred the robot keeps
// its heading while it drives. Rules:
//   - with both sticks centred it does nothing: the gyro alone never starts a motor
//   - it takes over only after plain steering has shown that the robot turns the way it is told.
//     Swapped motor wires would otherwise turn the correction into an uncontrolled spin. The same check runs all the time and hands back to plain steering.
//   - without a trusted attitude, or on its side, the robot steers as if there were no gyro

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool auto_invert;
    float flip_s;       // upside down (or upright again) this long before the throttle changes
    float max_dps;      // turn rate at full steering stick
    float ff;           // share of the stick that goes straight to the motors, 0..1
    float kp;           // permille per deg/s of turn rate error
    float kh;           // permille per degree of heading error
} assist_cfg_t;

typedef struct {
    bool attitude_ok;   // up and yaw_dps are fresh and trusted
    float up;           // how far the robot's top points up: 1 upright, 0 on its side, -1 inverted
    float yaw_dps;      // about the robot's own top axis, counter-clockwise seen from its top
    bool armed;
    bool gyro_on;       // gyro steering wanted
    int16_t throttle;   // from the sticks, permille
    int16_t steer;      // from the sticks, permille, positive = right
} assist_in_t;

typedef enum {
    ASSIST_GYRO_OFF = 0,
    ASSIST_GYRO_CHECKING,   // wanted, but the turning direction is not confirmed yet
    ASSIST_GYRO_WRONG_WAY,  // the robot turns against the steering command
    ASSIST_GYRO_READY,
} assist_gyro_t;

typedef struct {
    // results
    int16_t throttle, steer;    // for the mixer
    bool inverted;
    assist_gyro_t gyro;

    // internal
    float flip_t;
    int dir;            // side of the last strong steering output, 0 = none
    float dir_t;        // how long it has lasted
    float score_s;      // evidence that the robot turns the way it is told
    bool proven;
    bool holding;
    int stick_dir;      // side of the steering stick in the last step
    float settle_t;
    float heading;      // heading error, degrees, positive = robot must turn right
} assist_t;

void assist_init(assist_t *a);
void assist_update(assist_t *a, const assist_cfg_t *cfg, const assist_in_t *in, float dt);
const char *assist_gyro_name(assist_gyro_t g);
