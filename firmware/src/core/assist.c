// SPDX-License-Identifier: GPL-3.0-or-later
#include "assist.h"

#include <math.h>
#include <string.h>

#include "mixer.h"

#define SIDE_UP         0.5f    // |up| below this (steeper than 60 degrees) = on its side

// Direction check: only strong steering that has lasted DIR_LAG_S counts, so the time a robot
// needs to reverse a turn is not taken for a wrong direction.
#define DIR_STEER       300
#define DIR_LAG_S       0.10f
#define DIR_MIN_DPS     60.0f
#define PROVE_S         0.15f
#define SCORE_MAX_S     0.20f

#define HEADING_CMD_MAX 500.0f  // most the heading error may add, permille
#define SETTLE_DPS      40.0f   // after a turn, hold the heading once it is this slow
#define SETTLE_MAX_S    0.3f

static float clampf(float v, float limit) {
    return v > limit ? limit : v < -limit ? -limit : v;
}

void assist_init(assist_t *a) {
    memset(a, 0, sizeof(*a));
}

static void update_inverted(assist_t *a, const assist_cfg_t *cfg, const assist_in_t *in, float dt) {
    bool other_side = a->inverted ? in->up > SIDE_UP : in->up < -SIDE_UP;
    if (!in->attitude_ok || !other_side) {
        a->flip_t = 0.0f;
        return;
    }
    a->flip_t += dt;
    if (a->flip_t >= cfg->flip_s) {
        a->inverted = !a->inverted;
        a->flip_t = 0.0f;
    }
}

// Compares the steering sent in the last step with the turn rate the gyro sees.
static void check_direction(assist_t *a, float right_dps, float dt) {
    int dir = a->steer >= DIR_STEER ? 1 : a->steer <= -DIR_STEER ? -1 : 0;
    if (dir == 0 || dir != a->dir) {
        a->dir = dir;
        a->dir_t = 0.0f;
        return;
    }
    a->dir_t += dt;
    if (a->dir_t < DIR_LAG_S || fabsf(right_dps) < DIR_MIN_DPS) {
        return;
    }
    a->score_s = clampf(a->score_s + (right_dps * (float)dir > 0.0f ? dt : -dt), SCORE_MAX_S);
    if (a->score_s >= PROVE_S) {
        a->proven = true;
    } else if (a->score_s <= 0.0f) {
        a->proven = false;
    }
}

static int16_t gyro_steer(assist_t *a, const assist_cfg_t *cfg, int16_t steer, float right_dps,
                          float dt) {
    float stick = (float)steer / (float)CMD_MAX;
    float err = stick * cfg->max_dps - right_dps;
    int stick_dir = (steer > 0) - (steer < 0);
    if (stick_dir != a->stick_dir) {
        a->heading = 0.0f;      // an error left from the old command must not steer against the new
        a->stick_dir = stick_dir;
    }
    if (steer != 0) {
        a->holding = false;
        a->settle_t = 0.0f;
        a->heading += err * dt;
    } else if (a->holding) {
        a->heading += err * dt;
    } else {
        // Stick released (heading cleared above): stop the turn first, then hold the heading the
        // robot has by then.
        a->settle_t += dt;
        a->holding = fabsf(right_dps) < SETTLE_DPS || a->settle_t >= SETTLE_MAX_S;
    }
    if (cfg->kh > 0.0f) {
        a->heading = clampf(a->heading, HEADING_CMD_MAX / cfg->kh);
    }
    float out = cfg->ff * (float)steer + cfg->kp * err + cfg->kh * a->heading;
    return (int16_t)lrintf(clampf(out, (float)CMD_MAX));
}

void assist_update(assist_t *a, const assist_cfg_t *cfg, const assist_in_t *in, float dt) {
    update_inverted(a, cfg, in, dt);
    a->throttle = a->inverted && cfg->auto_invert ? (int16_t)-in->throttle : in->throttle;

    // Until `inverted` has followed a flip the sign of the turn rate is not known.
    bool side_known = in->attitude_ok && (a->inverted ? in->up < -SIDE_UP : in->up > SIDE_UP);
    // Turning right is clockwise from above: against the top axis upright, along it inverted.
    float right_dps = a->inverted ? in->yaw_dps : -in->yaw_dps;

    if (in->armed && side_known) {
        check_direction(a, right_dps, dt);
    } else {
        a->dir = 0;
    }

    a->gyro = !in->gyro_on              ? ASSIST_GYRO_OFF
              : a->proven               ? ASSIST_GYRO_READY
              : a->score_s <= -PROVE_S  ? ASSIST_GYRO_WRONG_WAY
                                        : ASSIST_GYRO_CHECKING;

    bool sticks_centred = in->throttle == 0 && in->steer == 0;
    if (in->armed && side_known && a->gyro == ASSIST_GYRO_READY && !sticks_centred) {
        a->steer = gyro_steer(a, cfg, in->steer, right_dps, dt);
    } else {
        a->steer = in->armed ? in->steer : 0;
        a->holding = false;
        a->stick_dir = 0;
        a->settle_t = 0.0f;
        a->heading = 0.0f;
    }
}

const char *assist_gyro_name(assist_gyro_t g) {
    switch (g) {
    case ASSIST_GYRO_OFF:       return "off";
    case ASSIST_GYRO_CHECKING:  return "checking";
    case ASSIST_GYRO_WRONG_WAY: return "WRONG WAY";
    case ASSIST_GYRO_READY:     return "ready";
    }
    return "?";
}
