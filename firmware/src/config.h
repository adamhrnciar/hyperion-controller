// SPDX-License-Identifier: GPL-3.0-or-later
// Build-time configuration. Every value can be overridden from CMake with
// -D<NAME>=<value> (see firmware/README.md).

#pragma once

// --- Firmware mode -------------------------------------------------------------
// CMake builds one executable per mode (hyperion_<mode>.uf2) and sets HYPERION_MODE.
#define HYPERION_MODE_DRIVE     0   // normal firmware: RC -> arming -> tank mix -> motors
#define HYPERION_MODE_BLINK     1   // LED + PWM pad toggle, console heartbeat
#define HYPERION_MODE_ADC       2   // VBAT, IPROPI and MCU temperature readout
#define HYPERION_MODE_RC        3   // receiver decode, no motors
#define HYPERION_MODE_IMU       4   // LSM6DSV32X WHO_AM_I and data
#define HYPERION_MODE_MOTOR     5   // interactive single-channel motor test over USB
#define HYPERION_MODE_FAILSAFE  6   // drive firmware with verbose arming/failsafe log
#define HYPERION_MODE_THERMAL   7   // DRV8231A stall test, logs time to thermal shutdown
#define HYPERION_MODE_DEMO      8   // USB telemetry and motor control for the web page in demo/

#ifndef HYPERION_MODE
#define HYPERION_MODE HYPERION_MODE_BLINK
#endif

// --- Receiver --------------------------------------------------------------------
#define RC_PROTOCOL_SBUS        0   // PIO, 100000 baud 8E2, pad input inverted
#define RC_PROTOCOL_CRSF        1   // UART0, 420000 baud 8N1
#define RC_PROTOCOL_PWM         2   // servo pulses: CH1 on RC_RX pad, CH2 on RC_TX pad
#define RC_PROTOCOL_IBUS        3   // UART0, 115200 baud 8N1 (FlySky servo output)

#ifndef RC_PROTOCOL
#define RC_PROTOCOL RC_PROTOCOL_SBUS
#endif

// No valid frame for this long -> link lost -> motors brake. 60 ms is 3 frames at
// 50 Hz (CRSF/PWM) and 4 at the slowest SBUS rate (14 ms). With ELRS at 50 Hz
// packet rate and telemetry on, raise it to about 100 ms to avoid false trips.
#ifndef RC_TIMEOUT_MS
#define RC_TIMEOUT_MS           60
#endif

// SBUS receivers mark a repeated frame "frame lost" and raise the failsafe flag only later.
// Such frames keep the robot driving on the held values, but count as failsafe this long after
// the last frame with new data. RC_TIMEOUT_MS would brake in every short fade. 0 = no limit.
#ifndef RC_LOST_HOLD_MS
#define RC_LOST_HOLD_MS         1000
#endif

// PWM input: a wire that breaks during a pulse cuts it short, and 1500 us can read as 1000 us,
// full reverse, until the timeout. A change larger than this (in us) is therefore used only when
// the next pulse changed the same way, so large stick movements arrive one frame (about 20 ms)
// later. Returning to centre is never delayed. 0 = use every pulse at once.
#ifndef RC_PWM_CONFIRM_US
#define RC_PWM_CONFIRM_US       150
#endif

// Channel assignment, 0-based (0 = CH1). Defaults follow the AETR order used by
// EdgeTX/OpenTX, FrSky, FlySky and ELRS on a Mode 2 transmitter: the right stick
// drives (CH1 left/right, CH2 up/down), the left stick's throttle axis (CH3, not
// self-centring) runs the weapon. Spektrum uses TAER (CH1 throttle).
#ifndef RC_CH_STEER
#define RC_CH_STEER             0   // CH1 aileron
#endif
#ifndef RC_CH_THROTTLE
#define RC_CH_THROTTLE          1   // CH2 elevator
#endif
#ifndef RC_CH_WEAPON
#define RC_CH_WEAPON            2   // CH3, sent to PWM1
#endif
// Arming also needs the weapon channel at or below this (weapon stick low).
#ifndef RC_WEAPON_ARM_MAX_US
#define RC_WEAPON_ARM_MAX_US    1100
#endif
// Arm switch channel, -1 = no switch (arm on link + neutral sticks only).
// iBUS defaults to a switch on CH5. The protocol has no failsafe flag and the receiver keeps
// sending after it loses the transmitter, so the failsafe value of this channel (switch off)
// is what stops the robot.
#ifndef RC_CH_ARM
#if RC_PROTOCOL == RC_PROTOCOL_IBUS
#define RC_CH_ARM               4
#else
#define RC_CH_ARM               (-1)
#endif
#endif
#ifndef RC_ARM_THRESHOLD_US
#define RC_ARM_THRESHOLD_US     1700
#endif

// Stick deadband around 1500 us, in us.
#ifndef RC_DEADBAND_US
#define RC_DEADBAND_US          25
#endif

// Sticks must stay neutral this long after link-up / switch-on before arming.
#ifndef ARM_NEUTRAL_HOLD_MS
#define ARM_NEUTRAL_HOLD_MS     500
#endif

// A link lost while armed that returns within this time re-arms at once, without
// the neutral-stick check (match dropouts). Longer outages need neutral sticks.
// 0 = always require neutral.
#ifndef ARM_RESUME_MS
#define ARM_RESUME_MS           1000
#endif

// --- Motors ----------------------------------------------------------------------
#ifndef MOTOR_PWM_HZ
#define MOTOR_PWM_HZ            20000   // DRV8231A accepts 0..200 kHz
#endif

// 1 = drive/brake PWM (slow decay). TI recommends it, and IPROPI senses the
//     current in both phases. 0 = drive/coast PWM (fast decay); IPROPI reads
//     zero during the coast phase.
#ifndef MOTOR_SLOW_DECAY
#define MOTOR_SLOW_DECAY        1
#endif

// Inside the deadband while armed: 1 = brake (both low-sides on), 0 = coast
// (driver sleeps after ~1 ms).
#ifndef MOTOR_NEUTRAL_BRAKE
#define MOTOR_NEUTRAL_BRAKE     0
#endif

// Disarmed and failsafe: 1 = brake both bridges (robot stops fastest), 0 = coast.
#ifndef MOTOR_DISARMED_BRAKE
#define MOTOR_DISARMED_BRAKE    1
#endif

#ifndef MOTOR_A_REVERSED
#define MOTOR_A_REVERSED        0
#endif
#ifndef MOTOR_B_REVERSED
#define MOTOR_B_REVERSED        0
#endif

// Forward = IN1 high = current from the "A" pad to the "B" pad (M1A -> M1B, M2A -> M2B).
// Set *_REVERSED instead of re-soldering a motor that turns the wrong way.

// Which driver is the left side of the robot (0 = motor A / U2, 1 = motor B / U3).
#ifndef MOTOR_LEFT
#define MOTOR_LEFT              0
#endif

// --- Supply ----------------------------------------------------------------------
// USB alone puts 4.95-5.00 V on VBAT (measured on board 1), enough for the DRV8231A. With a
// USB host attached, VBAT below this for DRIVE_SUPPLY_LOST_MS means that the battery is
// missing: disarm, and need neutral sticks after it is back. Without a USB host the supply is
// not checked, because a sagging pack must not stop the robot in a match. A power bank or a
// charger on the USB pads is therefore not detected.
#ifndef DRIVE_USB_MIN_VBAT_MV
#define DRIVE_USB_MIN_VBAT_MV   5500
#endif
#ifndef DRIVE_SUPPLY_LOST_MS
#define DRIVE_SUPPLY_LOST_MS    50
#endif
// Optional cut-offs, off by default (0) because they can stop the robot during a match.
// Low battery: VBAT below DRIVE_LOW_VBAT_MV for DRIVE_LOW_VBAT_MS disarms, weapon included. The
// sticks must be neutral again after VBAT is back above the limit.
#ifndef DRIVE_LOW_VBAT_MV
#define DRIVE_LOW_VBAT_MV       0
#endif
#ifndef DRIVE_LOW_VBAT_MS
#define DRIVE_LOW_VBAT_MS       1000
#endif
// Stall: a drive motor at DRIVE_STALL_MA or more for DRIVE_STALL_MS stops until its command is
// zero. The drivers limit at 1470 mA, so the setting must be lower than that.
#ifndef DRIVE_STALL_MA
#define DRIVE_STALL_MA          0
#endif
#ifndef DRIVE_STALL_MS
#define DRIVE_STALL_MS          1000
#endif
#if DRIVE_STALL_MA > 1400
#error "DRIVE_STALL_MA is too close to the 1470 mA driver limit to ever trigger"
#endif

// --- IMU driving help ------------------------------------------------------------
// Which axis printed on the LSM6DSV32X points up while the robot stands on its wheels:
// 1 = X, 2 = Y, 3 = Z, negative = that axis points down. 3 = board flat, components up;
// -3 = board flat, components down. The direction of the board in the plane does not matter.
#ifndef IMU_UP_AXIS
#define IMU_UP_AXIS             3
#endif
#if IMU_UP_AXIS < -3 || IMU_UP_AXIS > 3 || IMU_UP_AXIS == 0
#error "IMU_UP_AXIS must be 1, 2, 3, -1, -2 or -3"
#endif
// 1 = reverse the throttle while the robot lies upside down, so the sticks work as before.
#ifndef AUTO_INVERT
#define AUTO_INVERT             1
#endif
// Upside down (or upright again) for this long before the throttle changes.
#ifndef AUTO_INVERT_MS
#define AUTO_INVERT_MS          100
#endif
// Gyro steering: the steering stick sets the turn rate and the robot holds its heading while it
// drives straight. 0 = never, 1 = while channel RC_CH_GYRO is on, 2 = always (PWM input has no
// spare channel for a switch).
#ifndef GYRO_STEER
#define GYRO_STEER              1
#endif
#ifndef RC_CH_GYRO
#define RC_CH_GYRO              5       // CH6, on above RC_GYRO_THRESHOLD_US
#endif
#ifndef RC_GYRO_THRESHOLD_US
#define RC_GYRO_THRESHOLD_US    1700
#endif
#if GYRO_STEER < 0 || GYRO_STEER > 2
#error "GYRO_STEER must be 0, 1 or 2"
#endif
#if AUTO_INVERT_MS < 0
#error "AUTO_INVERT_MS must not be negative"
#endif
#if GYRO_STEER == 1 && (RC_CH_GYRO == RC_CH_ARM || RC_CH_GYRO == RC_CH_WEAPON || \
                        RC_CH_GYRO == RC_CH_STEER || RC_CH_GYRO == RC_CH_THROTTLE)
#error "RC_CH_GYRO is already used for something else: choose another channel or GYRO_STEER=0"
#endif
// Turn rate at full steering stick, deg/s. The gyro measures up to 2000.
#ifndef GYRO_MAX_DPS
#define GYRO_MAX_DPS            720
#endif
#if GYRO_MAX_DPS <= 0 || GYRO_MAX_DPS > 2000
#error "GYRO_MAX_DPS must be 1 to 2000"
#endif
// Controller, tuned on the simulated robot only. If a real robot wags its tail, halve GYRO_KH first,
// then GYRO_KP. GYRO_FF is the share of the stick that goes straight to the motors.
#ifndef GYRO_FF
#define GYRO_FF                 0.5f
#endif
#ifndef GYRO_KP
#define GYRO_KP                 1.0f    // permille of motor command per deg/s
#endif
#ifndef GYRO_KH
#define GYRO_KH                 20.0f   // permille of motor command per degree
#endif

// --- PWM output pads -------------------------------------------------------------
// Pulse width sent while disarmed or in failsafe. 0 = no pulses (most ESCs disarm).
#ifndef SERVO_FAILSAFE_US
#define SERVO_FAILSAFE_US       0
#endif

// --- Watchdog --------------------------------------------------------------------
#ifndef WATCHDOG_MS
#define WATCHDOG_MS             250
#endif

// --- Bring-up limits -------------------------------------------------------------
// Motor test mode: highest duty (permille) and how long one key press runs the motor.
#ifndef MOTOR_TEST_MAX_PERMILLE
#define MOTOR_TEST_MAX_PERMILLE 1000
#endif
#ifndef MOTOR_TEST_RUN_MS
#define MOTOR_TEST_RUN_MS       3000
#endif

// Thermal test: hard stop after this long, or after this many thermal shutdowns.
#ifndef THERMAL_TEST_MAX_S
#define THERMAL_TEST_MAX_S      120
#endif
#ifndef THERMAL_TEST_MAX_TSD
#define THERMAL_TEST_MAX_TSD    3
#endif
// Abort if the supply sags below this (bench supply in current limit, flat pack).
#ifndef THERMAL_TEST_MIN_VBAT_MV
#define THERMAL_TEST_MIN_VBAT_MV 5500
#endif

// --- Demo mode -------------------------------------------------------------------
#ifndef DEMO_MAX_PERMILLE
#define DEMO_MAX_PERMILLE       1000
#endif
// Motors stop when the host sends no motor command for this long.
#ifndef DEMO_HOST_TIMEOUT_MS
#define DEMO_HOST_TIMEOUT_MS    400
#endif
#ifndef DEMO_SLEW_PERMILLE_PER_MS
#define DEMO_SLEW_PERMILLE_PER_MS 3     // 0 to 100 % in about 0.33 s
#endif
// USB alone puts 4.95-5.00 V on VBAT (see DRIVE_USB_MIN_VBAT_MV). The motors start only above
// DEMO_VBAT_OK_MV and stop below DEMO_VBAT_MIN_MV, so they never run from USB. A fresh 4x AA pack
// has 6.4 V; a pack below 5.3 V (flat AA, 4x NiMH) is refused.
#ifndef DEMO_VBAT_MIN_MV
#define DEMO_VBAT_MIN_MV        5150
#endif
#ifndef DEMO_VBAT_OK_MV
#define DEMO_VBAT_OK_MV         5300
#endif
// A small motor held near the 1.47 A limit overheats: cut it after DEMO_STALL_MS.
#ifndef DEMO_STALL_MA
#define DEMO_STALL_MA           1100
#endif
#ifndef DEMO_STALL_MS
#define DEMO_STALL_MS           1500
#endif

// IMU SPI clock (LSM6DSV32X max 10 MHz).
#ifndef IMU_SPI_HZ
#define IMU_SPI_HZ              8000000
#endif
