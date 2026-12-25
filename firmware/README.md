# Hyperion firmware

Firmware skeleton and bring-up test modes for the Hyperion v1.2 board (RP2354A, 2× DRV8231A,
LSM6DSV32X). The bring-up procedure is in [BRINGUP.md](BRINGUP.md).

**Status: bring-up in progress.** The `blink`, `adc`, `imu` and `motor` modes have run on board 1
([results](BRINGUP.md#results-board-1-2026-12-21)), with firmware `4fa5f62`. Receiver input, `drive`,
`failsafe`, `thermal` and `demo` have not run on hardware, and neither has any change made since that
commit. What has been checked without a board:

- All 9 modes build without warnings with Pico SDK 2.3.1 and Arm GNU Toolchain 15.2.rel1, for
  SBUS, CRSF, iBUS and PWM receiver input. Each image is about 30 to 40 KB of the 2 MB flash.
- `test/`: host unit tests for the portable code (SBUS, CRSF and iBUS parsers, arming/failsafe state
  machine, tank mixer, attitude filter, auto-invert, gyro steering, IMU range detection). 263 checks
  pass, built with
  `-Wall -Wextra -Werror -Wconversion`. The Makefile also turns on AddressSanitizer and UBSan.
- `sim/`: the unchanged firmware runs on a model of the board (PIO, PWM, UART, GPIO, watchdog,
  ADC, IMU) with simulated SBUS, CRSF, iBUS and PWM receivers. 703 scenario runs follow BRINGUP.md: arming,
  directions, failsafe timing, wire pulled, watchdog, timer wrap, every test mode. The SBUS PIO
  program decodes correctly at 0, ±1.5 and ±3 % baud error. See [sim/README.md](sim/README.md)
  for what the model covers and what it cannot prove.

## Why the Pico SDK (C)

The two realistic choices for the RP2350 are the Raspberry Pi Pico SDK (C) and Rust with
embassy-rp. This firmware uses the Pico SDK:

- It is Raspberry Pi's own SDK and has supported the RP2350 since version 2.0. New silicon
  steppings, errata workarounds and RP2350 features (boot ROM, partition tables, OTP, the
  RISC-V cores) land there first.
- The RP2354A (RP2350A die plus 2 MB of in-package flash) needs only a board header
  ([`boards/hyperion_v1_2.h`](boards/hyperion_v1_2.h)); the rest is the standard RP2350A setup.
- PIO programs are assembled by `pioasm` as part of the build, and the SBUS receiver is based on
  the official `uart_rx` PIO example.
- The supporting tools come from the same place: picotool, Raspberry Pi's OpenOCD, the Debug
  Probe, and the VS Code extension that installs the toolchain.
- arduino-pico is built on the Pico SDK, so the drivers here can move to an Arduino build later.

embassy-rp also supports the RP2350 and its async model suits this kind of firmware, but its
RP2350 support is younger and its API still changes between releases. For a board that has never
been powered, the vendor SDK removes one unknown from bring-up. The portable logic in `src/core`
is plain C with no SDK dependency and would port easily.

## Building

Requirements:

- Arm GNU toolchain (`arm-none-eabi-gcc` with newlib). Either the system package
  (Arch/CachyOS: `sudo pacman -S arm-none-eabi-gcc arm-none-eabi-newlib`) or Arm's tarball
  unpacked anywhere, with `PICO_TOOLCHAIN_PATH` pointing at it.
- CMake 3.13+ and Ninja or Make
- Pico SDK 2.1.0 or later (2.3.1 tested). Only the TinyUSB submodule is needed (USB stdio):

  ```
  git clone --depth 1 -b master https://github.com/raspberrypi/pico-sdk ~/pico-sdk
  git -C ~/pico-sdk submodule update --init --depth 1 lib/tinyusb
  ```

  Alternatively pass `-DPICO_SDK_FETCH_FROM_GIT=ON` to let CMake download it.
- picotool (Arch: AUR `picotool`). If it is not installed, the SDK downloads and builds it inside
  the build directory (needs libusb).

Build all modes:

```
export PICO_SDK_PATH=~/pico-sdk
cmake -S firmware -B firmware/build -G Ninja
cmake --build firmware/build
```

Add `export PICO_TOOLCHAIN_PATH=<toolchain dir>` only when using Arm's tarball instead of the
system compiler.

This produces `firmware/build/hyperion_<mode>.uf2` (and `.elf` for SWD) for each mode.

Host unit tests (no SDK needed) and the firmware simulator (needs `pioasm` from the build above):

```
make -C firmware/test
make -C firmware/sim -j4
```

### Build options

| CMake option | Default | Meaning |
|---|---|---|
| `HYPERION_MODES` | all | Modes to build, e.g. `-DHYPERION_MODES="blink;motor"` |
| `HYPERION_RC_PROTOCOL` | `SBUS` | `SBUS`, `CRSF`, `IBUS` or `PWM` |
| `HYPERION_EXTRA_DEFINES` | empty | Overrides for [`src/config.h`](src/config.h), e.g. `-DHYPERION_EXTRA_DEFINES="RC_CH_ARM=4;MOTOR_TEST_MAX_PERMILLE=300"` |
| `PICO_PLATFORM` | `rp2350` (from the board header) | `rp2350-riscv` to build for the Hazard3 cores |

Main `config.h` settings: `RC_TIMEOUT_MS` (60), channel map (`RC_CH_STEER` = CH1, `RC_CH_THROTTLE`
= CH2, `RC_CH_WEAPON` = CH3, `RC_CH_ARM` = none, CH5 with iBUS, `RC_CH_GYRO` = CH6), `RC_DEADBAND_US` (25),
`ARM_NEUTRAL_HOLD_MS`
(500), `ARM_RESUME_MS` (1000), `RC_WEAPON_ARM_MAX_US` (1100), `MOTOR_PWM_HZ` (20 kHz),
`MOTOR_SLOW_DECAY` (1), `MOTOR_NEUTRAL_BRAKE` (0), `MOTOR_DISARMED_BRAKE` (1), `MOTOR_A_REVERSED` /
`MOTOR_B_REVERSED`, `MOTOR_LEFT` (motor A), `SERVO_FAILSAFE_US` (0 = no pulses), `WATCHDOG_MS`
(250).

## Modes

| Mode | File | What it does |
|---|---|---|
| `drive` | `hyperion_drive.uf2` | Normal firmware: receiver → arming/failsafe → tank mix → motors; RC_CH_WEAPON to PWM1 (SBUS/CRSF/iBUS only; with PWM input PWM1 stays off). Status line once per second, left out when the USB terminal does not keep up. With CRSF: battery voltage and motor current to the transmitter twice per second. |
| `blink` | `hyperion_blink.uf2` | Green LED at 1 Hz, PWM1–4 pads toggle at 1/2/4/8 Hz, heartbeat on USB. |
| `adc` | `hyperion_adc.uf2` | VBAT, IPROPI A/B and MCU temperature, raw and converted. |
| `rc` | `hyperion_rc.uf2` | Receiver decode: frame rate, errors, failsafe flags, CH1–8. Motors off. With CRSF it also sends battery telemetry. |
| `imu` | `hyperion_imu.uf2` | IMU part detection (LSM6DSV32X, or LSM6DSV16X/LSM6DSV), 1 g check, gyro bias, accel/gyro/temperature at 10 Hz, sample rate. |
| `motor` | `hyperion_motor.uf2` | Interactive single-channel test over USB: direction, duty, decay mode, brake, with current and VBAT readout. Each key press runs for 3 s; closing the USB console stops the motor. |
| `failsafe` | `hyperion_failsafe.uf2` | `drive` with every arming transition logged (frame age, time since last good frame); `w` hangs the loop to test the watchdog. |
| `thermal` | `hyperion_thermal.uf2` | 100 % stall on one or both channels; logs CSV and the time to DRV8231A thermal shutdown. Closing the USB console ends the run. |
| `demo` | `hyperion_demo.uf2` | Live demo for the page in [`demo/`](../demo): attitude, battery and current over USB, motor commands and notes from the page. |

All modes print over USB CDC (`/dev/ttyACM0`). UART0 is the receiver port, so there is no UART
console.

## Driving conventions

- **Sides:** motor A (U2, pads M1A/M1B) is the left side, motor B (U3, pads M2A/M2B) the right
  (`MOTOR_LEFT`).
- **Forward:** a positive command sets IN1 high, so current flows from the A pad to the B pad
  (M1A → M1B, M2A → M2B). Wire each motor so that this drives the robot forward. In a normal
  chassis the two motors face opposite ways, so the right motor usually ends up with its leads
  swapped compared to the left one. If a side runs backwards, swap its two wires or set
  `MOTOR_A_REVERSED=1` / `MOTOR_B_REVERSED=1`.
- **Sticks (Mode 2, AETR):** right stick drives. Up = forward, right = turn right (left side
  faster). Left stick up/down (CH3, the throttle stick, which stays where you leave it) runs the
  weapon on PWM1; it must be at the bottom (≤ 1100 µs) before the robot arms. AETR is the
  default channel order on EdgeTX/OpenTX, FrSky, FlySky and ELRS. Spektrum uses TAER: either
  remap on the transmitter or change `RC_CH_*`. If forward or right comes out reversed, reverse
  that channel on the transmitter.

## IMU driving help

**Status: tested on a simulated robot only. No robot has driven with it.** Do steps 11.17 to 11.19 of
[BRINGUP.md](BRINGUP.md) with the wheels off the ground, then 11.20 to 11.23 on the ground without a
weapon. Both functions run in the `drive` and `failsafe` modes and need the IMU. Without it, or while
its attitude is not trusted, the robot steers without the gyro and keeps the throttle direction it had.

**Auto-invert** (`AUTO_INVERT`, on by default). When the robot has been upside down for 0.1 s
(`AUTO_INVERT_MS`), the throttle is reversed, so forward stays forward. Left and right need no
change. On its side the robot keeps the direction it had.

**Gyro steering** (`GYRO_STEER`, on while CH6 is above 1700 µs, `RC_CH_GYRO`). The steering stick sets
a turn rate, 720 deg/s at full stick (`GYRO_MAX_DPS`). With the steering stick centred and the robot
driving, it holds its heading. PWM input has no spare channel; build with `GYRO_STEER=2` to have it
always on.

- With both sticks centred the motors stay off, whatever the gyro reads.
- After power-up the robot first steers without the gyro. The firmware compares the steering with the
  measured turn. After about 0.25 s of clear steering in the right direction the gyro takes over. If
  the robot turns the other way (motors swapped), it stays off and the console says
  `gyro steering WRONG WAY`. The check goes on while driving: if the robot spins against the
  correction for 0.1 to 0.3 s, plain steering comes back until the next clear turn.
- The heading correction is limited to 25 degrees. After a larger knock the robot turns back by 25
  degrees and keeps the rest.
- If the IMU delivers nothing, or only zeros, for more than 10 ms, plain steering comes back at once.
- A robot thrown over faster than 2000 deg/s, the range of the gyro, loses its attitude for a moment.
  Gravity corrects it about a second after it is measurable again. Until then the gyro does not steer,
  and the throttle direction can be wrong.

**Mounting** (`IMU_UP_AXIS`). The default 3 is right for a board lying flat with the components up,
turned in any direction. Use -3 for components down, and 1, 2, -1 or -2 for a board standing on edge.
**A wrong value also affects auto-invert, which is on by default:** with the default and the components
down, the robot believes it is upside down and drives backwards. The status line must say `upright` while
the robot stands on its wheels.

| Simulated robot | Without gyro | With gyro |
|---|---|---|
| Right motor 15 % weaker, 2 s straight at 58 % | 124 degrees off course | 2.5 degrees |
| The same hit while driving straight, 1 s later | 60 degrees off course | 19 degrees |

The controller stayed stable on simulated robots with 0.5 to 2 times the turning speed and 0.5 to 2.5
times the motor lag it was tuned on. Real robots add backlash, wheel slip and weapon vibration. If a
robot wags its tail, halve `GYRO_KH`, then `GYRO_KP`.

## Safety behaviour

- `motor_init()` is the first call in `main()` and drives all four H-bridge inputs low. The
  DRV8231A inputs also have 100 kΩ pull-downs, so a reset, an empty flash or BOOTSEL mode leaves
  both bridges coasting. The bring-up test modes keep the bridges coasting when idle; only the
  `drive` and `failsafe` modes brake while disarmed.
- Motors run only in the ARMED state. Arming needs a valid link, both drive sticks inside the
  deadband and the weapon channel at or below 1100 µs (`RC_WEAPON_ARM_MAX_US`) for 500 ms, and
  the arm switch on if `RC_CH_ARM` is set. A lost link, a receiver failsafe flag or the arm
  switch going off disarms at once.
- Match dropouts: if the link drops while armed and comes back within `ARM_RESUME_MS` (1 s) of the
  last good frame, the
  robot re-arms at once and follows the sticks again; it only brakes for the dropout itself.
  The weapon output stays off until the weapon stick has been low (≤ 1100 µs) for about 0.1 s
  and a new frame confirms it. While the stick is in that low range PWM1 sends at most 1000 µs,
  because some ESCs start below 1100 µs. A reversible ESC (stop at 1500 µs) is not supported safely:
  with `RC_WEAPON_ARM_MAX_US` at 1300 or more the stick value is passed on unchanged, and full reverse
  also counts as "low".
  After a longer outage (transmitter switched off and on), after power-up, or after the arm switch
  was off, the sticks must be neutral for 500 ms first, and a new frame must still show them
  neutral, so the robot cannot jump.
- **The receiver must stop its output or set its failsafe flag when the link is lost.** A receiver
  that sends preset or last values without a flag looks like a working link: the robot stays armed,
  or arms on neutral presets, and drive and weapon follow the sticks at once when the transmitter
  comes back. The firmware cannot detect this. Set the receiver to "No pulses", or use an arm switch
  (`RC_CH_ARM`) with the preset of that channel at "off". Do not use any other receiver with a weapon.
- Link loss: no valid frame for `RC_TIMEOUT_MS` (60 ms), the SBUS failsafe bit, CRSF link
  quality 0, an iBUS frame with a used channel outside 800 to 2200 µs, or (PWM input) CH1 or CH2
  without a valid pulse for 60 ms. With ELRS at a 50 Hz
  packet rate raise the timeout to about 100 ms; at 150 Hz and above 60 ms has plenty of margin.
- SBUS frames marked "frame lost" repeat old values. The robot keeps driving on them for at
  most `RC_LOST_HOLD_MS` (1 s) after the last frame with new data.
- PWM input: a wire that breaks during a pulse can cut it short, which reads as a wrong command. A
  change of more than `RC_PWM_CONFIRM_US` (150 µs) is therefore used only when the next pulse
  confirms it: large stick movements arrive one frame (about 20 ms) later, centring is not delayed.
- Battery missing: with a USB host attached and VBAT below 5.5 V (`DRIVE_USB_MIN_VBAT_MV`) for
  50 ms, the robot disarms and needs neutral sticks after the battery is back. USB alone feeds
  almost 5 V to VBAT, enough for the motor drivers. Without a USB host this check is off, and a
  power bank, a charger or a sleeping laptop is not detected.
- Optional cut-offs in `drive` and `failsafe`, both off by default because they can stop the robot
  during a match. Build with, for example,
  `-DHYPERION_EXTRA_DEFINES="DRIVE_LOW_VBAT_MV=6400;DRIVE_STALL_MA=1200"`:
  - `DRIVE_LOW_VBAT_MV`: every VBAT reading below this for `DRIVE_LOW_VBAT_MS` (1 s) disarms drive
    and weapon. A pack recovers without load, so centred sticks can arm the robot again.
  - `DRIVE_STALL_MA` (at most 1400): a drive motor at or above this current for `DRIVE_STALL_MS`
    (1 s) stops until its command is zero. The other motor and the weapon keep running. Pushing
    another robot can look like a stall.
- `demo` needs a battery: the motors start only with VBAT above 5.3 V (`DEMO_VBAT_OK_MV`) and stop
  below 5.15 V (`DEMO_VBAT_MIN_MV`).
- **iBUS needs the transmitter's failsafe settings.** The protocol has no failsafe flag, and a
  FlySky receiver keeps sending after it loses the transmitter. iBUS builds therefore use an arm
  switch on CH5 by default. Its failsafe value must be "off" (-100 %): that stops drive and weapon
  with the first frame that carries it, and needs neutral sticks before the robot arms again. Without
  failsafe values the receiver repeats the last stick positions, which the firmware cannot detect.
  Check it with BRINGUP.md step 9.4.4 before connecting motors or a weapon. `RC_CH_ARM=-1` removes
  this protection; use it only with a receiver set to "No output".
- Disarmed and failsafe action: both bridges brake (both low-side FETs on), which stops the robot
  fastest, and the PWM pads stop sending pulses so the weapon ESC turns off
  (`MOTOR_DISARMED_BRAKE = 1`, `SERVO_FAILSAFE_US = 0`). Between reset and the first pass of the
  control loop the bridges coast, because the DRV8231A inputs are pulled low.
- Most of the stop time after the transmitter is switched off is the receiver's own failsafe
  delay, not the firmware's. Set the receiver failsafe to "No pulses" where it offers that, so it
  stops sending frames as soon as it loses the link.
- Hardware watchdog, 250 ms. In the modes that can drive (`drive`, `failsafe`, `motor`, `thermal`,
  `demo`) it also runs while a debugger halts the CPU, because the PWM keeps its last output: a
  halt or breakpoint resets the board after 250 ms.
- The `motor` and `thermal` modes stop when the USB terminal goes away, and drop keys that were still
  waiting when it comes back.
- Open the port only with a terminal in raw mode (`picocom`). With `cat /dev/ttyACM0` Linux can echo
  the printed text back to the board as key presses, which starts motors in `motor` mode.
- The `drive` status line and the `demo` telemetry are sent only when they fit into the USB send
  buffer (512 bytes), so a stalled terminal does not hold up the control loop. Other USB output
  gives up after 5 ms.

## Layout

```
boards/hyperion_v1_2.h   Pico SDK board header (RP2354A, 12 MHz crystal, 2 MB flash, LED on GPIO25)
src/pins.h               Pin map from the schematic netlist, with net names and U1 pad numbers
src/config.h             Build-time configuration and mode/protocol constants
src/main.c               Init (bridges off first), watchdog, mode dispatch
src/drive.c              Normal control loop, shared by the failsafe test mode
src/demo.c               Live demo mode and its USB line protocol
src/console.h            Check for room in the USB send buffer
src/bringup.c            blink / adc / rc / imu / motor / thermal test modes
src/motor.c              DRV8231A PWM driver with arming gate, slow/fast decay
src/servo_out.c          50 Hz pulses on PWM1–4
src/sense.c              VBAT, IPROPI current, MCU temperature
src/imu.c                LSM6DSV32X / LSM6DSV16X SPI driver
src/attitude.c           IMU start-up and retries, feeds the attitude filter
src/rc_input.c           Receiver backend selection and latest-frame store
src/sbus_rx.pio          PIO UART receiver (8 data + parity bits), input inverted in the pad
src/sbus_pio.c           SBUS backend: PIO RX FIFO drained in the PIO interrupt
src/crsf_uart.c          CRSF backend on UART0 at 420 kbaud, battery telemetry on TX
src/ibus_uart.c          iBUS backend on UART0 at 115200 baud
src/rc_pwm.c             Servo-pulse backend (CH1 RC_RX, CH2 RC_TX) with GPIO edge interrupts
src/led.h                Status LED patterns
src/core/                Portable, host-tested: SBUS/CRSF/iBUS parsers, arming, mixer, 11-bit unpacking,
                         attitude filter, auto-invert and gyro steering, IMU range detection
test/                    Host unit tests for src/core
sim/                     Board model and scenarios that run the whole firmware on the host
```

## Hardware notes for firmware

- Motor A uses PWM slices 1 (IN1, GPIO2) and 3 (IN2, GPIO7); motor B uses slice 4 (GPIO8/9).
  All three slices share one frequency and start in phase.
- Slow decay (drive/brake) is the default. TI recommends it, and the DRV8231A IPROPI output senses
  the low-side current in both the drive and the brake phase, so the current reading stays
  continuous. In fast decay (drive/coast) IPROPI reads zero during the coast phase.
- SBUS: the RC_RX pad's input inverter (`gpio_set_inover`) undoes the SBUS inversion, then PIO
  decodes plain UART. `gpio_set_function` clears that override, so the inversion is applied after
  the pin is handed to PIO. The pad has a pull-down so a missing receiver reads as an idle line.
- RP2350 GPIOs are 5 V tolerant when IOVDD is present; the ADC pins (VBAT, IPROPI) are not, but
  they only see divided or IPROPI-limited voltages.
- The LSM6DSV32X, LSM6DSV16X and LSM6DSV share footprint and WHO_AM_I (0x70). `imu_init()` tells
  them apart by the reset value of CTRL8 (0x04 or 0x00) and picks the range and scale: ±32 g on the
  LSM6DSV32X, ±16 g on the others. Any other value makes the init fail. CTRL8 bit 2 must keep its
  reset value.
- The red LED is a hard-wired power LED; only the green LED is under firmware control.

## Not done yet

- PPM input
- Firmware current limiting using IPROPI (there is only the optional stall cut-off)
- VBAT and IPROPI calibration stored in flash

## License

GPL-3.0-or-later, see [LICENSE](LICENSE). Every source file carries an
`SPDX-License-Identifier` line. `pico_sdk_import.cmake` follows the Pico SDK file it mirrors and is
BSD-3-Clause. The Pico SDK (BSD-3-Clause) and TinyUSB (MIT) that the firmware links against keep
their own licences; both can be combined with GPL code.
