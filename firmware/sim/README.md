# Firmware simulator

Runs the firmware from `../src`, unchanged, on a model of the Hyperion v1.2 board. It checks
the parts that the host unit tests in `../test` cannot reach (interrupts, timing, pin setup, the test
modes) without a board.

```
make -C firmware/sim -j4                    # all variants, 4 at a time
make -C firmware/sim PIOASM=/path/to/pioasm # if the firmware was never built here
build/failsafe_sbus -v dropout              # one scenario, with the firmware console
```

`pioasm` comes from the normal firmware build (`firmware/build/pioasm/pioasm`). The simulator
executes the assembled `sbus_rx.pio`, so a change to the PIO program is tested as well.

## How it works

`include/` replaces the Pico SDK headers. Behind them `simhw.c` models the RP2354A peripherals in
virtual time, counted in 150 MHz system-clock ticks:

| Part | Model |
|---|---|
| Time | `time_us_32/64`, `sleep_ms`; a busy-wait iteration takes 1 µs. The firmware runs as a coroutine. |
| GPIO pads | Function select, output enable, pulls, input inversion, edge interrupts. `gpio_set_function` clears the inversion, as the SDK does. |
| PWM | Slices with wrap, divider and double-buffered compare values (taken at the next wrap). |
| PIO | One instruction per PIO cycle with delays, fractional clock divider, wrap, RX FIFO (joined) and its interrupt. Opcodes: JMP, WAIT, IN, PUSH, SET. |
| UART0 | PL011 receive FIFO, interrupt at 4 bytes or after 32 idle bit times, baud and pin-mux check. Transmit FIFO with the time each byte takes on the wire. |
| USB console | Send buffer that the host empties at 64 bytes per 1 ms, or not at all; a write without room waits up to 5 ms, as in the SDK. |
| Watchdog | Resets when not fed in time; all pads return to inputs. |
| ADC | VBAT divider, IPROPI (1500 µA/A into 1.5 kΩ), temperature sensor. |
| IMU | LSM6DSV32X, or a ±16 g LSM6DSV16X/LSM6DSV: registers used by the driver: WHO_AM_I, software reset, IF_INC, ODR, full scales, data-ready on INT1, output data in the configured scale. |
| DRV8231A | From the two input pads: share of each PWM period spent driving forward, reverse, braking and coasting. A floating input reads low (100 kΩ pull-down). |

For the IMU driving help `scenarios.c` also has a simple robot: two wheels with motor lag, a body that
turns with their difference, can be rolled over, pushed and turned by a hit, and gives the IMU model the
rates and accelerations that belong to it. Its turning speed and motor lag are assumed
(`BOT_YAW_DPS`, `BOT_TAU_S`), not measured on a robot. Wheel slip and backlash are not modelled.

Receiver models in `scenarios.c` produce the signals: SBUS as a waveform on the RC_RX pad
(100000 baud, 8E2, inverted), CRSF as bytes at 420000 baud with link statistics, iBUS as
bytes at 115200 baud, PWM as servo pulses on both pads. Each can lose the link in three ways: output
stops, output continues with a failsafe indication (for iBUS: the arm channel goes to its failsafe
value), output holds the last values with no indication.

Each scenario runs in its own process. `make` builds one binary per mode and protocol:

| Binary | Firmware | Scenarios |
|---|---|---|
| `failsafe_sbus`, `failsafe_crsf`, `failsafe_ibus`, `failsafe_pwm` | `failsafe` mode | BRINGUP.md step 11: power-up without transmitter, arming, stick held, directions and mixing, weapon output, transmitter off, failsafe flag, wire pulled (0.5 s and 2 s), watchdog, timer wrap, protocol-specific cases |
| `drive_sbus`, `drive_ibus` | `drive` mode | the same without the watchdog key |
| `cutoff_sbus` | `drive` with `DRIVE_LOW_VBAT_MV=6400` and `DRIVE_STALL_MA=1200` | plus the optional low-battery and stall cut-offs |
| `armswitch_sbus` | `failsafe` with `RC_CH_ARM=4` | plus the arm switch |
| `gyro_pwm` | `drive` with `GYRO_STEER=2` over PWM | the same with gyro steering always on |
| `mount_down`, `mount_edge` | `drive` with `IMU_UP_AXIS` -3 and 1 | the same with the board mounted upside down and on edge |
| `reversible_esc` | `failsafe` with `RC_WEAPON_ARM_MAX_US=1550` | the same as `failsafe_sbus` with the weapon stop at centre |
| `armswitch_crsf` | the same over CRSF | plus a switch-off during a stalled USB print |
| `rc_*`, `blink`, `adc`, `imu`, `motor`, `thermal` | test modes | steps 6 to 10 and 12: console output and pad behaviour |
| `thermal_short` | `thermal` with a 3 s limit | the time limit; without the long stall scenario |
| `demo` | `demo` mode | telemetry, attitude, motor commands and notes, stall, low battery, USB power without a battery, closed USB port, missing IMU, stalled USB terminal |

Measured on the model with the default configuration: the bridges brake 61.0 to 61.8 ms after the
last frame when the receiver stops sending (`RC_TIMEOUT_MS` + 2 ms is the limit), within one frame
period when it raises its failsafe flag, and the watchdog resets a hung loop after 250 ms. A new
stick position reaches the bridge inputs within 0.06 ms of the end of its frame with SBUS and PWM
input and within 0.13 ms with CRSF, where the UART FIFO timeout adds the delay (`s_stick_latency`
for steering, `s_throttle_latency` for throttle). Up to 0.05 ms of that is the wait for the next
PWM period, where a new duty takes effect. With PWM input a change of more than
`RC_PWM_CONFIRM_US` that does not end at centre waits for the next pulse, about 20 ms.
Execution time is not modelled, so expect somewhat more on a board.

## What it does not prove

- The models come from the datasheets and the SDK sources, not from a board. A wrong assumption
  there passes here and fails on hardware. BRINGUP.md stays the real test.
- Not modelled: analog behaviour (ringing, brown-out, motor current, current chopping), USB
  beyond the cable, the open terminal and the console send buffer, flash, clock start-up, the
  second core, interrupt latency and execution time (handlers take no time, so a missing interrupt
  lock is not found). After a watchdog reset the model stops; it does not boot the firmware again.
  A PWM compare write takes 0.2 µs, an assumed value.
- `s_receiver_hold_without_flag` documents a case the firmware cannot detect: a receiver that
  keeps sending the last stick positions with no failsafe flag. Set the receiver to "No pulses", and
  with iBUS set the failsafe value of the arm channel to off.

## Checking the simulator itself

The original simulator author reported running the scenarios against 34 deliberately broken
copies of the firmware (missing input
inversion, wrong PIO timing, swapped directions, missing timeout, ignored failsafe flag, wrong
IMU scales, and so on). 33 were caught. The one left, a pull-up instead of the pull-down on the
SBUS pad, changes nothing the firmware can see: with no receiver the PIO program waits forever
either way.

Those mutation runs are historical evidence; their scripts and result logs are not included.
The 2026-12-24 review of pull request 2 ran 39 broken copies: 27 were caught, 1 changed nothing, and
11 pointed to missing scenarios. Most of those scenarios were added.
The 2026-11-13 review reran the 77 scenarios and the receiver-age regressions, not all 34 mutants.
