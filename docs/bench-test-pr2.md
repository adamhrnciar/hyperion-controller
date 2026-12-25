<!-- cspell:language sk,en -->
# Bench test sheet: safety fixes (PR #2)

For one person at a table. The weapon motor and its ESC are **not connected at any time**. Fill in
one copy per board. The sheet covers what the simulator cannot prove; the background for each check
is in [../firmware/BRINGUP.md](../firmware/BRINGUP.md) (step numbers in brackets).

**Which code to flash:** the exact commit that will be merged. That is the head of the branch
`feat/live-demo-and-loop-latency`, which holds PR #2, the fixes of the second review, iBUS input, the
IMU part detection and the demo mode. If the code changes after the test, repeat parts C, F and G.

| | |
|---|---|
| Board ID (`picotool info -a`) | |
| Date, tester | |
| Firmware commit (`git rev-parse --short HEAD`) | |
| Receiver model and protocol (SBUS / CRSF / iBUS / PWM) | |
| Receiver failsafe setting | |
| Transmitter model | |

## Stop conditions

Switch the supply off at once, write down what happened and do not continue if:

1. A motor turns, or a direction LED lights, when the step does not ask for it. A short twitch counts.
2. PWM1 has pulses (voltage above 0.02 V, or the servo moves) in a step that says "no pulses".
3. The supply goes into current limit, or the current is above the value in the step.
4. A part is too hot to touch, smells or smokes.
5. The board resets when the step does not ask for it.
6. You cannot explain a reading. Repeat it once; if it is still strange, stop.

One stop from points 1 or 2 means: **do not merge**. Keep the console log.

## Tools

| Tool | Used for | Needed? |
|---|---|---|
| Bench supply 0 to 13 V with adjustable current limit | everything | yes |
| Multimeter (DC volts) | motor outputs, PWM1 | yes |
| 2 LEDs per motor output (red and green) and one 1 kΩ resistor each | show direction and twitches | yes |
| Small hobby servo (SG90 type) | shows weapon pulses | yes |
| Phone with slow motion video (240 fps) | twitches, stop time | yes |
| Laptop on battery power, USB cable to the board | console | yes |
| Receiver and bound transmitter | everything | yes |
| Two small gearmotors, wheels free in the air | part D | yes |
| 10 kΩ resistor | tell brake from coast | yes |
| Debug probe (a Raspberry Pi Pico with debugprobe firmware works) | step C17 | only for C17 |
| Oscilloscope, or a USB logic analyser with two 10 kΩ / 10 kΩ dividers | part E | only for part E |

Safety glasses on. Battery packs stay in their bag: this sheet uses only the bench supply.

## Wiring

| From | To | Note |
|---|---|---|
| Supply + / - | TP1 BAT+ / TP2 BAT- | through a plug or switch that you can pull with one hand |
| Receiver 5 V / GND | TP17 RC_5V / TP18 RC_GND | |
| SBUS, CRSF or iBUS signal | TP20 RC_RX | through a plug you can pull |
| CRSF receiver RX | TP19 RC_TX | CRSF only |
| PWM receiver CH1 / CH2 | TP20 RC_RX / TP19 RC_TX | PWM only |
| Direction LEDs, motor A | between M1A (TP13) and M1B (TP14) | 1 kΩ in series with a red and a green LED in opposite directions: green = forward (M1A positive) |
| Direction LEDs, motor B | between M2A (TP15) and M2B (TP16) | the same, green = M2A positive |
| Servo signal / 5 V / GND | TP21 PWM1 / TP25 PWM_5V / TP26 PWM_GND | instead of the weapon ESC, nothing on the servo arm |
| USB | TP3 to TP6 | |

Check before the first power-on:

- [ ] Weapon ESC and weapon motor are off the table.
- [ ] No other wire on TP21 to TP24 than the servo.
- [ ] Multimeter: no short between BAT+ and BAT-.
- [ ] Transmitter and receiver are bound; no other transmitter uses this receiver.

**Supply setting:** 7.4 V. Current limit 0.5 A for parts B and C, 1.0 A for part D. Expected idle
current is 10 to 40 mA for the board plus the receiver (about 100 mA) and the servo.

## Reading PWM1 with a multimeter

DC volts between TP21 and TP26. The meter shows the average of the 20 ms pulses:

| Pulse | none | 1000 µs | 1500 µs | 2000 µs |
|---|---|---|---|---|
| Voltage | 0.00 V | 0.16 to 0.17 V | 0.25 V | 0.33 V |

## Terminal

Use only `picocom /dev/ttyACM0`. Never `cat /dev/ttyACM0`: Linux can send the printed text back to the
board as key presses. In `hyperion_motor` that starts motors, in `hyperion_failsafe` a `w` resets the
board. Close picocom with Ctrl-A, Ctrl-X.

## Part A. Before power

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| A1 | Steps 1 to 5, 7.1 and 9 of BRINGUP.md for this board | passed earlier, date noted | | |
| A2 | `make -C firmware/test` | 0 failures | | |
| A3 | `make -C firmware/sim` | `ALL PASSED` | | |
| A4 | Build with your receiver protocol: `cmake -S firmware -B firmware/build -G Ninja -DHYPERION_RC_PROTOCOL=SBUS` (or `CRSF`, `IBUS`, `PWM`), then `cmake --build firmware/build` | no errors | | |
| A5 | Set the receiver failsafe to "No pulses" if it has that choice | noted in the table on top | | |
| A6 | iBUS only: set the failsafe value of CH5 to "off" (-100 %) and do steps 9.4.1 to 9.4.4 of BRINGUP.md | passed. With iBUS the arm switch on CH5 must be on for every step that arms | | |

## Receiver check (`hyperion_rc`)

This firmware never drives the motors. It decides if your receiver may be used at all.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| R1 | Transmitter on, move all sticks | line starts with `OK`, CH1 to CH3 follow (PWM: CH1 and CH2), centre 1490 to 1510 | | |
| R2 | Hold throttle at 30 % and the weapon stick at half, switch the transmitter off, watch for 10 s. 3 times | the line changes to `LOST` within about 2 s and stays there | delay: s | |
| R3 | Transmitter off, power-cycle the board and the receiver, wait 10 s | `LOST` the whole time | | |

**If the line stays or becomes `OK` with the transmitter off, stop.** The receiver sends stored values
without a failsafe flag. The firmware cannot see that the link is gone: drive and weapon can start at
once when the transmitter comes back. Change the receiver setting, or use another receiver.
iBUS is the exception: the receiver may keep sending, but then CH5 must go to its "off" value (step A6).

## Part B. Motor test firmware (`hyperion_motor`)

Direction LEDs connected, no motors, no receiver needed.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| B1 | Supply on, do not press a key for 10 s | LEDs dark, current 10 to 40 mA | mA | |
| B2 | `a`, then `+` until 50 %, then `f` | green LED A for 3 s, about 3.7 V from M1A to M1B, LEDs B dark | V | |
| B3 | `r` | red LED A for 3 s, about -3.7 V | V | |
| B4 | `b`, `f`, then `r` | the same on B, LEDs A dark | V | |
| B5 | `f`, then pull the USB cable during the 3 s. Supply stays on. 5 times (8.10) | LED goes out at once and stays out after USB is back | of 5 | |
| B6 | `f`, then close picocom. 5 times (8.10) | the same, also after you open it again | of 5 | |

## Part C. Drive firmware, LEDs instead of motors (`hyperion_failsafe`)

Receiver, servo and LEDs connected. Keep the console open through a USB reset with
`while true; do picocom -q /dev/ttyACM0; sleep 0.2; done`. "30 %" means about 30 % throttle stick.
Green board LED: fast blinking = no link, one short flash per second = waiting for centred sticks,
steady = armed.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| C1 | Supply on, transmitter off, wait 60 s (11.1) | board LED blinks fast, direction LEDs dark, PWM1 0.00 V | V | |
| C2 | Transmitter on, sticks centred, weapon stick down (11.2) | armed after about 0.5 s, direction LEDs dark, PWM1 0.16 to 0.17 V | V | |
| C3 | Stick up, down, right, left | forward: green A and B. Back: red A and B. Right: green A, red B. Left: red A, green B | | |
| C4 | Weapon stick to half, to the top, down again | 0.25 V, 0.33 V, 0.16 to 0.17 V, servo follows | V | |
| C5 | Power-cycle with throttle held at 30 %. 5 times (11.3) | direction LEDs stay dark until the stick was centred for 0.5 s | of 5 | |
| C6 | Power-cycle with the weapon stick at half. 5 times (11.3) | not armed, no pulses. Arms only 0.5 s after the stick is down | of 5 | |
| C7 | 30 %, weapon stick at half, transmitter off. 5 times (11.4) | LEDs out, no pulses. Log line `ARMED -> NO_LINK`: "since last good frame" at most 62 ms, or the reason is "receiver failsafe flag". An SBUS receiver that first repeats old values may take up to 1 s (`RC_LOST_HOLD_MS`) | worst: ms | |
| C8 | After C7 wait 3 s, transmitter on again with both sticks still up (11.5) | `WAIT_NEUTRAL`, LEDs dark, no pulses until all sticks are down or centred | | |
| C9 | 30 %, pull the receiver signal plug. 10 times (11.6) | LEDs out, no pulses, at most 62 ms in the log, no flash of the opposite LED on a 240 fps video | worst: ms | |
| C10 | 30 %, pull the receiver 5 V. 5 times (11.7) | as C9 | worst: ms | |
| C11 | 30 % and weapon stick at half: pull the signal plug and put it back within about 0.5 s. 10 times (11.13) | log `NO_LINK -> ARMED`, direction LEDs on again, **PWM1 stays at 0.00 V** with the stick still at half. Then stick down for at least 0.2 s and up again: pulses come back | of 10 | |
| C12 | The same, plug out for 2 s. 5 times (11.13) | `WAIT_NEUTRAL`, everything off until sticks are centred and down | of 5 | |
| C13 | 30 % and weapon stick at half, press `w` (11.8). 3 times | LEDs and pulses off within a blink, PWM1 0.00 V and the servo does not jump during the reset, console returns with `reset by WATCHDOG`, stays off until sticks are centred and down | of 3 | |
| C14 | 30 % and weapon stick at half, touch TP7 RUN to GND | everything off, stays off until sticks are centred and down | | |
| C15 | USB **unplugged**. 30 % and weapon stick at half. Turn the supply slowly from 7.4 V to 0 V and back up. 5 times (3.6, 11.10) | outputs go off once on the way down, nothing comes on during the way up, needs centred sticks | off at: V | |
| C16 | USB plugged in. 30 %, pull the BAT+ lead (do not only switch the supply off), wait 2 s, put it back with the stick held (11.14) | log "battery missing", LEDs out, still off after the battery is back until sticks are centred | | |
| C17 | Debug probe on SWD, 30 % and weapon stick at half, halt the CPU (11.16). Skip and write "not tested" without a probe | board resets, LEDs out, no pulses within a blink | | |

### Only with a PWM receiver

PWM1 has no pulses at all in this build, also when armed.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| C18 | Sticks centred, armed. Pull the CH2 plug, put it back. 20 times. Then CH1, 20 times (11.15). Film with 240 fps | no direction LED flash. A very short dim flash is a cut below 150 µs: note it | flashes: | |
| C19 | Full throttle, wiggle the CH2 plug for 30 s. Film with 240 fps | green goes dark or stays on, the red LED never flashes | flashes: | |

### Only with an arm switch

Build with `-DHYPERION_EXTRA_DEFINES="RC_CH_ARM=4"` (CH5); iBUS builds have it by default. Recommended
for every robot with a weapon.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| C20 | Switch off, sticks centred, power on | `SWITCH_OFF`, no pulses, LEDs dark | | |
| C21 | Armed at 30 % and weapon stick at half, switch off, then on again with the sticks held. 10 times (11.11) | LEDs dark and PWM1 0.00 V at once, both stay off until sticks are centred and down | of 10 | |

## Part D. Drive motors connected (`hyperion_failsafe`)

Supply off. Replace the LEDs by the two drive motors, robot on a block, wheels free. Limit 1.0 A.
The servo stays on PWM1.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| D1 | Supply on with the transmitter off. 10 times. Film with 240 fps (11.1, 11.10) | wheels do not move | of 10 | |
| D2 | Arm, 30 % forward, then back (11.12) | both sides drive the right way, current below 0.5 A | mA | |
| D3 | 30 %, transmitter off. Film transmitter and wheel together. 3 times (11.4) | wheels stop. Frames from switch to stop divided by 240 = seconds | worst: s | |
| D4 | Repeat C9, C11 and C13 with motors | same result, no movement in the wrong direction | | |
| D5 | Braking: disarmed with the board on, turn a wheel by hand, then with the board off | harder to turn when the board is on | | |

## Part E. Needs an oscilloscope or a logic analyser

A multimeter, LED or video cannot show these: the pulses are 50 µs long. A cheap USB logic analyser
is enough if each motor output goes through a 10 kΩ / 10 kΩ divider (7.4 V becomes 3.7 V). Sample
rate 1 MS/s or more.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| E1 | M1A and M1B, `hyperion_failsafe`, no motor. 10 kΩ from BAT+ to M1A and to M1B. Trigger on the moment of arming (brake changes to coast), sticks centred. 20 times | both lines rise together. No single 50 µs period with one line high and the other low | worst difference: µs | |
| E2 | M1A, M1B, M2A, M2B while the supply switches on. 10 times (11.10) | no pulse on any output | | |
| E3 | PWM1 while arming, disarming and pressing `w` (11.9) | only whole pulses of 1000 to 2000 µs before the reset; the reset may cut the last pulse; no pulse after it | | |

Without such a tool write "not tested" here. E1 is the only check of the motor A change on real
hardware; the effect of the old fault was one 50 µs pulse, too short to move a wheel.

## Part F. The firmware that goes into the robot (`hyperion_drive`)

The mode under test so far was `hyperion_failsafe`. It shares its code with `hyperion_drive`, but the
robot runs the second one.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| F1 | Flash `hyperion_drive.uf2`, repeat C1, C2, C6 | the same | | |
| F2 | Repeat C7, C9 and C11, USB unplugged, 5 times each | the same, seen on the LEDs, servo and multimeter | of 15 | |

## Part G. IMU and demo mode

Direction LEDs connected again instead of the motors. For G2 to G4 open the page from `demo/`.

| # | Do | Expected | Measured | OK |
|---|---|---|---|---|
| G1 | Flash `hyperion_imu.uf2`, board flat and still (10.1) | `CTRL8 after reset` is noted, the part name fits it (0x04 = LSM6DSV32X, 0x00 = LSM6DSV16X or LSM6DSV), the 1 g check passes | CTRL8: | |
| G2 | Flash `hyperion_demo.uf2`, USB only, supply unplugged. Move the motor slider | direction LEDs stay dark, the page shows the low battery warning | V | |
| G3 | Supply 6.4 V, slider to 30 % | direction LED on, the board on the page follows the real one | | |
| G4 | Slider at 30 %, pull the BAT+ lead, USB stays. 5 times | LED goes out within about 0.3 s and stays out | of 5 | |

## Before the merge

All of these must be ticked:

- [ ] No stop condition 1 or 2 in the whole test.
- [ ] Part A complete.
- [ ] R1 to R3 passed with the receiver that goes into the robot.
- [ ] B1 to B6 passed.
- [ ] C1 to C16 passed with the same receiver.
- [ ] C18 and C19 passed, or no PWM receiver will be used.
- [ ] D1 to D5 passed.
- [ ] F1 and F2 passed.
- [ ] G1 to G4 passed.
- [ ] iBUS receiver: A6, C20 and C21 passed, or no iBUS receiver will be used.
- [ ] C17, C20, C21 and part E passed, or written down as "not tested" in the pull request.
- [ ] The merged code is the tested code (`git diff <tested commit> main -- firmware/src` is empty after the merge).

This sheet does not clear the board for a weapon. The first test with a weapon needs its own plan:
closed test box, weapon without its blade first, arm switch set up, and a power link that can be
pulled from outside.

Result: safe to merge / not safe to merge. Signature: ______________
