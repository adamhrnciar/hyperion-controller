<p align="center"><img src="images/hyperion_logo.svg" width="220" alt="Hyperion logo"></p>

# Hyperion: antweight combat robot controller

Open-source all-in-one controller for 150 g antweight combat robots. One 34 × 28 mm 2-layer
board takes the RC receiver signal, drives two brushed motors, powers the receiver and reads an
IMU, battery voltage and motor current. Hardware in KiCad 10, firmware in C on the Raspberry Pi
Pico SDK.

Designed by Adam Hrnčiar (FEKT, Brno University of Technology) for the Czech Combat Robot League.

| Top | Bottom |
|---|---|
| ![Top render](images/render_top.png) | ![Bottom render](images/render_bottom.png) |

## Status

**Bring-up of v1.2 has started. Board 1 of 4 runs on USB and on a 6.4 V battery pack and drives a
motor on both channels. Receiver input, failsafe, the current limit, thermal behaviour and 2S to 4S
supply are not tested yet, so do not put it in a robot.**

| Part | State |
|---|---|
| PCB design | v1.2 done: DRC and schematic parity clean, [pre-order review](docs/v1.2-preorder-review-2026-11-13.md) |
| Boards | Sponsored by PCBWay and CircuitNinja. 4 assembled boards from PCBWay and bare v1.2 PCBs have arrived |
| Bring-up | In progress. Results of board 1 (2026-12-21): [firmware/BRINGUP.md](firmware/BRINGUP.md#results-board-1-2026-12-21) |
| Firmware | Builds for all 9 modes. 263 host unit checks and the board simulator pass. The `blink`, `adc`, `imu` and `motor` modes have run on board 1 |
| Test jig | 3D-printed pogo-pin jig designed in FreeCAD ([hardware/jig](hardware/jig)); pin-hole sizes tuned with test prints |

## Block diagram

```mermaid
flowchart LR
    BAT["2-4S LiPo"] --> PROT["Reverse polarity P-FET<br/>+ SMF18A TVS"]
    PROT --> VBAT(("VBAT"))
    VBAT --> BUCK["5 V buck<br/>LMR51610"]
    BUCK --> LDO["3.3 V LDO<br/>ME6211"]
    BUCK --> RX5["Receiver 5 V<br/>+ PWM header 5 V"]
    LDO --> MCU
    VBAT --> DRVA["DRV8231A<br/>motor A"]
    VBAT --> DRVB["DRV8231A<br/>motor B"]
    RX["RC receiver<br/>SBUS / CRSF / iBUS / PWM"] -->|UART or PIO| MCU["RP2354A<br/>(RP2350, 2 MB flash)"]
    MCU -->|PWM IN1/IN2| DRVA
    MCU -->|PWM IN1/IN2| DRVB
    DRVA -->|IPROPI current| MCU
    DRVB -->|IPROPI current| MCU
    VBAT -->|divider| MCU
    MCU <-->|SPI| IMU["LSM6DSV32X IMU"]
    MCU --> PWM["4 PWM pads<br/>weapon ESC, servo"]
    USB["USB / SWD pads"] --- MCU
    DRVA --> MA["Left motor"]
    DRVB --> MB["Right motor"]
```

## Specification

| | |
|---|---|
| MCU | RP2354A (RP2350 with 2 MB in-package flash), 12 MHz crystal |
| Motor drivers | 2× TI DRV8231A brushed H-bridge, 4.5 to 33 V. Current regulated to about 1.5 A per channel (IPROPI, R = 1.5 kΩ, VREF = 3.3 V); current feedback to the ADC |
| Input | 2 to 4S LiPo. AON7403 P-FET reverse-polarity protection, SMF18A TVS, battery voltage sensing |
| Rails | 5 V buck (LMR51610) for the receiver and PWM header; 3.3 V LDO (ME6211) |
| Receiver input | UART/RC pads for ELRS/CRSF, SBUS, iBUS and PPM, with 5 V supply. Firmware supports SBUS (PIO), CRSF and iBUS (UART) and 2-channel PWM |
| Outputs | 4 PWM pads (weapon ESC, servo, spare), each with 5 V and GND |
| IMU | LSM6DSV32X (±32 g, gyro) on SPI, for auto-invert and gyro steering (simulated only so far) |
| Programming | USB pads (UF2 bootloader, BOOT pad) and SWD pads |
| Board | 34 × 28 mm, 2 layers, 1.6 mm FR-4, 0.2 mm track/space, 0.3 mm drill. Battery and motor pads on the edge |

### Motor target

- **Drive:** 1 to 2 N10/N20 gearmotors per side on 2 to 4S, about 1.5 A regulated per channel
  (1.47 A nominal). Motors sharing a channel share that limit. Choose motors rated for the
  applied voltage.
- **Thermal limit:** 1.47 A is a current-regulation setting, not a measured continuous rating.
  Stall and pushing tests on 2S, 3S and 4S are part of bring-up.
- **Compared with the Malenki Nano HV** (1 A continuous / 3 A peak on 3 channels, AFHDS 2A
  receiver only, no BEC): Hyperion targets the same motor class and adds a 5 V BEC, an IMU,
  current and battery sensing and external receiver inputs.
- **Not for beetleweight drive** (5 to 12 A per channel). Hyperion can still be the brain of such
  a robot and drive external ESCs from its PWM pads.

## Repository layout

```
hardware/       KiCad 10 project (schematic, PCB, project symbol and footprint libraries)
hardware/jig/   FreeCAD script for the pogo-pin test and flash jig, STEP/STL outputs
fab/            v1.2 manufacturing files: Gerbers + drill (zip), BOM, pick-and-place, DRC report
docs/           Schematic PDF, pre-order review, v1.3 driver research
firmware/       Firmware (C, Pico SDK), host unit tests, board simulator, bring-up plan
images/         Renders and logo
```

## Building the firmware

Needs `arm-none-eabi-gcc` with newlib, CMake 3.13+, Ninja and Pico SDK 2.1 or later (2.3.1
tested). Full details, build options and the 8 test modes are in
[firmware/README.md](firmware/README.md).

```sh
git clone --depth 1 https://github.com/raspberrypi/pico-sdk ~/pico-sdk
git -C ~/pico-sdk submodule update --init --depth 1 lib/tinyusb
export PICO_SDK_PATH=~/pico-sdk

cmake -S firmware -B firmware/build -G Ninja      # add -DHYPERION_RC_PROTOCOL=CRSF, IBUS or PWM
cmake --build firmware/build                      # firmware/build/hyperion_<mode>.uf2
```

Flash a `.uf2` over USB with the BOOT pad shorted at power-up (UF2 bootloader), or the `.elf` over SWD.

## Testing without hardware

```sh
make -C firmware/test     # host unit tests: SBUS/CRSF/iBUS parsers, arming/failsafe, mixer, attitude, auto-invert, gyro steering (263 checks)
make -C firmware/sim -j4  # unchanged firmware on a model of the board (needs pioasm from the build)
build/failsafe_sbus -v dropout   # run one scenario with the firmware console (inside firmware/sim)
```

The simulator models the RP2354A peripherals the firmware uses (GPIO, PWM, PIO, UART, ADC,
watchdog) plus the IMU and DRV8231A, and feeds simulated SBUS, CRSF, iBUS and PWM receivers. Its
scenarios follow BRINGUP.md: arming, motor directions, failsafe timing, a pulled wire, watchdog,
timer wrap and every test mode. The SBUS PIO program is executed as assembled, at 0, ±1.5 and
±3 % baud error. It cannot prove anything about the real board: analog behaviour (ringing,
brown-out, current chopping), USB, interrupt latency and execution time are not modelled. See
[firmware/sim/README.md](firmware/sim/README.md).

## Firmware features

Done:
- SBUS, CRSF, iBUS and PWM receiver input with failsafe. On signal loss the drive motors brake and
  the weapon ESC gets no pulses. iBUS needs an arm switch on CH5 with its failsafe set to off, see
  [firmware/README.md](firmware/README.md#safety-behaviour).
- Arming interlock: the robot only arms with the drive stick centred and the weapon stick down.
  A dropout shorter than 1 s during a match resumes driving at once.
- Tank mixing, DRV8231A drive, weapon ESC output on PWM1
- IMU, battery voltage and motor current readout
- Auto-invert: when the robot lands on its back, the sticks keep working as before. On by default
- Gyro steering, switched on with CH6: the stick sets the turn rate, and the robot holds its heading
  while driving straight, also with unequal motors or after a hit. It takes over only after normal
  steering has shown that the robot turns the way it is told, and it never moves a motor while the
  sticks are centred. Tested on a simulated robot only, see
  [firmware/README.md](firmware/README.md#imu-driving-help)
- Battery voltage and motor current telemetry to the transmitter (CRSF)
- Bring-up test modes, including a stall test for the drivers' thermal shutdown

Planned:
- PPM input

## Building a board

- **PCB:** upload `fab/hyperion-v1.2-gerbers.zip` (2 layers, 1.6 mm). The RP2354A's 0.4 mm-pitch
  QFN needs a stencil.
- **Assembly:** `fab/hyperion-v1.2-bom.csv` lists LCSC and manufacturer part numbers,
  `fab/hyperion-v1.2-pos.csv` the pick-and-place data. C3 (100 µF bulk) is hand-wired; fit it for
  4S. The TPx test pads have no part.
- **PCBWay:** `fab/pcbway/` holds the package that was ordered: Gerbers, assembled-parts BOM,
  centroid file and `ASSEMBLY_NOTES.md`.
- **Opening the design:** KiCad 10. Custom symbols and footprints are in
  `hardware/hyperion.kicad_sym` and `hardware/hyperion.pretty`.
- **Test jig:** `freecadcmd hardware/jig/hyperion_jig.py` rebuilds the jig; printing and assembly
  notes are in [hardware/jig/README.md](hardware/jig/README.md).

## Buying a board

Assembled and tested boards will be sold once v1.2 has passed testing. You are also free to build
your own from the files here.

## Thanks

[PCBWay](https://www.pcbway.com) and [CircuitNinja](https://circuitninja.cz) sponsored the
v1.2 boards.

## License

The hardware is licensed under [CERN-OHL-S-2.0](LICENSE). You may make, modify and sell the board,
as long as you publish the source of any modified version under the same licence.

The firmware in `firmware/` is licensed under [GPL-3.0-or-later](firmware/LICENSE).
`firmware/pico_sdk_import.cmake` is BSD-3-Clause (Raspberry Pi Ltd).

The licence does not cover the name "Hyperion" or the Hyperion logo. Modified or third-party boards
must not be sold under that name or with that logo.
