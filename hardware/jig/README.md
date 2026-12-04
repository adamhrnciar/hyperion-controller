# Hyperion v1.2 test and flash jig

Pogo-pin bed for the 34 × 28 mm board. The board lies face up in a pocket. 20 pins from below
touch every bottom test pad (USB, SWD, BOOT, RUN, UART, PWM, 5 V, GND). A hinged lid clamps it
and carries 8 more pins onto the top pads (BAT+ ×2, GND ×2, M1A, M1B, M2A, M2B).

Source: `hyperion_jig.py` (FreeCAD, parametric). Rebuild with:

```
freecadcmd hardware/jig/hyperion_jig.py
```

The script checks for collisions and writes STEP and STL files (already placed for printing) to `out/`.

## Parts to buy

| Qty | Part | Note |
|-----|------|------|
| 28 (+4 spare) | ATTEND 303A-753018-000 pogo pin, GME 899-636 | SMT, H 7.5 mm, stroke 1.3 mm, 0.85 N, 2 A |
| 6 | M3×16 socket head | frame: deck + retainer + stand |
| 1 | M3×35 socket head | hinge pin (32 mm through the ears) |
| 1 | M3×25 socket head | clamp, head pressed into the knob |
| 2 | M3 nut | hinge and clamp |
| — | 0.25 mm² silicone wire for BAT/GND/motors, 30 AWG wire for signals | |

The GME 09403 pin (Ø3.9 mm) does not fit: the BAT+ and GND pads are only 3.8 mm apart.

## Printing (FDM, 0.4 mm nozzle, PETG preferred)

- **First print `hole_coupon`** (2 minutes). It has 3 rows of 4 holes with barrel bores of
  1.55, 1.65 and 1.75 mm. The edge notches merge into one mark per row: short = 1.55,
  medium = 1.65, longest = 1.75. Pick the row where a pin slides in with a light push and
  does not wobble. Set `BARREL_HOLE` to that value and rebuild. Tuned 2026-12-01: 1.75 mm. The tip bore (`TIP_HOLE`,
  1.45 since 2026-12-02; 1.30 was too tight in PLA) should let the piston move freely.
- 0.12–0.15 mm layers for `deck` and `lid`. Use Arachne / thin walls enabled: the walls between
  bottom pins are 0.40 mm. Holes can be cleaned with a 1.5–1.6 mm drill by hand.
- `deck`, `retainer`, `stand`, `knob`: print as exported, no supports.
- `lid`: exported top face down. Supports are needed only under the hinge knuckle.

## Assembly

1. Solder a wire to the flat base (flange) of each bottom pin. Label it (table below).
2. Turn the deck upside down. Drop the pins into their bores, flange side up. The flanges sit in
   the two row slots.
3. Put an M3 nut in the hex pocket under the clamp hole (left side of the deck).
4. Lay the retainer on top; the wires go out through its two slots. Screw deck + retainer to the
   stand with 6 × M3 (from the deck top).
5. Top pins: push them into the lid from the top, piston down, flange resting on the step. Solder
   the wire in the well above, then add a drop of hot glue or CA so the pin cannot lift.
   Join the two BAT+ pins together, and the two GND pins together.
6. Fit the lid between the hinge ears with M3 + nut. Press the M3×25 head into the knob.
7. Check: with no board, each bottom piston stands 0.7 mm above the support posts.
   A 0.7 mm preload is half the stroke. To change it, edit `PRELOAD` (0.4–1.0) and rebuild.

Load the board with the BAT+ corner at the triangle mark. The key under the lid hits L2 if the
board is turned 180°, so the lid will not close.

## Pin map

Bottom row near the battery edge (left to right, top view):
TP20 CRSF_RX, TP19 CRSF_TX, TP17 +5V, TP18 GND, TP6 GND, TP3 USB_VBUS, TP5 USB_D-, TP4 USB_D+,
TP11 BOOT, TP12 GND

Bottom row near the motor edge (left to right):
TP25 +5V, TP26 GND, TP21 PWM1, TP22 PWM2, TP23 PWM3, TP24 PWM4, TP7 RUN, TP8 SWCLK, TP9 SWDIO,
TP10 GND

Top (lid): TP1 BAT+ (2 pins), TP2 GND (2 pins), TP13 M1A, TP14 M1B, TP15 M2A, TP16 M2B

Suggested wiring:
- Cut USB cable: VBUS, D+, D-, GND. Keep the USB data wires short and twisted. At 2.05 mm pitch the
  pins are about 15 mm of unmatched stub, which is fine for full-speed USB.
- Debug probe (Pico / Raspberry Pi Debug Probe): SWCLK, SWDIO, GND. UART on CRSF_TX and CRSF_RX.
- BOOT: push button to GND (hold it while VBUS comes up to get the UF2 drive). RUN: push button to GND = reset.
- BAT+: bench supply with the current limit set to 2 A or less for the first power-up.

## Limits

- Each pin is rated 2 A. BAT+/GND use 2 pins each, so 4 A total. Motor pins carry 1 pin, which is
  enough for the 1.47 A current limit.
- The pins are rated for 10,000 cycles.
- Clamp force: 28 × 0.85 N ≈ 24 N. Five lid pushers press on free areas of the board. The
  supports under the board are directly below them, so the board does not bend.
