# Hyperion live demo

A 3D page that mirrors a real Hyperion v1.2 board over USB: tilt the board and the model follows,
spin or play a motor, look inside the PCB, or fly it through gates. Without a board the page runs
a simulation and says so.

**Status:** the firmware passes the board simulator and the page passes its tests. Neither has been
run with a real board yet.

## Run it

1. Wire a brushed motor to M2 (TP15/TP16), 4x AA to BAT+/BAT- (TP1/TP2) and USB to TP3-TP6.
   Check the battery polarity. Clamp the motor or take the propeller off for the first run.
2. `flash.cmd` loads `firmware/build/hyperion_demo.uf2`. The first time, short BOOT (TP11) to GND
   (TP12) while plugging in USB; a blank board needs no short.
3. `start.cmd` serves the page at http://localhost:8137 and opens Edge (Web Serial needs Edge or
   Chrome).
4. Click "Pripojiť dosku" and pick the board. Next time it connects by itself.
5. Leave the board still for a second so the gyro calibrates. If the model tilts towards the wrong
   edge, use "Nastaviť strany" once.

## Motor safety

The board stops the motor by itself when the page goes quiet for 0.4 s, the USB port closes, the
battery drops below 5.15 V, or the motor draws more than 1.1 A for 1.5 s. Esc or Stop stops it at
once. USB alone puts almost 5 V on the battery input, so the motors start only above 5.3 V: without a
battery, or with a weak pack, they stay off and the page says so. A pack of four NiMH cells is
usually too low.

## Build and test

```sh
cmake --build firmware/build --target hyperion_demo   # setup: firmware/README.md
node --test demo/test/link.test.mjs                   # protocol, axes, simulation, songs
make -C firmware/sim                                  # includes the demo scenarios
```

The line protocol is described at the top of `firmware/src/demo.c`. `web/assets/board.glb` is
exported from `hardware/hyperion.kicad_pcb` with `kicad-cli pcb export glb --subst-models
--include-tracks --include-pads --include-zones --include-silkscreen --include-soldermask
--user-origin 0x0mm`. three.js (MIT) is in `web/vendor`, the Sora font (OFL) in `web/fonts`.
