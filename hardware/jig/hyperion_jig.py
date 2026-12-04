# Hyperion v1.2 test/flash jig - parametric FreeCAD script.
# Run headless:  freecadcmd hardware/jig/hyperion_jig.py
# Outputs STEP + STL per part into hardware/jig/out/ (STLs placed for printing).
#
# Pogo pin: ATTEND 303A-753018-000 (GME 899-636, SMT, flat base).
#   piston d1.05, barrel d1.50 x 4.50 incl. flange, flange d1.83,
#   free height 7.50, working height 6.80, min 6.20, 0.85 N at working height.
#
# Coordinates: board-local, X right, Y up (top view), origin = board lower-left
# corner. Board 34 x 28 mm. From KiCad: X = kx - 100, Y = 128 - ky.
# Z = 0 is the deck underside = flange plane of the bottom pins.

import os, math, json
import FreeCAD as App
import Part
import MeshPart
from FreeCAD import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

# ---------------- pin ----------------
PIN_FREE = 7.50
PIN_BARREL_H = 4.50        # flange bottom to barrel top
PRELOAD = 0.70             # 7.50 - 6.80 working height (stroke 1.3 max)
TIP_HOLE = 1.45            # piston 1.05; 1.30 printed too tight in PLA 2026-12-02
BARREL_HOLE = 1.75         # barrel 1.50; tuned with hole_coupon 2026-12-01; wall at 2.05 pitch = 0.30 mm nominal
FLANGE_SLOT_W = 2.05       # flange 1.83, one slot per row
FLANGE_SLOT_D = 0.60

# ---------------- board / jig ----------------
BOARD_W, BOARD_H, BOARD_T, BOARD_R = 34.0, 28.0, 1.6, 1.0
POCKET_CLR = 0.15
SUPPORT_H = 0.8            # posts above pocket floor
POCKET_D = 2.0
COMP_CLR = 3.5             # lid underside above board top (L2 = 3.0 mm)
LID_T = 6.0
PUSHER_D = 2.0
KEY_D = 2.4
KEY_GAP = 1.4
RET_T = 3.0                # retainer plate under deck
STAND_H = 14.0
WALL = 3.0
M3_CLR, M3_PILOT, M3_NUT_AF = 3.4, 2.6, 5.8

BX0, BX1 = -10.0, 47.0
BY0, BY1 = -8.0, 36.0
AXIS_X = 42.0
KN_R = 4.0

Z_BB = PIN_FREE - PRELOAD               # board bottom = 6.8
Z_FLOOR = Z_BB - SUPPORT_H              # 6.0
Z_DECK = Z_FLOOR + POCKET_D             # 8.0
Z_BT = Z_BB + BOARD_T                   # 8.4
Z_LID = Z_BT + COMP_CLR                 # 11.9
Z_LIDTOP = Z_LID + LID_T                # 17.9
AXIS_Z = Z_LIDTOP - KN_R                # knuckle tangent to lid top -> lid prints flat
Z_TOPFLANGE = Z_BT + PIN_FREE - PRELOAD # top pin flange seat (15.2)
Z_TOPBARREL = Z_TOPFLANGE - PIN_BARREL_H

def k(kx, ky):
    return (kx - 100.0, 128.0 - ky)

BOTTOM = {
    "TP20 CRSF_RX": (110.0, 101.3), "TP19 CRSF_TX": (112.05, 101.3),
    "TP17 +5V": (114.1, 101.3), "TP18 GND": (116.15, 101.3),
    "TP6 GND": (118.2, 101.3), "TP3 USB_VBUS": (120.25, 101.3),
    "TP5 USB_D-": (122.3, 101.3), "TP4 USB_D+": (124.35, 101.3),
    "TP11 BOOT": (126.4, 101.3), "TP12 GND": (128.45, 101.3),
    "TP25 +5V": (111.0, 126.7), "TP26 GND": (113.05, 126.7),
    "TP21 PWM1": (115.1, 126.7), "TP22 PWM2": (117.15, 126.7),
    "TP23 PWM3": (119.2, 126.7), "TP24 PWM4": (121.25, 126.7),
    "TP7 RUN": (123.3, 126.7), "TP8 SWCLK": (125.35, 126.7),
    "TP9 SWDIO": (127.4, 126.7), "TP10 GND": (129.45, 126.7),
}
# BAT+ and GND get two pins each (pin rated 2 A; both motors stalled is about 3 A)
TOP = {
    "TP1 BAT+ a": (100.975, 102.0), "TP1 BAT+ b": (103.025, 102.0),
    "TP2 GND a": (100.975, 105.8), "TP2 GND b": (103.025, 105.8),
    "TP13 M1A": (105.7, 126.2), "TP14 M1B": (108.9, 126.2),
    "TP15 M2A": (113.1, 126.2), "TP16 M2B": (116.3, 126.2),
}
# lid pushers on free top-side spots; deck supports right under them
PUSHERS = [(101.6, 125.9), (119.5, 113.5), (132.2, 118.3), (133.0, 101.0), (113.5, 118.3)]
KEY = (125.5, 114.1)       # over U1 (0.9 mm); board turned 180 deg puts L2 here -> lid won't close
LEDS = [(120.15, 121.8), (130.65, 127.0)]

def box(x0, y0, z0, x1, y1, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def cyl(x, y, z0, z1, d):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0))

def rrect(x0, y0, x1, y1, z0, z1, r):
    b = box(x0, y0, z0, x1, y1, z1)
    edges = [e for e in b.Edges if abs(e.Vertexes[0].Point.z - e.Vertexes[1].Point.z) > 1e-6]
    return b.makeFillet(r, edges)

def hexprism(x, y, z0, z1, af):
    r = af / math.sqrt(3)
    pts = [V(x + r * math.cos(math.radians(60 * i)), y + r * math.sin(math.radians(60 * i)), z0) for i in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(V(0, 0, z1 - z0))

def rows(pads):
    r = {}
    for (kx, ky) in pads:
        r.setdefault(ky, []).append(kx)
    return {ky: sorted(v) for ky, v in r.items()}

CORNERS = [(BX0 + 4, BY0 + 4), (BX1 - 4, BY0 + 4), (BX0 + 4, BY1 - 4), (BX1 - 4, BY1 - 4),
           (17.0, BY0 + 4), (17.0, BY1 - 4)]
LATCH = (-6.0, BOARD_H / 2)

# ---------------- deck ----------------
deck = box(BX0, BY0, 0, BX1, BY1, Z_DECK)
c = POCKET_CLR
deck = deck.cut(rrect(-c, -c, BOARD_W + c, BOARD_H + c, Z_FLOOR, Z_DECK + 1, BOARD_R + c))
for x in (-1.5, BOARD_W + 1.5):                     # finger notches
    deck = deck.cut(cyl(x, BOARD_H / 2, Z_FLOOR + 0.5, Z_DECK + 1, 9.0))
for p in PUSHERS:                                   # board supports
    x, y = k(*p)
    deck = deck.fuse(cyl(x, y, Z_FLOOR - 0.01, Z_BB, 2.6))
for p in BOTTOM.values():                           # pin bores
    x, y = k(*p)
    deck = deck.cut(cyl(x, y, -1, PIN_BARREL_H, BARREL_HOLE))
    deck = deck.cut(cyl(x, y, PIN_BARREL_H - 0.01, Z_DECK, TIP_HOLE))
for ky, xs in rows(BOTTOM.values()).items():        # flange slot per row
    y = 128.0 - ky
    deck = deck.cut(box(xs[0] - 100 - 1.3, y - FLANGE_SLOT_W / 2, -1, xs[-1] - 100 + 1.3, y + FLANGE_SLOT_W / 2, FLANGE_SLOT_D))
KN_Y0, KN_Y1, EAR_GAP = 9.0, 19.0, 0.4              # hinge ears
for (y0, y1) in ((BY0 + 6, KN_Y0 - EAR_GAP), (KN_Y1 + EAR_GAP, BY1 - 6)):
    ear = box(AXIS_X - KN_R, y0, Z_DECK - 0.01, AXIS_X + KN_R, y1, AXIS_Z)
    ear = ear.fuse(Part.makeCylinder(KN_R, y1 - y0, V(AXIS_X, y0, AXIS_Z), V(0, 1, 0)))
    deck = deck.fuse(ear)
deck = deck.cut(Part.makeCylinder(M3_CLR / 2, 100, V(AXIS_X, -50, AXIS_Z), V(0, 1, 0)))
deck = deck.cut(Part.makeCylinder(3.4, 2.6, V(AXIS_X, BY0 + 6 - 0.01, AXIS_Z), V(0, 1, 0)))  # nut recess
deck = deck.cut(cyl(LATCH[0], LATCH[1], -1, Z_DECK + 1, M3_CLR))                           # clamp screw
deck = deck.cut(hexprism(LATCH[0], LATCH[1], -1, 3.0, M3_NUT_AF))                          # nut, closed by retainer
for (x, y) in CORNERS:
    deck = deck.cut(cyl(x, y, -1, Z_DECK + 1, M3_CLR))
    deck = deck.cut(cyl(x, y, Z_DECK - 3.0, Z_DECK + 1, 6.2))
tri = Part.Face(Part.makePolygon([V(-3.5, BOARD_H - 0.5, Z_DECK - 0.6), V(-1.2, BOARD_H + 1.8, Z_DECK - 0.6),
                                   V(-3.5, BOARD_H + 1.8, Z_DECK - 0.6), V(-3.5, BOARD_H - 0.5, Z_DECK - 0.6)])).extrude(V(0, 0, 1))
deck = deck.cut(tri).removeSplitter()               # triangle = BAT+ corner

# ---------------- retainer (holds bottom pin flanges, wires through slots) ----------------
ret = box(BX0, BY0, -RET_T, BX1, BY1, 0)
for ky, xs in rows(BOTTOM.values()).items():
    y = 128.0 - ky
    ret = ret.cut(box(xs[0] - 100 - 0.8, y - 0.6, -RET_T - 1, xs[-1] - 100 + 0.8, y + 0.6, 1))
for (x, y) in CORNERS:
    ret = ret.cut(cyl(x, y, -RET_T - 1, 1, M3_CLR))
ret = ret.cut(cyl(LATCH[0], LATCH[1], -RET_T - 1, 1, M3_CLR))  # screw tip clearance
ret = ret.removeSplitter()

# ---------------- stand ----------------
ZS0 = -RET_T - STAND_H
stand = box(BX0, BY0, ZS0, BX1, BY1, -RET_T).cut(box(BX0 + WALL, BY0 + WALL, ZS0 - 1, BX1 - WALL, BY1 - WALL, 0))
for (x, y) in CORNERS:
    stand = stand.fuse(cyl(x, y, ZS0, -RET_T, 8.0))
    stand = stand.cut(cyl(x, y, -RET_T - 10, -RET_T + 1, M3_PILOT))
stand = stand.cut(box(22, BY1 - WALL - 1, ZS0 - 1, 34, BY1 + 1, ZS0 + 9))   # wire exits
stand = stand.cut(box(BX0 - 1, 6, ZS0 - 1, BX0 + WALL + 1, 22, ZS0 + 9))
stand = stand.removeSplitter()

# ---------------- lid ----------------
LID_X0, LID_X1 = BX0 + 0.5, AXIS_X - KN_R - 0.6
lid = box(LID_X0, BY0 + 0.5, Z_LID, LID_X1, BY1 - 0.5, Z_LIDTOP)
RIM = 4.0
rim = box(LID_X0, BY0 + 0.5, Z_DECK + 0.05, LID_X0 + RIM + 2, BY1 - 0.5, Z_LID + 0.01)
rim = rim.fuse(box(LID_X0, BY0 + 0.5, Z_DECK + 0.05, LID_X1 - 4, BY0 + 0.5 + RIM, Z_LID + 0.01))
rim = rim.fuse(box(LID_X0, BY1 - 0.5 - RIM, Z_DECK + 0.05, LID_X1 - 4, BY1 - 0.5, Z_LID + 0.01))
lid = lid.fuse(rim)
kn = Part.makeCylinder(KN_R, KN_Y1 - KN_Y0, V(AXIS_X, KN_Y0, AXIS_Z), V(0, 1, 0))
kn = kn.fuse(box(LID_X1 - 1, KN_Y0, AXIS_Z - KN_R, AXIS_X, KN_Y1, Z_LIDTOP))
lid = lid.fuse(kn)
lid = lid.cut(Part.makeCylinder(M3_CLR / 2, 100, V(AXIS_X, -50, AXIS_Z), V(0, 1, 0)))
for p in PUSHERS:
    x, y = k(*p)
    lid = lid.fuse(cyl(x, y, Z_BT, Z_LID + 0.01, PUSHER_D))
kx_, ky_ = k(*KEY)
lid = lid.fuse(cyl(kx_, ky_, Z_BT + KEY_GAP, Z_LID + 0.01, KEY_D))
for p in TOP.values():                              # top pins, pointing down
    x, y = k(*p)
    lid = lid.fuse(cyl(x, y, Z_TOPBARREL + 0.2, Z_LID + 0.01, 2.8))   # boss guides barrel
for p in TOP.values():
    x, y = k(*p)
    lid = lid.cut(cyl(x, y, Z_TOPBARREL - 1, Z_TOPFLANGE, BARREL_HOLE))
    lid = lid.cut(cyl(x, y, Z_TOPFLANGE, Z_LIDTOP + 1, 2.3))          # flange seat + solder well
for p in LEDS:
    x, y = k(*p)
    lid = lid.cut(cyl(x, y, Z_LID - 1, Z_LIDTOP + 1, 3.0))
lid = lid.cut(cyl(LATCH[0], LATCH[1], Z_DECK - 1, Z_LIDTOP + 1, M3_CLR))
lid = lid.removeSplitter()

# ---------------- knob (M3 socket head pressed in) ----------------
knob = cyl(0, 0, 0, 8, 16)
for i in range(10):
    a = math.radians(36 * i)
    knob = knob.cut(cyl(8.6 * math.cos(a), 8.6 * math.sin(a), -1, 9, 2.4))
knob = knob.cut(cyl(0, 0, 3, 9, 5.7)).cut(cyl(0, 0, -1, 9, M3_CLR)).removeSplitter()

# ---------------- hole test coupon: 3 rows x 4 pins, barrel hole 1.55 / 1.65 / 1.75 ----------------
coupon = box(0, 0, 0, 11, 12, Z_FLOOR)
for r, bd in enumerate((1.55, 1.65, 1.75)):
    y = 2 + r * 4
    for i in range(4):
        x = 2.4 + i * 2.05
        coupon = coupon.cut(cyl(x, y, -1, PIN_BARREL_H, bd)).cut(cyl(x, y, PIN_BARREL_H - 0.01, Z_FLOOR + 1, TIP_HOLE))
    coupon = coupon.cut(box(1.0, y - FLANGE_SLOT_W / 2, -1, 10.0, y + FLANGE_SLOT_W / 2, FLANGE_SLOT_D))
    for n in range(r + 1):                          # notches = row number
        coupon = coupon.cut(box(-0.1, y - 0.3 + 0.0, Z_FLOOR - 0.6, 0.6, y + 0.3, Z_FLOOR + 1).translated(V(0, 0, 0)) if n == 0 else
                            box(-0.1, y - 0.3, Z_FLOOR - 0.6, 0.6, y + 0.3, Z_FLOOR + 1).translated(V(0, 0, -1.2 * n)))
coupon = coupon.removeSplitter()

# ---------------- checks ----------------
def check(name, cond):
    print(("OK   " if cond else "FAIL ") + name)
    return cond

board = rrect(0, 0, BOARD_W, BOARD_H, Z_BB, Z_BT, BOARD_R)
ok = True
ok &= check("knuckle clears deck (%.1f mm)" % (AXIS_Z - KN_R - Z_DECK), AXIS_Z - KN_R > Z_DECK + 0.5)
ok &= check("bottom piston protrudes above supports by preload (%.2f)" % (PIN_FREE - Z_BB), abs(PIN_FREE - Z_BB - PRELOAD) < 1e-6)
ok &= check("top barrel end above board (%.1f mm)" % (Z_TOPBARREL - Z_BT), Z_TOPBARREL - Z_BT > 1.5)
ok &= check("lid does not hit board", lid.common(board).Volume < 1e-3)
ok &= check("lid does not hit deck", lid.common(deck).Volume < 1e-3)
ok &= check("board fits pocket", deck.common(board).Volume < 1e-3)
ok &= check("all solids valid", all(s.isValid() for s in (deck, ret, stand, lid, knob, coupon)))

# ---------------- export ----------------
parts = {"deck": deck, "retainer": ret, "stand": stand, "lid": lid, "knob": knob, "hole_coupon": coupon}
FLIP = {"lid"}  # print top face down
for name, s in parts.items():
    s.exportStep(os.path.join(OUT, name + ".step"))
    ps = s.copy()
    if name in FLIP:
        ps.rotate(V(0, 0, 0), V(1, 0, 0), 180)
    bb = ps.BoundBox
    ps.translate(V(-bb.XMin, -bb.YMin, -bb.ZMin))
    MeshPart.meshFromShape(Shape=ps, LinearDeflection=0.02, AngularDeflection=0.2).write(os.path.join(OUT, name + ".stl"))

# preview mesh (assembled, closed)
pins = []
for p in BOTTOM.values():
    x, y = k(*p)
    pins += [cyl(x, y, 0, PIN_BARREL_H, 1.5), cyl(x, y, PIN_BARREL_H, Z_BB, 1.05)]
for p in TOP.values():
    x, y = k(*p)
    pins += [cyl(x, y, Z_TOPBARREL, Z_TOPFLANGE, 1.5), cyl(x, y, Z_BT, Z_TOPBARREL, 1.05)]
prev = {}
for name, s in [("stand", stand), ("retainer", ret), ("deck", deck), ("board", board),
                ("pins", Part.makeCompound(pins)), ("lid", lid)]:
    v, f = s.tessellate(0.1)
    prev[name] = {"v": [[p.x, p.y, p.z] for p in v], "f": [list(t) for t in f]}
json.dump(prev, open(os.path.join(OUT, "preview.json"), "w"))
print("ALL CHECKS PASSED" if ok else "SOME CHECKS FAILED")
