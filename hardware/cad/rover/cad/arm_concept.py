"""LOOK-ONLY concept 4: two arms, one on each side of the rover, on the track base. Not a printable design.

The user's rules for this one (2026-12-05):
- the deck's two side strips (outside the phone holder's walls) are cut off, and then an arm must be able to swing
  straight up and down with NOTHING of the phone holder in its way, on both sides alike: the ears, the clamp bump on
  one wall, and the clamp screw that sticks out of it. So both arms stand out far enough for their inner face to pass
  the clamp screw's head (`vertical_clearance` proves it);
- the arm base stands well above the track, so thicker track pads fit later (`PAD_ROOM`).

- Base block: a flat brick on the motor bridge, held by the two motor-cap screws on that side, (58, -47) and
  (58, -13). The gearbox tub screws onto it and overhangs the track, 13 mm above the chain.
- Gearbox: tub (floor down) and a flat lid at the deck's height; the lid runs inwards as a tab through the opening at
  the foot of the phone holder's gusset onto the battery box's screw point, and backwards as the motor's shelf.
  On the lid: the yellow BO gear motor, shaft down, and the round disc the arm bolts to. Inside: 12 teeth on the
  motor, a 30 + 12 double gear, 38 teeth under the disc (about 8 to 1). The angle sensor (white square board, bag
  R175153) lies in a recess in the floor under the output gear.
- Each gear is held at both ends. The motor's gear runs in its own two holes; the motor's double-flat shaft only
  drives it, so the shaft's wobble does not reach the teeth.
- Arm: shoulder, elbow and claw, one MG90S servo each. The upper arm is two flat dog-bone plates; the forearm is one
  rounded bar between them with the elbow servo in its root, so both joints are held on both sides and the arm is no
  wider than the upper arm's plates. The claw is two geared fingers that open sideways, flat to the ground, under the
  palm; its servo stands on the palm between two cheeks.
- Printing: every piece lies flat or stands on a flat face, no supports.

BO motor sizes are from a maker's dimension drawing of this motor family (TT gear box, MJ-22ZC); the servo and the
sensor board are listing sizes. None is measured on the user's own parts yet. Only the preset poses are checked for
parts passing through each other.

    uv run python cad/arm_concept.py     # writes out/arm/: arm_3d.html (needs internet for three.js), arm_concept.png
"""
import json
import math
import sys

from build123d import Plane, Polygon, Pos, Rot, extrude, mirror

import concepts as C
import top_build as T
import view3d as V

R, S, D = T.R, T.S, T.D
box, prism_yz = T.box, T.prism_yz
OUT = R.ROOT / "out" / "arm"

# ---------------------------------------------------------------- bought parts
# BO (TT) motor, from the maker's drawing: gearbox 37 x 22.44 x 18.6; tail to the gearbox's round end 65.2; shaft 5.4
# with 3.7 flats, 8.7 to 9.3 out, 9.25 from the round end; a 4 mm nub 1.9 tall on the shaft face, 11.25 from the shaft;
# two 3 mm holes 17.6 apart, 22.55 from the shaft. Speed and torque: the listing's 300 turns a minute, a retailer's
# 0.35 kg cm rated for that type (to be measured on the bench).
BO = dict(len=65.2, w=22.44, t=18.6, nose=9.25, box=37.0, can_r=10.2, can=21.0, shaft_r=2.7, shaft=8.7, nub=11.25,
          g=30.0, rpm=300.0, rated=0.35)
SV = dict(l=22.8, w=12.2, h=22.7, axis=5.9, ear=4.75, ear_at=16.5, ear_t=2.5, turret=4.5, top=32.0, g=14.5,
          stall=1.8, stall6=2.2)                   # MG90S (listing sizes): body, shaft from one end, ears, horn face from
#                                                    the bottom; grams with its lead; stall torque at 4.8 V and 6 V
SENS = dict(s=23.0, t=1.6, g=2.0)                  # R175153 board
GEAR = dict(m=1.0, z1=12, z2=30, z3=12, z4=38, w=7.5)   # tooth size (module), teeth, thickness of each gear
RATIO = GEAR["z2"] / GEAR["z1"] * GEAR["z4"] / GEAR["z3"]
STEP2 = GEAR["z4"] / GEAR["z3"]
EFF = 0.8                                          # two printed gear steps, a guess


def tip_r(z):
    return GEAR["m"] * (z / 2 + 1)


# ---------------------------------------------------------------- layout of arm A (the +x side, where the phone's
# clamp screw is). x across the robot, y along it (the phone looks towards -y), z up. Arm B is its mirror image.
PAD_ROOM = 11.0                                    # the base block's height: lifts the gearbox clear of the track, for
#                                                    thicker track pads later
ZB = R.ZC + PAD_ROOM                               # 73: the gearbox tub's underside
FLOOR, ROOMZ, LID = 5.5, 16.5, 3.0                 # gearbox floor (the sensor's recess is in it), room for gears, lid
Z0, Z1 = ZB + FLOOR, ZB + FLOOR + ROOMZ            # 78.5, 95: inside of the box; its top is level with the deck's top
ZL = Z1 + LID                                      # 98: top of the lid; the motor lies on it
ZLO = (Z0 + 0.5, Z0 + 0.5 + GEAR["w"])             # lower gears: the double gear's small wheel and the output gear
ZUP = (ZLO[1] + 0.5, ZLO[1] + 0.5 + GEAR["w"])     # upper gears: the motor's gear and the double gear's big wheel
ZDISC = ZL + 3.3                                   # 101.3: top of the disc the arm bolts to
HALF_ARM = 21.75                                   # the arm's half width: the outer faces of the upper arm's plates
SCREW_HEAD_X = T.PH.w / 2 - T.TOP["side"] + T.TOP["pad"][2] + 23.2   # 60.5: the clamp screw's head, phone clamped
CLEAR = 1.75                                       # the arm's inner face passes the clamp screw's head by this much
O = (round(SCREW_HEAD_X + CLEAR + HALF_ARM, 1), -30.0)   # the base's turning axis: between the two cap screws (y)
P = (O[0], 2.6)                                    # the motor's shaft, behind it; the motor trails back along the side
WALL = 2.5
DECK_CUT = T.HALF_W + 0.3                          # the deck's side strips are cut off outside this (39.2)
BLOCK = (40.0, 68.0, -52.0, -8.0)                  # the base block on the motor bridge: x0, x1, y0, y1
TUB_SCREWS = ((46.0, -46.0), (45.0, -16.0), (62.0, -50.0))   # the tub's own screws into the block


def third(o, p, ro, rp):
    """The double gear's axle: ro from o and rp from p, on the side nearer the robot's middle."""
    dx, dy = p[0] - o[0], p[1] - o[1]
    d = math.hypot(dx, dy)
    a = (ro * ro - rp * rp + d * d) / (2 * d)
    h = math.sqrt(ro * ro - a * a)
    m = (o[0] + a * dx / d, o[1] + a * dy / d)
    return min((m[0] - h * dy / d, m[1] + h * dx / d), (m[0] + h * dy / d, m[1] - h * dx / d))


CC = third(O, P, GEAR["m"] * (GEAR["z3"] + GEAR["z4"]) / 2, GEAR["m"] * (GEAR["z1"] + GEAR["z2"]) / 2)
GATE = T.SCREWS[2]                                 # (26, -36): the battery box's screw point behind the gusset's opening
CAPS = [(R.CAP_SCREW[0], R.DY - R.CAP_SCREW[1]), (R.CAP_SCREW[0], R.DY + R.CAP_SCREW[1])]   # (58, -47), (58, -13)
FOOT_T = 2.4                                       # floor left under each cap screw's head: an M3x20 still takes 4 mm
ZS = ZDISC + 5.5 + SV["w"] / 2                     # 112.9: shoulder axis
# The arm is drawn in its own frame: turning axis at (0, 0), arm along +y, then turned round to point forward.
SHY = 5.5                                          # shoulder axis ahead of the turning axis (centres the servo's body)
XE = -14.75                                        # the shoulder and elbow servos' bottom; the horn face is at XE + 32
EF = ((XE + SV["top"] + 0.5, XE + SV["top"] + 4.5), (XE - 7.0, XE - 3.0))   # upper arm's two plates (x): +-17.75..21.75
FB = (XE - 2.5, XE + SV["h"] + 4.2)                # the forearm's bar (x): from behind the elbow servo to its turret
L1, L2, FING = 70.0, 60.0, 50.0                    # shoulder to elbow; elbow to finger pivots; finger
EL = SHY + L1
YF = EL + L2
ZFING = (ZS - 9.0, ZS - 3.0)                       # the fingers lie under the palm, nearest the ground
FP, PAD_X = 10.0, 9.7                              # finger pivot to the centre plane; the pad's face from the pivot
GRIP = FING - 15.0                                 # where a held thing sits, from the finger pivots
LIMIT = dict(yaw=(-30, 100), sh=(-20, 100), el=(-140, 140), cl=(0, 40))
# name, base turn (out is positive), shoulder, elbow, claw (degrees; up is positive)
PRESETS = [("arms forward", 0, 0, 0, 25), ("pick from the floor", 0, -15, -37, 35), ("carry", 0, 30, -30, 4),
           ("arms out to the sides", 90, 0, 0, 25), ("arms straight up", 0, 90, 0, 0), ("up and leaning forward", 0, 70, 20, 0),
           ("turned inwards", -30, 0, 0, 25), ("folded for driving", 0, 100, -135, 0)]

G_BOX = "NEW, to print: base block (on the two motor-cap screws), gearbox tub, motor strap"
G_LID = "NEW, to print: gearbox lid with its tab and the motor's shelf (untick to look inside)"
G_GEAR = "NEW, to print: 3 gears (12 teeth; 30 + 12 teeth; 38 teeth with the arm's disc)"
G_ARM = "NEW, to print: shoulder turret, upper arm, forearm, palm, 2 fingers"
G_BO = "you have them: yellow gear motors (BO), one per arm"
G_SENS = "you have them: angle sensors (white square board, bag R175153) and magnets"
G_SERVO = "you have them: servos (MG90S), 3 per arm"
G_ROBOT = "the robot as printed (deck shown with its side strips cut off)"
GROUPS = (G_BOX, G_LID, G_GEAR, G_ARM, G_BO, G_SENS, G_SERVO, G_ROBOT)
C_BASE, C_ARM, C_GEAR, C_PIN, C_BO, C_CAN, C_SHAFT, C_SENS, C_SERVO = ("#1f9e8f", "#7b61c9", "#f3efe6", "#d6312b", "#f2c200",
                                                                       "#b9bec5", "#fafafa", "#ffffff", "#2b6fd6")


def wpt(x, y, z=0.0):
    """A point of the arm's own frame, on the robot."""
    return (O[0] - x, O[1] - y, z)


TIP = wpt(0.0, YF + FING, (ZFING[0] + ZFING[1]) / 2)   # between the closed fingertips
# id: parent, pivot (x, y, z), axis, joint, turns per joint turn
NODES = {
    "fix": (None, (0, 0, 0), None, None, 0),
    "pin": (None, (*P, 0), "z", "yaw", RATIO),
    "mid": (None, (*CC, 0), "z", "yaw", -STEP2),
    "turn": (None, (*O, 0), "z", "yaw", 1),
    "up": ("turn", wpt(0, SHY, ZS), "x", "sh", -1),
    "fore": ("up", wpt(0, EL, ZS), "x", "el", -1),
    "f_a": ("fore", wpt(FP, YF, ZFING[0]), "z", "cl", -1),            # the finger on the claw servo's shaft
    "f_b": ("fore", wpt(-FP, YF, ZFING[0]), "z", "cl", 1),            # the other finger, geared to it
}


def onto(part):
    """A solid of the arm's own frame, on the robot (arm A)."""
    return Pos(O[0], O[1], 0) * Rot(0, 0, 180) * part


def plan(pts, z0, z1):
    return Pos(0, 0, z0) * extrude(Polygon(*pts, align=None), z1 - z0)


def hull(circles, n=48):
    pts = sorted({(round(cx + r * math.cos(2 * math.pi * k / n), 3), round(cy + r * math.sin(2 * math.pi * k / n), 3))
                  for (cx, cy), r in circles for k in range(n)})

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(pts[::-1])


def gear_z(c, teeth, z0, z1, phase, holes=0, hole_r=0.0, hole_at=0.0):
    """A gear lying flat, one tooth centred on `phase`. Plain trapezium teeth: for looking at."""
    m = GEAR["m"]
    p, rr, ra = 2 * math.pi / teeth, m * (teeth / 2 - 1.25), m * (teeth / 2 + 1)
    pts = []
    for k in range(teeth):
        a = phase + k * p
        pts += [(c[0] + r * math.cos(a + f * p), c[1] + r * math.sin(a + f * p))
                for r, f in ((rr, -0.27), (ra, -0.11), (ra, 0.11), (rr, 0.27))]
    g = plan(pts, z0, z1)
    for k in range(holes):
        a = 2 * math.pi * (k + 0.5) / holes
        g -= D.rod_z(hole_r, z0 - 1, z1 + 1, c[0] + hole_at * math.cos(a), c[1] + hole_at * math.sin(a))
    return g


def servo_x(bottom, sx, y, z, long_back):
    """An MG90S with its shaft along x: `bottom` is its base, sx its direction (+1: shaft towards +x). (y, z) is the
    shaft; the long end of the body goes towards -y when long_back."""
    q = SV
    y0, y1 = (y - (q["l"] - q["axis"]), y + q["axis"]) if long_back else (y - q["axis"], y + q["l"] - q["axis"])

    def xs(a, b):
        return sorted((bottom + sx * a, bottom + sx * b))
    s = box(*xs(0, q["h"]), y0, y1, z - q["w"] / 2, z + q["w"] / 2)
    s += box(*xs(q["ear_at"], q["ear_at"] + q["ear_t"]), y0 - q["ear"], y1 + q["ear"], z - q["w"] / 2, z + q["w"] / 2)
    s += D.rod_x(q["w"] / 2 - 0.2, *xs(q["h"] - 0.1, q["h"] + q["turret"]), y, z)
    s += D.rod_x(2.4, *xs(q["h"], q["top"] - 0.1), y, z)
    return s


def dogbone(y0, y1, r0, r1, half, xs):
    """A flat link plate seen from the side: a round end at each joint, a straight bar between."""
    return D.rod_x(r0, *xs, y0, ZS) + D.rod_x(r1, *xs, y1, ZS) + box(*xs, y0, y1, ZS - half, ZS + half)


def servo_up(z0, x, y, long_back):
    """An MG90S standing on z = z0 with its shaft straight down at (x, y)."""
    q = SV
    y0, y1 = (y - (q["l"] - q["axis"]), y + q["axis"]) if long_back else (y - q["axis"], y + q["l"] - q["axis"])
    s = box(x - q["w"] / 2, x + q["w"] / 2, y0, y1, z0, z0 + q["h"])
    e0 = z0 + q["h"] - q["ear_at"] - q["ear_t"]
    return s + box(x - q["w"] / 2, x + q["w"] / 2, y0 - q["ear"], y1 + q["ear"], e0, e0 + q["ear_t"])


def finger(sign):
    """One finger, flat under the palm: a 20-tooth hub on its pivot and a curved jaw (arm's own frame)."""
    px, teeth = sign * FP, 20
    p, rr, ra = 2 * math.pi / teeth, teeth / 2 - 1.25, teeth / 2 + 1.0
    phase = math.pi if sign > 0 else p / 2
    pts = []
    for k in range(teeth):
        a = phase + k * p
        pts += [(px + r * math.cos(a + f * p), YF + r * math.sin(a + f * p))
                for r, f in ((rr, -0.27), (ra, -0.11), (ra, 0.11), (rr, 0.27))]
    jaw = [(-5.0, 5.0), (-5.0, 22.0), (-PAD_X, 36.0), (-PAD_X, FING), (-5.5, FING + 2.0), (-2.5, 40.0), (5.0, 24.0),
           (5.0, 5.0)]
    return plan(pts, *ZFING) + plan([(px + sign * x, YF + y) for x, y in jaw], *ZFING)


def toward(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def base_parts():
    """The base block (a flat brick on the motor bridge, the two cap screws let into it), the gearbox tub that screws
    onto it (floor, rim, the double gear's post), and the lid, which runs inwards as the tab onto the battery box's
    screw point and backwards as the shelf the motor lies on."""
    g, half = GEAR, SENS["s"] / 2
    r1, r2, r4 = tip_r(g["z1"]), tip_r(g["z2"]), tip_r(g["z4"])
    x0, x1, y0, y1 = BLOCK
    block = box(x0, x1, y0, y1, R.ZC, ZB)
    for c in CAPS:                                                                # cap screws: head let in, 2.4 left
        block -= D.rod_z(3.9, R.ZC + FOOT_T, ZB + 1, *c) + D.rod_z(1.7, R.ZC - 1, R.ZC + FOOT_T + 1, *c)
    for c in TUB_SCREWS:
        block -= D.rod_z(2.05, ZB - 5.5, ZB + 1, *c)                              # inserts for the tub's screws
    outer = [(O, r4 + 1.0 + WALL), (CC, r2 + 1.0 + WALL), (P, r1 + 1.5 + WALL)]
    inner = [(c, r - WALL) for c, r in outer]
    tub = plan(hull(outer), ZB, Z1) - plan(hull(inner), Z0, Z1 + 1)
    assert tub.volume < 0.8 * plan(hull(outer), ZB, Z1).volume, "the tub was not hollowed"
    foot = [((x0 + 4.0, y0 + 4.0), 4.0), ((x0 + 4.0, y1 - 4.0), 4.0), ((x1 - 4.0, y0 + 4.0), 4.0), (O, r4 + 1.0 + WALL),
            (CC, r2 + 1.0 + WALL)]
    tub += plan(hull(foot), ZB, Z0)                                               # the floor runs on over the block
    tub += D.rod_z(3.0, Z0 - 0.1, Z1, *CC)                                        # the double gear turns on this post
    for c in TUB_SCREWS:                                                          # head let in, for an M3x6
        tub -= D.rod_z(3.9, ZB + 2.5, Z0 + 1, *c) + D.rod_z(1.7, ZB - 1, ZB + 3.0, *c)
    tub -= box(O[0] - half - 0.5, O[0] + half + 0.5, O[1] - half - 0.5, O[1] + half + 0.5, Z0 - 3.0, Z0 + 1)   # sensor
    tub -= D.rod_z(3.2, ZB + 2.0, Z0 + 1, *P)                                     # the motor gear's lower end runs here
    my1 = P[1] - BO["nose"] + BO["len"]
    lid = plan(hull(outer), Z1, ZL) + box(P[0] - BO["w"] / 2 - 1.0, P[0] + BO["w"] / 2 + 1.0, P[1] + 6.0, my1 - 4.0, Z1, ZL)
    lid += box(GATE[0] - 6.0, O[0] - 18.0, -41.5, -31.0, Z1, ZL)                  # tab through the gusset's opening
    lid += box(GATE[0] - 6.0, GATE[0] + 6.0, -41.5, -31.0, ZL - 0.1, ZL + 10.0)   # a block under the screw's head (M3x20)
    lid -= D.rod_z(8.3, Z1 - 1, ZL + 1, *O) + D.rod_z(5.8, Z1 - 1, ZL + 1, *P) + D.rod_z(1.7, Z1 - 1, ZL + 11.0, *GATE)
    return block, tub, lid


def arm_parts() -> list:
    """Arm A, everything new, at the zero pose: (name, solid, node, group, colour, grams or None if printed, checked)."""
    sq, half, g = SV, SENS["s"] / 2, GEAR
    base_block, tub, lid = base_parts()
    # ---- the motor on the lid, trailing back, and a strap over its can
    my0, my1 = P[1] - BO["nose"], P[1] - BO["nose"] + BO["len"]
    mx0, mx1 = P[0] - BO["w"] / 2, P[0] + BO["w"] / 2
    motor = box(mx0, mx1, my0, my0 + BO["box"], ZL, ZL + BO["t"])
    can = D.rod_y(BO["can_r"], my0 + BO["box"], my0 + BO["box"] + BO["can"], P[0], ZL + BO["t"] / 2)
    can += box(P[0] - 5.0, P[0] + 5.0, my0 + BO["box"] + BO["can"], my1, ZL + 4.5, ZL + BO["t"] - 4.5)
    shaft = D.rod_z(BO["shaft_r"], ZL - BO["shaft"], ZL, *P)
    ys = my0 + BO["box"] + 8.0
    strap = box(mx0 - 3.0, mx1 + 3.0, ys, ys + 8.0, ZL, ZL + BO["t"] + 3.0) - box(
        mx0 - 0.3, mx1 + 0.3, ys - 1, ys + 9.0, ZL - 1, ZL + BO["t"] + 0.3)
    # ---- gears
    pinion = gear_z(P, g["z1"], *ZUP, toward(P, CC)) + D.rod_z(5.5, ZUP[1], ZL, *P) + D.rod_z(3.0, ZB + 2.0, ZUP[0], *P)
    double = gear_z(CC, g["z2"], *ZUP, toward(CC, P) + math.pi / g["z2"], holes=5, hole_r=3.2, hole_at=9.5)
    double += gear_z(CC, g["z3"], ZLO[0], ZUP[0], toward(CC, O))
    out = gear_z(O, g["z4"], *ZLO, toward(O, CC) + math.pi / g["z4"], holes=6, hole_r=3.5, hole_at=13.5)
    out += D.rod_z(5.0, ZLO[1], Z1, *O) + D.rod_z(8.0, Z1, ZL + 0.3, *O)
    disc = D.rod_z(18.0, ZL + 0.3, ZDISC, *O)
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        disc -= D.rod_z(2.05, ZL, ZDISC + 1, O[0] + 12.0 * math.cos(a), O[1] + 12.0 * math.sin(a))
    out += disc
    magnet = D.rod_z(5.0, ZLO[0] - 0.4, ZLO[0] + 1.6, *O)
    sens = box(O[0] - half, O[0] + half, O[1] - half, O[1] + half, Z0 - 2.9, Z0 - 2.9 + SENS["t"])
    # ---- the arm, in its own frame
    top = ZS + sq["w"] / 2
    block = D.rod_z(21.5, ZDISC, top)                                 # a round turret with flat sides for the plates
    block -= box(17.25, 40.0, -40.0, 40.0, ZDISC - 1, top + 1) + box(-40.0, -17.25, -40.0, 40.0, ZDISC - 1, top + 1)
    block -= box(XE, 18.0, -11.6, 11.6, ZDISC + 5.5, top + 1)         # the servo's body
    block -= box(XE + sq["ear_at"], 18.0, -16.5, 16.5, ZDISC + 5.5, top + 1)   # its ears, and the way in
    assert block.volume < 0.8 * D.rod_z(21.5, ZDISC, top).volume, "the turret was not cut"
    sh_servo = servo_x(XE, 1, SHY, ZS, True)
    # upper arm: two dog-bone plates and a round tie tube
    upper = D.rod_x(5.0, EF[1][1], EF[0][0], SHY + 34.0, ZS)
    for xs in EF:
        upper += dogbone(SHY, EL, 11.0, 11.0, 7.5, xs)
    # forearm: one rounded bar between those plates, the elbow servo in its root (horn on the upper arm's plate), then
    # the palm with a cheek each side of the claw servo
    fore = dogbone(EL, YF - 10.0, 11.0, 7.5, 7.5, FB)
    fore -= box(XE, FB[1] + 1, EL - sq["axis"] - 0.2, EL + sq["l"] - sq["axis"] + 0.2, ZS - sq["w"] / 2 - 0.2, ZS + sq["w"] / 2 + 0.2)
    fore -= box(XE + sq["ear_at"], FB[1] + 1, EL - sq["axis"] - sq["ear"] - 0.3, EL + sq["l"] - sq["axis"] + sq["ear"] + 0.3,
                ZS - sq["w"] / 2 - 0.2, ZS + sq["w"] / 2 + 0.2)
    fore += box(-HALF_ARM, HALF_ARM, YF - 18.0, YF + 12.0, ZS - 2.5, ZS + 2.5)
    for xs in EF:
        fore += prism_yz(hull([((YF - 14.0, ZS), 2.5), ((YF - 5.0, ZS + 15.0), 12.0), ((YF + 8.0, ZS), 2.5)]), *xs)
    fore -= D.rod_z(3.2, ZS - 3.0, ZS + 3.0, FP, YF)                  # the claw servo's shaft goes down through the palm
    el_servo = servo_x(XE, 1, EL, ZS, False)
    cl_servo = servo_up(ZS + 2.5, FP, YF, True)
    return [
        ("gearbox tub", tub, "fix", G_BOX, C_BASE, None, True),
        ("gearbox lid with its tab and the motor's shelf", lid, "fix", G_LID, C_BASE, None, True),
        ("base block", base_block, "fix", G_BOX, C_BASE, None, True),
        ("motor strap", strap, "fix", G_BOX, C_BASE, None, True),
        ("angle sensor (white square board)", sens, "fix", G_SENS, C_SENS, SENS["g"], False),
        ("yellow gear motor", motor, "fix", G_BO, C_BO, BO["g"], True),
        ("yellow gear motor: can", can, "fix", G_BO, C_CAN, 0.0, True),
        ("yellow gear motor: shaft", shaft, "fix", G_BO, C_SHAFT, 0.0, False),
        ("gear on the motor, 12 teeth", pinion, "pin", G_GEAR, C_PIN, None, False),
        ("double gear, 30 + 12 teeth", double, "mid", G_GEAR, C_GEAR, None, False),
        ("output gear, 38 teeth, with the arm's disc", out, "turn", G_GEAR, C_GEAR, None, False),
        ("magnet", magnet, "turn", G_SENS, C_CAN, 1.0, False),
        ("shoulder turret", onto(block), "turn", G_ARM, C_ARM, None, True),
        ("shoulder servo", onto(sh_servo), "turn", G_SERVO, C_SERVO, SV["g"], True),
        ("upper arm", onto(upper), "up", G_ARM, C_ARM, None, True),
        ("elbow servo", onto(el_servo), "fore", G_SERVO, C_SERVO, SV["g"], True),
        ("forearm and palm", onto(fore), "fore", G_ARM, C_ARM, None, True),
        ("claw servo", onto(cl_servo), "fore", G_SERVO, C_SERVO, SV["g"], True),
        ("finger, inner", onto(finger(1)), "f_a", G_ARM, C_ARM, None, True),
        ("finger, outer", onto(finger(-1)), "f_b", G_ARM, C_ARM, None, True),
    ]


def chain(node):
    out = []
    while node is not None:
        out.append(node)
        node = NODES[node][0]
    return out


def link_of(node):
    """0 fixed, 1 turns with the base, 2 upper arm, 3 forearm and claw."""
    c = chain(node)
    return 3 if "fore" in c else 2 if "up" in c else 1 if "turn" in c else 0


def posed(part, node, pose):
    """A solid of arm A at a pose: dict of yaw, sh, el, cl in degrees."""
    for n in chain(node):
        _parent, (px, py, pz), axis, joint, k = NODES[n]
        if axis is None:
            continue
        a = k * pose[joint]
        rot = Rot(a, 0, 0) if axis == "x" else Rot(0, 0, a)
        part = Pos(px, py, pz) * rot * Pos(-px, -py, -pz) * part
    return part


def tip_at(yaw, sh, el):
    """Arm A's fingertips: (x, y, z)."""
    a, b = math.radians(sh), math.radians(sh + el)
    r = SHY + L1 * math.cos(a) + (L2 + FING) * math.cos(b)
    z = ZS + L1 * math.sin(a) + (L2 + FING) * math.sin(b) - 6.0 * math.cos(b)
    w = math.radians(yaw)
    return (O[0] + r * math.sin(w), O[1] - r * math.cos(w), z)


def pose_checks(arm, robot) -> list:
    """Every preset pose, both arms: the new parts against the robot, against the new parts nearer the base, and the
    floor. Arm B is arm A mirrored; the robot is not quite symmetric (the phone's clamp screw), so both are tested."""
    bad = []
    fixed = {n: p for n, p in robot.items() if not n.endswith(T.GUESS)}
    fixed_bb = {n: p.bounding_box() for n, p in fixed.items()}
    for name, yaw, sh, el, cl in PRESETS:
        pose = dict(yaw=yaw, sh=sh, el=el, cl=cl)
        at = [(n, posed(p, node, pose), link_of(node)) for n, p, node, _g, _c, _m, chk in arm if chk]
        pairs = 0
        for side, flip in (("A", False), ("B", True)):
            here = [(n, mirror(p, Plane.YZ) if flip else p, link) for n, p, link in at]
            bbs = [p.bounding_box() for _n, p, _l in here]
            for i, (n, p, link) in enumerate(here):
                if bbs[i].min.Z < 0.5:
                    bad.append(f"{name}, arm {side}: {n} is {-bbs[i].min.Z:.0f} mm below the floor")
                for m, q in fixed.items():
                    if R.near(bbs[i], fixed_bb[m], 0.3):
                        pairs += 1
                        v = R.overlap(p, q)
                        if v > 0.5:
                            bad.append(f"{name}, arm {side}: {n} passes through {m} ({v:.0f} mm3)")
                if flip:
                    continue
                for j, (m, q, other) in enumerate(here):
                    if other < link and R.near(bbs[i], bbs[j], 0.3):
                        pairs += 1
                        v = R.overlap(p, q)
                        if v > 0.5:
                            bad.append(f"{name}: {n} passes through {m} ({v:.0f} mm3)")
        t = tip_at(yaw, sh, el)
        print(f"pose '{name}' (base {yaw}, shoulder {sh}, elbow {el}, claw {cl}): {pairs} neighbouring pairs tested; "
              f"arm A's fingertips at x {t[0]:.0f}, y {t[1]:.0f}, {t[2]:.0f} mm above the floor")
    return bad


def vertical_clearance(arm, robot):
    """With the arm pointing straight ahead, every moving part keeps its x while the shoulder and elbow turn. So the
    arm swings up and down clear of the phone holder if its inner face is outside everything the holder has on that
    side. Returns, for arm A and arm B: (the arm's inner face, the holder's furthest point, what that point is)."""
    inner = min(p.bounding_box().min.X for _n, p, node, *_ in arm if link_of(node) >= 2)
    out = []
    for sign in (1, -1):
        worst = max(((sign * (p.bounding_box().max.X if sign > 0 else p.bounding_box().min.X), n)
                     for n, p in robot.items() if n in ("top deck", "clamp screw", "clamp pad", "phone")))
        out.append((inner, worst[0], worst[1]))
    return out


def masses(arm, robot):
    """Grams and centres (x, y, z): the robot (top_build's list) and arm A's new parts by link, at the zero pose."""
    known = {"motor": 90.0, "battery": 130.0, "phone": T.PH.mass, "core": 55.0, "floor": 8.0, "ESP32": 25.0,
             "1681309": 5.0, "R175193": 8.0, "L298N": 15.0}
    base = []
    for n, p in robot.items():
        first = n.split()[0]
        g = known.get(first)
        if g is None:
            if first in R.NEW or n == "top deck":
                g = R.printed_g(p)
            elif first == "link":
                g = p.volume / 1000 * 1.24
            elif first in ("sprocket", "rear", "front"):
                g = 3.0
            else:
                continue
        c = p.center()
        base.append((g, c.X, c.Y, c.Z))
    links = {0: [], 1: [], 2: [], 3: []}
    for _n, p, node, group, _c, g, _chk in arm:
        if g is None:
            g = p.volume / 1000 * 1.24 * 0.9 if group == G_GEAR else R.printed_g(p, walls=2 if group == G_ARM else 3)
        c = p.center()
        links[link_of(node)].append((g, c.X, c.Y, c.Z))
    return base, links


def floor_band():
    """How far in front of the turning axis the fingertips can touch the floor with the arm pointing forward."""
    best = (1e9, -1e9)
    for sh in range(LIMIT["sh"][0], 31):
        for el in range(-150, 1):
            _x, y, z = tip_at(0, sh, el)
            if abs(z - 5.0) < 2.0 and sh + el > -88:
                best = (min(best[0], O[1] - y), max(best[1], O[1] - y))
    return best


def numbers(arm, robot):
    base, links = masses(arm, robot)
    g_one = sum(g for items in links.values() for g, *_ in items)
    g_move = sum(g for k in (2, 3) for g, *_ in links[k])
    sh_y, el_y = O[1] - SHY, O[1] - EL
    hold = L1 + L2 + GRIP                                             # a held thing, from the shoulder
    sh0 = sum(g * (sh_y - y) for k in (2, 3) for g, _x, y, _z in links[k]) / 1e4      # kg cm about the shoulder, level
    el0 = sum(g * (el_y - y) for g, _x, y, _z in links[3]) / 1e4
    ok = SV["stall"] / 2                                              # plan on half of stall
    pay = min((ok - sh0) / (hold / 1e4), (ok - el0) / ((L2 + GRIP) / 1e4))
    # picking from the floor: upper arm about level, forearm hanging; the held thing is about L1 from the shoulder
    sh_pick = (sum(g * min(sh_y - y, L1 + 20.0) for k in (2, 3) for g, _x, y, _z in links[k])) / 1e4
    pay_pick = (ok - sh_pick) / ((L1 + 45.0) / 1e4)
    out_turns = BO["rpm"] / RATIO
    yaw_rated = BO["rated"] * RATIO * EFF
    opening = 2 * (FP - PAD_X * math.cos(math.radians(LIMIT["cl"][1])) + FING * math.sin(math.radians(LIMIT["cl"][1])))
    total = sum(g for g, *_ in base) + 2 * g_one
    load = 30.0
    track_front = min(p.bounding_box().min.Y for n, p in robot.items() if n.startswith("link"))
    axle_front = R.REAR[0]                                            # the idlers at the phone's end: it tips about these
    com_z = (sum(g * z for g, _x, _y, z in base) + 2 * sum(g * z for it in links.values() for g, _x, _y, z in it)) / total
    my = sum(g * y for g, _x, y, _z in base) + 2 * sum(g * y for it in links.values() for g, _x, y, _z in it) \
        + 2 * load * (sh_y - hold)
    com_y = my / (total + 2 * load)
    mx = sum(g * (sh_y - y) for k in (2, 3) for g, _x, y, _z in links[k]) + load * hold       # one arm out sideways
    com_x = mx / (total + load)
    band = floor_band()
    ahead = (track_front - (O[1] - band[0]), track_front - (O[1] - band[1]))
    ok6 = SV["stall6"] / 2
    pay6 = min((ok6 - sh0) / (hold / 1e4), (ok6 - el0) / ((L2 + GRIP) / 1e4))
    pick6 = (ok6 - sh_pick) / ((L1 + 45.0) / 1e4)
    x_in = tip_at(LIMIT["yaw"][0], 0, 0)[0]
    box_bb = arm[0][1].bounding_box()                                 # the tub: the gear box itself
    wide = max(O[0] + HALF_ARM, box_bb.max.X)
    gaps = vertical_clearance(arm, robot)
    chain_top = max(p.bounding_box().max.Z for n, p in robot.items() if n.startswith('link'))
    lash = 5.0 / RATIO + math.degrees(0.15 / (GEAR["m"] * GEAR["z2"] / 2)) / STEP2 + math.degrees(0.15 / (GEAR["m"] * GEAR["z4"] / 2))
    rows = [("One base gearbox (two of them)", ""),
            ("gears", f"{GEAR['z1']} teeth on the motor, a {GEAR['z2']} + {GEAR['z3']} double gear, {GEAR['z4']} under the disc: "
                      f"{RATIO:.1f} to 1"),
            ("tooth size / gear thickness", f"module {GEAR['m']:.0f} / {GEAR['w']:.0f} mm, printed flat"),
            ("box, without the motor", f"{box_bb.size.Y:.0f} long x {box_bb.size.X:.0f} wide x {ZL - ZB:.0f} mm tall"),
            ("with the motor on its lid", f"{BO['t'] + ZL - ZB:.0f} mm tall; the motor trails {P[1] - BO['nose'] + BO['len'] - box_bb.max.Y:.0f} mm "
                                          "behind the box"),
            ("gearbox's underside above the chain", f"{ZB - chain_top:.1f} mm: room for thicker track pads"),
            ("Straight up and down past the phone holder", ""),
            ("arm's inner face, both sides", f"{gaps[0][0]:.1f} mm from the robot's middle"),
            ("clamp side: the holder's furthest point", f"{gaps[0][1]:.1f} mm ({gaps[0][2]}): {gaps[0][0] - gaps[0][1]:.1f} mm to spare"),
            ("other side: the holder's furthest point", f"{gaps[1][1]:.1f} mm ({gaps[1][2]}): {gaps[1][0] - gaps[1][1]:.1f} mm to spare"),
            ("turning speed at the motor's full speed", f"about {out_turns * 6:.0f} deg a second (we will run it slower)"),
            ("turning force (from the listing's rated torque)", f"about {yaw_rated:.1f} kg cm, to be measured on the bench"),
            ("angle sensor reads the disc itself", "0.09 deg steps, after all the gears"),
            ("play at the disc, my estimate before tuning", f"about {lash:.1f} deg, most of it from the motor's own gearbox"),
            ("base turns", f"{-LIMIT['yaw'][0]} deg inwards to {LIMIT['yaw'][1]} deg outwards from straight ahead"),
            ("One arm", ""),
            ("shoulder to elbow / elbow to finger pivots / fingers", f"{L1:.0f} / {L2:.0f} / {FING:.0f} mm"),
            ("reach, shoulder to fingertips", f"{L1 + L2 + FING:.0f} mm"),
            ("shoulder above the ground", f"{ZS:.0f} mm"),
            ("claw opens to", f"about {opening:.0f} mm"),
            ("picks from the floor in front of the tracks", f"from {ahead[0]:.0f} to {ahead[1]:.0f} mm ahead of them"),
            ("the two claws, both turned fully inwards", f"{2 * x_in:.0f} mm apart at the fingertips" if x_in > 0 else
             "they reach the middle (each can work in front of the phone)"),
            ("one arm with its gearbox, motor and servos", f"about {g_one:.0f} g; the moving arm {g_move:.0f} g"),
            ("How strong (one servo per joint, on 5 V)", ""),
            ("load on the shoulder servo, arm level, empty", f"{sh0:.2f} of {SV['stall']:.1f} kg cm"),
            ("load on the elbow servo, forearm level, empty", f"{el0:.2f} of {SV['stall']:.1f} kg cm"),
            ("it can hold, arm straight out and level", f"about {max(0.0, pay):.0f} g on 5 V, {max(0.0, pay6):.0f} g on 6 V"),
            ("it can lift from the floor (forearm hanging down)", f"about {max(0.0, pay_pick):.0f} g on 5 V, {max(0.0, pick6):.0f} g on 6 V"),
            ("The robot with both arms", ""),
            ("weight", f"about {total:.0f} g (it is about {total - 2 * g_one:.0f} g today)"),
            ("width over the arms / over the tracks", f"{2 * wide:.0f} / {2 * R.PIN_OUT:.0f} mm"),
            ("centre of mass", f"{com_z:.0f} mm up"),
            (f"both arms straight ahead with {load:.0f} g each", f"centre of mass stays {com_y - axle_front:.0f} mm behind the front "
                                                               "idlers"),
            (f"one arm straight out sideways with {load:.0f} g", f"centre of mass {com_x:.0f} mm off centre; the track is at "
                                                               f"{S.TRACK_OUT:.0f} mm"),
            ("Sizes used", ""),
            ("yellow gear motor (maker's drawing of this type)", f"gearbox {BO['box']:.0f} x {BO['w']} x {BO['t']} mm, {BO['len']} long; shaft "
                                                                 f"{2 * BO['shaft_r']:.1f} mm with 3.7 mm flats, {BO['shaft']} mm out, "
                                                                 f"{BO['nose']} mm from the round end"),
            ("servo MG90S (listing sizes, not measured)", f"{SV['l']} x {SV['w']} x {SV['h']} mm, 32 mm over the ears, "
                                                          f"{SV['stall']} kg cm at 4.8 V"),
            ("angle sensor board (not measured)", f"{SENS['s']:.0f} x {SENS['s']:.0f} mm")]
    print(f"gear ratio {RATIO:.2f}; box {box_bb.size.Y:.0f} x {box_bb.size.X:.0f} x {ZL - ZB:.0f}; widest point x {wide:.1f} "
          f"(tracks {R.PIN_OUT}); play estimate {lash:.2f} deg")
    print(f"one arm {g_one:.0f} g, moving {g_move:.0f} g; shoulder {sh0:.2f} kg cm empty, elbow {el0:.2f} (stall {SV['stall']}); holds "
          f"{pay:.0f} g straight out, lifts {pay_pick:.0f} g from the floor (on 6 V: {pay6:.0f} and {pick6:.0f})")
    print(f"floor band: {ahead[0]:.0f} to {ahead[1]:.0f} mm ahead of the tracks; claws {2 * x_in:.0f} mm apart turned in")
    print(f"robot {total:.0f} g, centre of mass {com_z:.0f} mm up; arms ahead with {load:.0f} g each: {com_y - axle_front:.0f} mm behind "
          f"the front idlers; one arm sideways: {com_x:.0f} mm off centre")
    print(f"vertical clearance: arm's inner face at x {gaps[0][0]:.2f}; clamp side {gaps[0][2]} at {gaps[0][1]:.2f} "
          f"({gaps[0][0] - gaps[0][1]:.2f} to spare); other side {gaps[1][2]} at {gaps[1][1]:.2f} ({gaps[1][0] - gaps[1][1]:.2f} to spare); "
          f"gearbox {ZB - chain_top:.1f} mm above the chain")
    problems = []
    if min(g[0] - g[1] for g in gaps) < 1.5:
        problems.append("the arm's inner face does not clear the phone holder")
    if ZB - chain_top < 10.0:
        problems.append("the gearbox is less than 10 mm above the chain")
    if pay_pick < 15:
        problems.append(f"it lifts only {pay_pick:.0f} g from the floor")
    if com_y - axle_front < 25 or com_x > S.TRACK_OUT - 30:
        problems.append("the robot is close to tipping with the arms out")
    return rows, problems, dict(pay=pay, pay_pick=pay_pick, pay6=pay6, pick6=pick6, total=total, g_one=g_one)


# ---------------------------------------------------------------- the 3D page
HTML = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
html,body{margin:0;height:100%;font:13px/1.35 system-ui,sans-serif;background:#ece8e0;color:#222}
#view{position:fixed;left:0;top:0;right:390px;bottom:0}
#side{position:fixed;right:0;top:0;width:390px;bottom:0;overflow:auto;background:#fbfaf7;border-left:1px solid #ccc;
padding:10px 12px;box-sizing:border-box}
h2{font-size:15px;margin:12px 0 6px}table{border-collapse:collapse;width:100%}p{margin:6px 0}
td{padding:2px 4px;border-bottom:1px solid #eee;vertical-align:top}td.n{text-align:right}
tr.grp td{font-weight:600;background:#f1eee8}
#info{position:fixed;left:12px;top:10px;line-height:1.6;background:#fffe;padding:8px 10px;border-radius:6px;font-size:13px;
max-width:400px;max-height:calc(100% - 20px);overflow:auto;box-sizing:border-box}
#info b.t{font-size:14px}#grp label,.row{display:block}.row{white-space:nowrap}
.row span.l{display:inline-block;width:96px}.row input[type=range]{width:170px;vertical-align:middle}
.row span.v{display:inline-block;width:52px;text-align:right}
button{margin:2px 2px 2px 0;padding:3px 8px;font:inherit;cursor:pointer}button.on{background:#ffe08a}
#read{background:#f1eee8;border-radius:4px;padding:4px 6px;margin:4px 0}#read.bad{background:#ffd6d0}
.sw{display:inline-block;width:11px;height:11px;margin:0 5px 0 3px;border:1px solid #777;vertical-align:-1px}
.note{color:#7a4b00;background:#fff3cf;border-radius:4px;padding:5px 7px}
@media (max-width:900px){#view{right:0;bottom:42%}#side{left:0;top:58%;width:auto;border-left:0;border-top:1px solid #ccc}
#info{max-width:300px;max-height:56%;font-size:12px}.row input[type=range]{width:110px}}
</style></head><body><div id="view"></div>
<div id="info"><b class="t">__TITLE__</b><br>drag: turn &middot; wheel or pinch: zoom &middot; right-drag: move &middot; click a part to name it
<div id="msg" style="font-weight:600;min-height:1.4em"></div>
<div id="joints"></div>
<label class="row"><input id="both" type="checkbox" checked> move both arms together</label>
<div id="presets"></div>
<div id="read"></div>
<div id="grp"></div>
</div>
<div id="side"><p class="note"><b>Look-only concept.</b> It shows the idea and rough sizes, not a printable design. Bought
parts are drawn at typical listing sizes, not measured. Apart from the preset poses, this page does not stop parts passing
through each other.</p>
<h2>How it is built</h2>
<p><b style="color:#1f9e8f">Base, one each side.</b> A flat block sits on the motor bridge, held by the two motor-cap
screws on that side. The gearbox tub screws onto the block and overhangs the track with room to spare for thicker
track pads. The lid is level with the deck: it runs inwards as a tab through the opening at the foot of the phone
holder onto the battery box's screw. The deck's two side strips are cut off for this.</p>
<p><b>Clear of the phone holder.</b> Both arms stand far enough out that, pointing straight ahead, they swing straight
up and down past everything on the holder's walls: the ears, the clamp bump and the clamp screw's head.</p>
<p><b style="color:#b38f00">On the lid.</b> The yellow gear motor lies on it, shaft down into the tub. Beside it is the
round disc the arm bolts to (4 brass inserts).</p>
<p><b>Inside</b> (untick the lid): the <b style="color:#d6312b">red gear</b> on the motor turns a cream double gear, which
turns the big gear under the disc. Every gear is held at both ends. The red gear runs in its own two holes; the
motor's shaft only pushes it round, so the shaft's wobble does not reach the teeth. The white angle sensor lies in a
recess in the floor under the big gear.</p>
<p><b style="color:#7b61c9">Arm.</b> Three <b style="color:#2b6fd6">servos</b>: shoulder, elbow, claw. The upper arm is two
flat plates with round ends; the forearm is one rounded bar between them, so both joints are held on both sides. The
claw is two geared fingers that open sideways, flat to the ground, under the palm.</p>
<p><b>Printing.</b> No piece needs supports: block, tub (floor down), lid, gears, plates, palm and fingers all lie flat;
the turret prints upright.</p>
<h2>Numbers</h2><table id="keys"></table>
</div>
<script type="importmap">{"imports":{"three":"https://unpkg.com/three@0.160.0/build/three.module.js",
"three/addons/":"https://unpkg.com/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const DATA = __DATA__;
const $ = id => document.getElementById(id);
const view = $('view');
const r = new THREE.WebGLRenderer({antialias:true}); r.setPixelRatio(devicePixelRatio);
view.appendChild(r.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xece8e0);
const cam = new THREE.PerspectiveCamera(35, 1, 1, 5000); cam.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a8a, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.4); sun.position.set(300, -400, 500); scene.add(sun);
const ctl = new OrbitControls(cam, r.domElement);
const grid = new THREE.GridHelper(700, 35, 0xb9b2a4, 0xd6d0c4); grid.rotation.x = Math.PI / 2; scene.add(grid);
const AX = new THREE.Vector3(1, 0, 0), AZ = new THREE.Vector3(0, 0, 1);
const byId = {};
for (const n of DATA.nodes) { n.grp = new THREE.Group(); byId[n.id] = n; }
for (const n of DATA.nodes) (n.p ? byId[n.p].grp : scene).add(n.grp);
const objs = [];
for (const p of DATA.parts) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.t);
  g.computeVertexNormals();
  const see = p.o < 1;
  const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({color: p.c, roughness: 0.85, metalness: 0,
    side: THREE.DoubleSide, flatShading: true, transparent: see, opacity: p.o, depthWrite: !see}));
  m.userData = p;
  if (p.node) { const n = byId[p.node]; m.position.set(-n.o[0], -n.o[1], -n.o[2]); n.grp.add(m); } else scene.add(m);
  objs.push(m);
}
const tips = {};
for (const side of ['R', 'L']) { const n = byId['fore' + side], t = new THREE.Object3D(), s = side === 'R' ? 1 : -1;
  t.position.set(s * DATA.tip[0] - n.o[0], DATA.tip[1] - n.o[1], DATA.tip[2] - n.o[2]); n.grp.add(t); tips[side] = t; }
// joints: degrees; cur follows tgt smoothly so the gears can be seen turning
const J = ['yaw', 'sh', 'el', 'cl'], NAME = {yaw: 'turn the base', sh: 'shoulder', el: 'elbow', cl: 'claw'};
const cur = {}, tgt = {}, ui = {};
const joints = $('joints');
for (const side of ['R', 'L']) for (const j of J) {
  const k = j + side, [lo, hi] = DATA.limit[j]; cur[k] = tgt[k] = DATA.start[j];
  const row = document.createElement('div'); row.className = 'row'; row.dataset.side = side; row.dataset.j = j;
  row.innerHTML = `<span class="l"></span><input type="range" min="${lo}" max="${hi}" value="${DATA.start[j]}"><span class="v"></span>`;
  const inp = row.querySelector('input'); ui[k] = [inp, row.querySelector('.v')];
  inp.oninput = () => { stopDemo(); set(k, +inp.value); if ($('both').checked) set(j + (side === 'R' ? 'L' : 'R'), +inp.value); };
  joints.appendChild(row);
}
function set(k, v){ tgt[k] = v; ui[k][0].value = v; ui[k][1].textContent = Math.round(v) + '\\u00b0'; }
function both(){ const on = $('both').checked;
  for (const row of joints.children) { const left = row.dataset.side === 'L';
    row.style.display = on && left ? 'none' : '';
    row.querySelector('.l').textContent = (on ? '' : left ? 'B: ' : 'A: ') + NAME[row.dataset.j]; }
  if (on) for (const j of J) set(j + 'L', tgt[j + 'R']); }
$('both').onchange = both;
function pose(p){ for (const side of ['R', 'L']) { set('yaw' + side, p[1]); set('sh' + side, p[2]); set('el' + side, p[3]); set('cl' + side, p[4]); } }
let demo = null, step = 0;
function stopDemo(){ if (demo) { clearInterval(demo); demo = null; $('b_demo').classList.remove('on'); } }
for (const p of DATA.presets) { const b = document.createElement('button'); b.textContent = p[0];
  b.onclick = () => { stopDemo(); pose(p); }; $('presets').appendChild(b); }
{ const b = document.createElement('button'); b.id = 'b_demo'; b.textContent = 'play'; $('presets').appendChild(b);
  b.onclick = () => { if (demo) return stopDemo(); b.classList.add('on');
    const next = () => pose(DATA.presets[step++ % DATA.presets.length]); next(); demo = setInterval(next, 2600); }; }
function place(){
  for (const n of DATA.nodes) { const par = n.p ? byId[n.p] : null;
    n.grp.position.set(n.o[0] - (par ? par.o[0] : 0), n.o[1] - (par ? par.o[1] : 0), n.o[2] - (par ? par.o[2] : 0));
    if (n.a) n.grp.quaternion.setFromAxisAngle(n.a === 'x' ? AX : AZ, n.k * cur[n.j] * Math.PI / 180); } }
const v3 = new THREE.Vector3(), v4 = new THREE.Vector3();
function read(){
  const t = tips.R.getWorldPosition(v3), u = tips.L.getWorldPosition(v4), up = t.z - DATA.finger_half;
  const ahead = DATA.track_front - t.y, apart = t.distanceTo(u);
  const c = DATA.claw, a = cur.clR * Math.PI / 180, open = 2 * (c[0] - c[1] * Math.cos(a) + c[2] * Math.sin(a));
  const el = $('read'); el.className = up < 0 ? 'bad' : '';
  el.innerHTML = `arm A's fingertips: <b>${Math.abs(ahead / 10).toFixed(1)} cm ${ahead >= 0 ? 'in front of' : 'behind the front of'}</b> the tracks, ` +
    `<b>${up < 0 ? 'below the floor (cannot go there)' : (up / 10).toFixed(1) + ' cm above the floor'}</b><br>` +
    `the two claws are <b>${(apart / 10).toFixed(1)} cm</b> apart &middot; claw open: <b>${Math.max(0, open).toFixed(0)} mm</b><br>` +
    `the red gear on the motor turns <b>${DATA.ratio}</b> times for one turn of the base`; }
const grp = $('grp');
for (const g of DATA.groups) {
  const l = document.createElement('label'), b = document.createElement('input'); b.type = 'checkbox'; b.checked = true;
  b.onchange = () => { for (const o of objs) if (o.userData.g === g) o.visible = b.checked; };
  const sw = document.createElement('span'), first = DATA.parts.find(p => p.g === g); sw.className = 'sw';
  sw.style.background = first.c; l.append(b, sw, g); grp.appendChild(l); }
const box = new THREE.Box3(); objs.forEach(o => box.expandByObject(o));
const c = box.getCenter(new THREE.Vector3()), d = box.getSize(new THREE.Vector3()).length();
ctl.target.copy(c); cam.position.set(c.x + 0.8 * d, c.y - 1.05 * d, c.z + 0.5 * d); ctl.update();
function size(){ const w = view.clientWidth, h = view.clientHeight; r.setSize(w, h); cam.aspect = w / h; cam.updateProjectionMatrix(); }
addEventListener('resize', size); size();
both(); for (const k in tgt) set(k, tgt[k]);
(function loop(){ requestAnimationFrame(loop);
  for (const k in cur) { const e = tgt[k] - cur[k]; cur[k] = Math.abs(e) < 0.05 ? tgt[k] : cur[k] + e * 0.09; }
  place(); read(); r.render(scene, cam); })();
const keys = $('keys');
for (const [a, b] of DATA.keys) keys.insertAdjacentHTML('beforeend', b === '' ?
  `<tr class="grp"><td colspan="2">${a}</td></tr>` : `<tr><td>${a}</td><td class="n">${b}</td></tr>`);
let sel = null; const ray = new THREE.Raycaster(), mouse = new THREE.Vector2(); let down = null;
function pick(o){ if (sel) sel.material.emissive.setHex(0); sel = o;
  $('msg').textContent = o ? o.userData.n + (o.userData.s ? ': ' + o.userData.s + ' mm' : '') : '';
  if (o) o.material.emissive.setHex(0x664400); }
r.domElement.addEventListener('pointerdown', e => down = [e.clientX, e.clientY]);
r.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
  const b = r.domElement.getBoundingClientRect();
  mouse.set((e.clientX - b.left) / b.width * 2 - 1, -(e.clientY - b.top) / b.height * 2 + 1);
  ray.setFromCamera(mouse, cam); const hit = ray.intersectObjects(objs.filter(o => o.visible && o.userData.o >= 1))[0];
  pick(hit ? hit.object : null); });
</script></body></html>"""

# boards on the deck, for the pictures only: sizes and places are guesses
BOARDS = {"ESP32 (guess)": (-34.0, -6.0, -40.0, 23.0, 14.0), "L298N board (guess)": (-5.0, 35.0, -41.0, 2.0, 12.0),
          "L298N heat sink (guess)": (8.0, 31.0, -41.0, -31.5, 27.0), "1681309 (guess)": (8.0, 25.0, 24.0, 46.0, 6.0),
          "R175193 (guess)": (-20.0, -3.0, 44.0, 72.0, 5.0)}
BOARD_COL = {"ESP32": "#1e8f4e", "L298N": "#b03a2e", "1681309": "#1e8f4e", "R175193": "#2e8b57"}


def robot_parts() -> dict:
    """The robot as printed and fitted, without the optional face plate; the phone's clamp screw; boards as boxes."""
    parts = dict(T.as_built())
    deck = T.make_top()
    whole = deck.volume
    for sx in (-1, 1):                                                # the two side strips of the deck's plate, cut off
        deck -= box(*sorted((sx * DECK_CUT, sx * 90.0)), -70.0, 90.0, T.ZT - 0.5, T.ZD + 0.02)
    assert deck.volume < whole - 3000, "the deck's side strips were not cut"
    parts["top deck"] = deck
    parts["clamp pad"] = T.make_pad()
    parts.update({n: p for n, p in T.top_bought().items() if not n.endswith(T.GUESS)})
    tip = T.PH.w / 2 - T.TOP["side"] + T.TOP["pad"][2]                # the M3x20 that clamps the phone, phone clamped
    parts["clamp screw"] = D.rod_x(1.45, tip, tip + 20.0, T.YP, T.ZCL) + D.rod_x(3.5, tip + 20.0, tip + 23.2, T.YP, T.ZCL)
    for name, (x0, x1, y0, y1, h) in BOARDS.items():
        parts[name] = box(x0, x1, y0, y1, T.ZD, T.ZD + h)
    return parts


def robot_colour(name):
    return BOARD_COL.get(name.split()[0]) or T.colour_of(name)


def page(arm, robot, rows):
    out = []
    merged = {}
    for name, p in robot.items():
        if name == "usb drop":
            continue
        key = f"chain {name.split()[1]}" if name.startswith("link") else name
        merged.setdefault(key, []).append((name, p))
    for key, items in merged.items():
        v, t = V.merge([V.mesh(p, 0.4 if key.startswith("chain") else 0.25) for _n, p in items])
        out.append(dict(n=key, g=G_ROBOT, c=robot_colour(items[0][0]), o=1, node=None, s="", v=v, t=t))
    nodes = []
    for side, s in (("R", 1), ("L", -1)):
        for nid, (parent, (px, py, pz), axis, joint, k) in NODES.items():
            nodes.append(dict(id=nid + side, p=parent + side if parent else None, o=[s * px, py, pz], a=axis,
                              j=joint + side if joint else None, k=k * (s if axis == "z" else 1)))
        for name, p, node, group, colour, _g, _chk in arm:
            v, t = V.mesh(p, 0.15)
            bb = p.bounding_box()
            if s < 0:
                v = [-c if i % 3 == 0 else c for i, c in enumerate(v)]
                t = [t[i + j] for i in range(0, len(t), 3) for j in (0, 2, 1)]
            out.append(dict(n=f"arm {'A' if s > 0 else 'B'}: {name}", g=group, c=colour, o=0.3 if group == G_LID else 1,
                            node=node + side, s=f"{bb.size.Y:.0f} x {bb.size.X:.0f} x {bb.size.Z:.0f}", v=v, t=t))
    out.sort(key=lambda q: GROUPS.index(q["g"]))
    first = PRESETS[0]
    data = dict(parts=out, nodes=nodes, keys=rows, groups=GROUPS, tip=TIP, limit=LIMIT, ratio=round(RATIO, 1),
                start=dict(yaw=first[1], sh=first[2], el=first[3], cl=first[4]), presets=PRESETS,
                track_front=min(p.bounding_box().min.Y for n, p in robot.items() if n.startswith("link")),
                finger_half=(ZFING[1] - ZFING[0]) / 2, claw=[FP, PAD_X, FING])
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "arm_3d.html"
    title = "Rover arms: look-only concept 4 (clear of the phone holder, raised above the tracks)"
    path.write_text(HTML.replace("__DATA__", json.dumps(data, separators=(",", ":"))).replace("__TITLE__", title),
                    encoding="utf-8")
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB)")
    return path


# ---------------------------------------------------------------- the picture
PIC_COL = dict(T.COL, base=C_BASE, arm=C_ARM, gear=C_GEAR, pinion=C_PIN, bo=C_BO, can=C_CAN, sens=C_SENS, servo=C_SERVO,
               ESP32="#1e8f4e", L298N="#b03a2e")
PIC_KEY = {C_BASE: "base", C_ARM: "arm", C_GEAR: "gear", C_PIN: "pinion", C_BO: "bo", C_CAN: "can", C_SHAFT: "can",
           C_SENS: "sens", C_SERVO: "servo"}


def arm_meshes(arm, pose, both=True, keep=None):
    out = {}
    for name, p, node, group, colour, _m, _chk in arm:
        if keep is not None and not keep(name, group, node):
            continue
        at = posed(p, node, pose)
        out[f"{PIC_KEY[colour]} A {name}"] = C.tessellate(at)
        if both:
            out[f"{PIC_KEY[colour]} B {name}"] = C.tessellate(mirror(at, Plane.YZ))
    return out


def pictures(arm, robot, info):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    alias = {"top deck": "top"}
    body = {}
    for n, p in robot.items():
        if n == "usb drop":
            continue
        key = alias.get(n, n)
        body[f"{key} {n}" if key != n else n] = C.tessellate(p)

    def scene(preset):
        _name, yaw, sh, el, cl = preset
        return dict(body, **arm_meshes(arm, dict(yaw=yaw, sh=sh, el=el, cl=cl)))
    zero = dict(yaw=0, sh=0, el=0, cl=0)
    claw = arm_meshes(arm, dict(yaw=0, sh=0, el=0, cl=30), both=False, keep=lambda n, g, node: link_of(node) == 3)
    box_open = arm_meshes(arm, zero, both=False, keep=lambda n, g, node: g not in (G_LID, G_ARM, G_SERVO, G_BO))
    blk, tub, lid = base_parts()
    lb, tb, kb = lid.bounding_box(), tub.bounding_box(), blk.bounding_box()
    bed = {"base tub": C.tessellate(Pos(0, 0, -tb.min.Z) * tub),
           "base lid": C.tessellate(Pos(tb.max.X - lb.min.X + 8.0, 0, -lb.min.Z) * lid),
           "base block": C.tessellate(Pos(tb.min.X - kb.max.X - 8.0, 0, -kb.min.Z) * blk)}
    fig, axes = plt.subplots(2, 3, figsize=(24, 16), facecolor="#f4f1ea")
    views = ((scene(PRESETS[0]), (0.9, -1.4, 0.6), "both arms straight ahead (the deck's side strips are cut off)"),
             (scene(PRESETS[1]), (1.0, 0.0001, 0.08), "picking from the floor in front of the tracks (side view)"),
             (scene(PRESETS[4]), (0.0001, -1.0, 0.12), "both arms straight up, seen from the front: they pass outside the ears,\nthe "
                                                   "clamp bump and the clamp screw (the yellow dot beside the phone holder)"),
             (claw, (0.75, -1.0, 0.8), "forearm and claw: two geared fingers open sideways, flat to the ground,\nunder the "
                                     "palm; the claw's servo (blue) stands between two cheeks"),
             (box_open, (0.75, -0.6, 1.0), "one base, lid and motor lifted off: the block takes the two\nmotor-cap screws, the tub "
                                           "screws onto the block"),
             (bed, (0.8, -1.0, 0.9), "the base as it prints, no supports: block, tub (floor down),\nlid with its tab and the "
                                     "motor's shelf"))
    for ax, (what, eye, title) in zip(axes.flat, views):
        C.draw(ax, what, eye, PIC_COL)
        ax.set_title(title, fontsize=15)
    fig.suptitle("LOOK-ONLY CONCEPT 4: clear of the phone holder, raised above the tracks. Teal = base gearbox, purple = arm, blue = servos, "
                 "yellow = gear motor", fontsize=17)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    target = OUT / "arm_concept.png"
    fig.savefig(target, dpi=70, facecolor=fig.get_facecolor())
    print("picture:", target)
    return target


def main():
    robot = robot_parts()
    arm = arm_parts()
    print(f"turning axis {O}, double gear ({CC[0]:.1f}, {CC[1]:.1f}), motor shaft {P}; shoulder {ZS:.1f} mm up")
    bad = []
    for name, p, _node, _g, _c, _m, _chk in arm:
        if not p.is_valid or p.volume < 1.0:
            bad.append(f"{name} is not a sound solid")
    if "--no-checks" not in sys.argv:
        bad += pose_checks(arm, robot)
    rows, more, info = numbers(arm, robot)
    bad += more
    page(arm, robot, rows)
    if "--no-pictures" not in sys.argv:
        pictures(arm, robot, info)
    for b in bad:
        print("PROBLEM:", b)
    print("ARM CONCEPT: PASS" if not bad else f"ARM CONCEPT: {len(bad)} PROBLEMS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
