"""Printable base gearbox for ONE rover arm (arm A, the +x side). The layout (where the three axes sit, the heights)
comes from the look-only concept in arm_concept.py; every part here is drawn to be printed and bolted together.

What changed against the concept, all asked for by the user on 2026-12-05:
- real gear teeth (involute, module 1, 20 deg; the two 12-tooth gears shifted +0.4 so they are not undercut);
- the output is two parts: the 38-tooth gear with its shaft (prints gear down), and the arm's disc, which goes on a
  flat-sided end of that shaft above the lid and is clamped by one M3x6 into a brass insert in the shaft's end;
- the disc has three insert holes for the arm, not four;
- nothing overhangs: the double gear and the motor's gear print upside down, the disc prints top down;
- no tall bump on the lid's tab: the deck's own M3x6 sits in a pocket that leaves 1 mm under its head. If that short
  screw does not reach the battery box's insert, print make_sleeve() and use an M3x20 through it;
- the base block is an open frame; the lid's shelf stops where the motor's gearbox stops;
- the encoder magnet goes in the underside of the output gear. Gearbox 1's gear was printed with a rectangular
  pocket (drawn for two 5 x 2 mm discs, from the old parts list); the user's magnet is ONE disc that came with the
  sensor, about 4 mm across and 2 thick (see MAGNET). So a small push-in mount fills that pocket and holds the
  disc on the axis; the next gear gets a round pocket in the middle instead (ROTOR_POCKET = "round"). Also a
  recess with two slots in the floor for the angle sensor board (pins down, as BALANCER_PARTS.md describes it);
- the motor is held by a strap whose two M3x20 also hold the lid down.

NOT MEASURED on the user's own parts (the sizes are from a maker's drawing or a shop listing): the motor shaft
(5.4 mm round, 3.7 across the flats, 8.7-9.3 long) and its 4 mm nub, the sensor board (23 mm square) and where its
pin strips sit. The user asked for one plate with just the parts of one gearbox, so there are no spare sizes on it:
the fits below are single, middle values.

    uv run python cad/arm_gearbox.py     # gearbox 1, as printed: checks, then out/arm_gearbox/ (stl/, the plate, pictures)
    uv run python cad/arm_gearbox.py 2   # gearbox 2: out/arm_gearbox_2/

Gearbox 2 is the mirror image, for the robot's LEFT side (arm B), with what the first one's bench run on 2026-12-05
asked for: a ring on the floor that holds the output gear's lower end (the sensor read about 2 deg of free play at the
disc on gearbox 1, whose gear is held in the lid only), a closer double gear, and a round pocket for the magnet.
"""
import math
import sys

from build123d import Axis, Cone, Mesher, Plane, Polygon, Pos, Rot, export_stl, mirror, revolve

import arm_concept as A
import overhangs as OH

T, R, S, D, C = A.T, A.R, A.S, A.D, A.C
box, plan, hull = A.box, A.plan, A.hull
OUT = R.ROOT / "out" / "arm_gearbox"
O, P, CC, GATE, CAPS = A.O, A.P, A.CC, A.GATE, A.CAPS
ZC, ZB, Z0, Z1, ZL = R.ZC, A.ZB, A.Z0, A.Z1, A.ZL            # 62 bridge top, 73 tub underside, 78.5 floor, 95, 98 lid top
LO, UP = A.ZLO, A.ZUP                                        # the two gear levels: 79..86.5 and 87..94.5
BO, SENS = A.BO, A.SENS

# ---------------------------------------------------------------- gears
M, ALPHA = 1.0, math.radians(20.0)
FLANK = 0.06                    # each tooth flank is thinned by this (mm along the pitch circle): room for print swell
Z_PIN, Z_BIG, Z_SMALL, Z_OUT = 12, 30, 12, 38
X12, XW, CUT12 = 0.4, -0.4, 0.15   # profile shift of the 12-tooth gears and of the wheels; 12-tooth tips shortened
RATIO = Z_BIG / Z_PIN * Z_OUT / Z_SMALL


def inv(a):
    return math.tan(a) - a


def gear_radii(z, x, cut=0.0):
    r = M * z / 2
    return r, r * math.cos(ALPHA), r + M * (1 + x) - cut, r - M * (1.25 - x)     # pitch, base, tip, root


def gear_pts(z, x, cut=0.0, n=7, flank=FLANK):
    """Outline of an involute gear, a tooth centred on angle 0. Below the base circle the flank is a straight radius."""
    r, rb, ra, rf = gear_radii(z, x, cut)
    s = M * (math.pi / 2 + 2 * x * math.tan(ALPHA)) - 2 * flank             # tooth thickness on the pitch circle

    def half(rr):
        return s / (2 * r) + inv(ALPHA) - (inv(math.acos(rb / rr)) if rr > rb else 0.0)
    assert half(ra) > 0.02 / ra, f"{z} teeth: the tooth comes to a point"
    radii = ([rf] if rf < rb else []) + [max(rb, rf) + (ra - max(rb, rf)) * k / (n - 1) for k in range(n)]
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        side = [(rr, half(rr)) for rr in radii]
        pts += [(rr * math.cos(c - h), rr * math.sin(c - h)) for rr, h in side]
        pts += [(rr * math.cos(c + h), rr * math.sin(c + h)) for rr, h in reversed(side)]
        mid = c + math.pi / z
        pts.append((rf * math.cos(mid), rf * math.sin(mid)))
    return pts


def turned(pts, c, phase):
    ca, sa = math.cos(phase), math.sin(phase)
    return [(c[0] + x * ca - y * sa, c[1] + x * sa + y * ca) for x, y in pts]


def gear(c, z, x, cut, z0, z1, phase, flank=FLANK, bed=None):
    """`bed` names the end that lies on the bed ("low" or "high"): its first 0.4 mm is drawn 0.1 thinner per flank and
    0.15 shorter, because the first layers spread on the bed and would make the teeth bind there."""
    if bed is None:
        return plan(turned(gear_pts(z, x, cut, flank=flank), c, phase), z0, z1)
    a, b = (z0, z0 + 0.4) if bed == "low" else (z1 - 0.4, z1)
    main = plan(turned(gear_pts(z, x, cut, flank=flank), c, phase), *((b - 0.01, z1) if bed == "low" else (z0, a + 0.01)))
    return main + plan(turned(gear_pts(z, x, cut + 0.15, flank=flank + 0.1), c, phase), a, b)


def toward(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


PH_PIN = toward(P, CC)                                   # a tooth of the motor's gear points at the double gear
PH_BIG = toward(CC, P) + math.pi / Z_BIG                 # a gap of the big wheel faces it
PH_SMALL = toward(CC, O)
PH_OUT = toward(O, CC) + math.pi / Z_OUT
R_PIN, R_BIG, R_OUT = gear_radii(Z_PIN, X12, CUT12), gear_radii(Z_BIG, XW), gear_radii(Z_OUT, XW)
assert abs(math.dist(P, CC) - M * (Z_PIN + Z_BIG) / 2) < 0.01 and abs(math.dist(O, CC) - M * (Z_SMALL + Z_OUT) / 2) < 0.01

# ---------------------------------------------------------------- sizes
WALL = 2.5
ROOM = [(O, R_OUT[2] + 1.0), (CC, R_BIG[2] + 1.0), (P, R_PIN[2] + 1.25)]          # inside of the tub
SHELL = [(c, r + WALL) for c, r in ROOM]
INS_R, INS_DEPTH = 2.05, 5.7                             # brass insert pocket (4.1 mm wide, 5.5 deep + a little)
CLEAR_R, HEAD_R, HEAD_H = 1.7, 3.9, 3.2                  # M3 clearance hole; room for a screw head; head height
TURN = 0.25                                              # per side, where plastic turns on plastic
BOSS_R = 4.3
LID_SCREWS = [(O[0] + 25.3 * math.cos(math.radians(a)), O[1] + 25.3 * math.sin(math.radians(a))) for a in (-50, 50)]
STRAP_Y, STRAP_W, STRAP_SCREW = 10.0, 10.0, 18.5         # strap's middle (y), width, screws this far from the motor axis
STRAP_SCREWS = [(P[0] - STRAP_SCREW, STRAP_Y), (P[0] + STRAP_SCREW, STRAP_Y)]
STRAP_FOOT = 12.5                                        # an M3x20 through this and the 3 mm lid leaves 4.5 in the insert
BOSSES = [(LID_SCREWS[0], O), (LID_SCREWS[1], O), (STRAP_SCREWS[0], CC), (STRAP_SCREWS[1], P)]   # boss, the room it joins
BLOCK = (40.0, 68.0, -52.0, -8.0)
BLOCK_WIN = (46.0, 62.0, -39.0, -21.0)                   # the open middle of the block
BLOCK_SCREWS = ((45.0, -46.0), (45.0, -16.0))            # tub onto block, M3x6 into inserts in the block
FOOT_T = 2.4                                             # left under each motor-cap screw's head (M3x20, 4 mm of thread)
MOTOR_HALF = BO["w"] / 2
MY0 = P[1] - BO["nose"]                                  # the motor's round end; its gearbox runs back 37 mm from here
HUB_R, JOURNAL_R, FLAT = 8.5, 6.5, 4.75                  # output shaft: hub under the lid, journal in the lid, flats
HUB_TOP = Z1 - 0.1                                       # the hub's top runs 0.1 under the lid
TENON = (ZL - 0.2, ZL + 4.6)                             # the flat-sided end: from just inside the lid's hole to 102.6
DISC_R, DISC_FLOOR = 18.0, 1.65                          # the disc's floor over the shaft's end: an M3x6 leaves 4.35
DISC_TOP = TENON[1] + DISC_FLOOR
DISC_FIT, DISC_PLAY = 0.12, 0.20                         # clearance per side on the shaft's end; up-and-down play
ARM_HOLES = [(O[0] + 12.0 * math.cos(math.radians(a)), O[1] + 12.0 * math.sin(math.radians(a))) for a in (90, 210, 330)]
PINION_FIT = 0.15                                        # clearance per side on the motor's shaft
PIN_HUB_R, PIN_HUB_TOP, STUB_R, STUB_END = 5.5, ZL - 1.0, 3.0, ZB + 2.3   # hub 1 mm under the motor: room for a rim
SOCKET_DEPTH = 9.0                                       # to 10 mm under the motor's face; its shaft is 8.7 to 9.3 long
POST_R = 3.0
BIG_TOP = UP[1] + 0.3                                    # the big wheel is 0.3 thicker: 0.3 of play under the lid
REC = SENS["s"] / 2 + 0.5                                # the sensor board's recess, half its side
REC_Z = ZB + 2.5                                         # the board lies on this
PIN_SLOT = (6.0, REC, 8.5)                               # pin strips: from, to (distance from the axis), half length
MAG = (5.25, 2.7, 2.1)                                   # the rectangular pocket in gearbox 1's printed gear: half
#                                                          length, half width, depth. PRINTED: do not change
MAGNET = (2.0, 2.0)                                      # the user's magnet: radius, thickness. Taken from the fit,
#                                                          not from a ruler: on 2026-12-05 it went "perfectly" into the
#                                                          mount whose hole is drawn 4.2 mm wide (a 3.2 hole was far
#                                                          too small; they had said 3 x 1.5, then "around 3.5 x 2")
MOUNT_HOLE = 4.2                                         # the mount's hole as drawn: THE SIZE THAT FITTED, printed
MAG_HOLE = (MOUNT_HOLE / 2, 2.0)                         # the next gear's round pocket: the same hole, 2 mm deep
ROTOR_POCKET = "pair"                                    # "pair" = as printed for gearbox 1; "round" from gearbox 2 on
GEARBOX, MIRROR, RING, DOUBLE = 1, False, False, {}      # which gearbox is being built: set by configure()
RING_R, RING_H, RING_FIT = (13.5, 15.5), 2.2, 0.20       # the floor ring: inner and outer radius, height of its straight
#                                                          sides, clearance per side in the gear's groove. Four pieces,
#                                                          clear of the sensor
RING_TOP = (0.8, 0.4)                                    # above the straight sides the ring comes to a ridge, like the
#                                                          groove's roof (the user asked for a pointed top): this much
#                                                          higher, and this wide at the very top
RING_HALF = 24.0                                         # each piece runs this many degrees either side of its middle
GROOVE = 1.9                                             # the groove's straight depth; above that a 45 deg roof
MOUNT = dict(half=(4.85, 2.3), t=2.4, depth=2.0, rib=0.5, rib_w=0.9, rib_h=1.4)   # push-in mount for the printed pocket
TAB = (GATE[0] - 6.0, 66.0, -41.5, -31.0)
TAB_SEAT = 1.0                                           # left under the tab screw's head
SLEEVE = (3.4, 1.8, 11.5)                                # the spare sleeve for an M3x20 in the tab: outer r, hole r, height


def dd(r, f, z0, z1, c):
    """A round bar with two flats (f from the axis, facing +-y)."""
    bar = D.rod_z(r, z0, z1, *c)
    whole = bar.volume
    bar -= box(c[0] - r - 1, c[0] + r + 1, c[1] + f, c[1] + r + 1, z0 - 1, z1 + 1)
    bar -= box(c[0] - r - 1, c[0] + r + 1, c[1] - r - 1, c[1] - f, z0 - 1, z1 + 1)
    assert bar.volume < whole * 0.97, "the flats were not cut"
    return bar


def ccw(pts):
    """Anticlockwise, so that plan() extrudes upwards (a clockwise outline goes down)."""
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    return pts if area > 0 else pts[::-1]


def cut(part, tool, least, what):
    """Subtract and prove it happened: a cut can fail silently and hand back the uncut solid."""
    out = part - tool
    assert part.volume - out.volume >= least, f"{what}: the cut took {part.volume - out.volume:.1f} mm3, expected {least}"
    return out


# ---------------------------------------------------------------- printed parts, where they sit on the robot
def make_block():
    """Base block: an open frame on the motor bridge. The two motor-cap screws go through its floor, heads let in."""
    x0, x1, y0, y1 = BLOCK
    b = box(x0, x1, y0, y1, ZC, ZB)
    b = cut(b, box(*BLOCK_WIN, ZC - 1, ZB + 1), 3000, "block window")
    for c in CAPS:
        b = cut(b, D.rod_z(HEAD_R, ZC + FOOT_T, ZB + 1, *c) + D.rod_z(CLEAR_R, ZC - 1, ZC + FOOT_T + 1, *c), 400, "cap screw")
    for c in BLOCK_SCREWS:
        b = cut(b, D.rod_z(INS_R, ZB - INS_DEPTH, ZB + 1, *c), 70, "block insert")
    return b


def boss_web(z0, z1):
    out = None
    for b, room in BOSSES:
        r = dict(SHELL)[room]
        w = plan(hull([(b, BOSS_R), (room, r)]), z0, z1)
        out = w if out is None else out + w
    return out


def configure(n):
    """Gearbox 1 is as printed. Gearbox 2 is its mirror image with the floor ring, the closer double gear and the round
    magnet pocket. Everything is built in gearbox 1's place (the robot's right side) and mirrored at the end."""
    global GEARBOX, MIRROR, RING, DOUBLE, ROTOR_POCKET, OUT
    GEARBOX = n
    if n == 2:
        MIRROR, RING, DOUBLE, ROTOR_POCKET = True, True, dict(TIGHT), "round"
        OUT = R.ROOT / "out" / "arm_gearbox_2"


def ring_pads():
    """Four pieces of a low ring on the floor round the sensor board, one beside each of its sides. The output gear's
    groove sits over them, so the gear's lower end cannot move sideways. Straight sides guide the gear; above them
    each piece narrows at 45 deg to a ridge, the same shape as the groove's roof, which leads the gear on."""
    (a, b), (rise, flat), mid = RING_R, RING_TOP, sum(RING_R) / 2
    assert abs((b - a) / 2 - flat / 2 - rise) < 1e-6, "the ridge's slopes are not 45 deg"
    prof = [(a, Z0 - 0.1), (b, Z0 - 0.1), (b, Z0 + RING_H), (mid + flat / 2, Z0 + RING_H + rise), (mid - flat / 2, Z0 + RING_H + rise),
            (a, Z0 + RING_H)]
    piece = revolve(Plane.XZ * Polygon(*prof, align=None), Axis.Z, 2 * RING_HALF)       # from angle 0 to 48 deg
    out = None
    for k in range(4):
        for ang in (90 * k - RING_HALF, 90 * k + RING_HALF):
            for r in RING_R:
                x, y = r * math.cos(math.radians(ang)), r * math.sin(math.radians(ang))
                assert max(abs(x), abs(y)) > REC + 0.2, "a ring piece stands in the sensor's recess"
        pad = Pos(O[0], O[1], 0) * Rot(0, 0, 90 * k - RING_HALF) * piece
        out = pad if out is None else out + pad
    bb = out.bounding_box()
    assert abs(bb.max.Z - (Z0 + RING_H + rise)) < 0.01 and abs(bb.size.X - 2 * b) < 0.05, "the ring pieces are not where they should be"
    return out


def ring_groove():
    """What is cut from the output gear's underside for the ring: a groove with a 45 deg roof (so it prints without a
    flat ceiling), its mouth 0.15 wider each side for the first 0.4 mm (the first layers spread on the bed)."""
    z, a, b = LO[0], RING_R[0] - RING_FIT, RING_R[1] + RING_FIT
    pts = [(a - 0.15, z - 1), (b + 0.15, z - 1), (b + 0.15, z + 0.4), (b, z + 0.4), (b, z + GROOVE), ((a + b) / 2, z + GROOVE + (b - a) / 2),
           (a, z + GROOVE), (a, z + 0.4), (a - 0.15, z + 0.4)]
    return Pos(O[0], O[1], 0) * revolve(Plane.XZ * Polygon(*pts, align=None), Axis.Z)


def make_tub():
    """Gearbox tub: floor, wall, the double gear's post, four screw columns; the sensor board's recess in the floor."""
    x0, x1, y0, y1 = BLOCK
    foot = [((x0 + 4.0, y0 + 4.0), 4.0), ((x0 + 4.0, y1 - 4.0), 4.0), ((x1 - 4.0, y0 + 4.0), 4.0), SHELL[0], SHELL[1]]
    tub = plan(hull(foot), ZB, Z0) + plan(hull(SHELL), ZB, Z1) + boss_web(ZB, Z1)
    tub = cut(tub, plan(hull(ROOM), Z0, Z1 + 1), 20000, "tub room")
    for b, _room in BOSSES:                                              # columns go back in whole, then their inserts
        tub += D.rod_z(BOSS_R, ZB, Z1, *b)
    for b, _room in BOSSES:
        tub = cut(tub, D.rod_z(INS_R, Z1 - INS_DEPTH, Z1 + 1, *b), 70, "tub insert")
    tub += D.rod_z(POST_R, Z0 - 0.1, ZL, *CC) + D.rod_z(5.5, Z0 - 0.1, Z0 + 0.4, *CC)   # post, and a ring the gear rides on
    tub = cut(tub, D.rod_z(STUB_R + TURN, ZB + 2.0, Z0 + 1, *P), 100, "pinion's lower bearing")
    for c in BLOCK_SCREWS:
        tub = cut(tub, D.rod_z(HEAD_R, ZB + 2.5, Z0 + 1, *c) + D.rod_z(CLEAR_R, ZB - 1, ZB + 3.0, *c), 150, "tub screw")
    tub = cut(tub, box(O[0] - REC, O[0] + REC, O[1] - REC, O[1] + REC, REC_Z, Z0 + 1), 1700, "sensor recess")
    a, b, half = PIN_SLOT
    for s in (-1, 1):
        tub = cut(tub, box(O[0] - half, O[0] + half, O[1] + s * a, O[1] + s * b, ZB - 1, REC_Z + 1), 180, "pin slot")
    if RING:
        before = tub.volume
        tub += ring_pads()
        assert tub.volume - before > 150, "the floor ring was not added"
    return tub


def make_lid():
    """Lid: a flat 3 mm plate. Bearings for the output shaft, the motor's gear and the post; the motor lies on it; a
    tab runs in through the gusset's opening onto the battery box's screw point."""
    lid = plan(hull(SHELL), Z1, ZL) + boss_web(Z1, ZL)
    lid += box(P[0] - MOTOR_HALF - 1.0, P[0] + MOTOR_HALF + 1.0, P[1], MY0 + BO["box"], Z1, ZL)          # under the motor
    lid += box(P[0] - 23.0, P[0] + 23.0, STRAP_Y - STRAP_W / 2 - 0.5, STRAP_Y + STRAP_W / 2 + 0.5, Z1, ZL)  # strap's feet
    lid += box(*TAB, Z1, ZL)
    lid = cut(lid, D.rod_z(JOURNAL_R + 0.2, Z1 - 1, ZL + 1, *O), 400, "output bearing")
    lid = cut(lid, D.rod_z(PIN_HUB_R + TURN, Z1 - 1, ZL + 1, *P), 300, "pinion bearing")
    lid = cut(lid, D.rod_z(POST_R + 0.15, Z1 - 1, ZL + 1, *CC), 90, "post hole")
    ny = P[1] + BO["nub"]
    lid = cut(lid, box(P[0] - 2.5, P[0] + 2.5, ny - 3.0, ny + 3.0, Z1 - 1, ZL + 1), 85, "nub slot")
    for c in LID_SCREWS + STRAP_SCREWS:
        lid = cut(lid, D.rod_z(CLEAR_R, Z1 - 1, ZL + 1, *c), 25, "lid screw")
    lid = cut(lid, D.rod_z(HEAD_R, Z1 + TAB_SEAT, ZL + 1, *GATE) + D.rod_z(CLEAR_R + 0.1, Z1 - 1, ZL, *GATE), 100, "tab screw")
    return lid


def make_rotor(pocket=None):
    """Output gear with its shaft, one piece: 38 teeth, a hub up to the lid, the journal in the lid, a flat-sided end
    for the disc with an insert in it. Underneath, the magnet's pocket: rectangular and roofed as printed for
    gearbox 1 ("pair"), or a round hole on the axis for the single disc ("round")."""
    pocket = pocket or ROTOR_POCKET
    g = gear(O, Z_OUT, XW, 0.0, LO[0], LO[1], PH_OUT, bed="low")
    g += D.rod_z(HUB_R, LO[1] - 0.01, HUB_TOP, *O) + D.rod_z(JOURNAL_R, HUB_TOP - 0.01, TENON[0], *O)
    g += dd(JOURNAL_R, FLAT, TENON[0] - 0.01, TENON[1], O)
    ml, mw, md = MAG
    room = box(O[0] - ml, O[0] + ml, O[1] - mw, O[1] + mw, LO[0] - 1, LO[0] + md)
    room += T.prism_yz([(O[1] - mw, LO[0] + md - 0.01), (O[1] + mw, LO[0] + md - 0.01), (O[1], LO[0] + md + mw)],
                         O[0] - ml, O[0] + ml)
    if pocket == "round":
        g = cut(g, D.rod_z(MAG_HOLE[0], LO[0] - 1, LO[0] + MAG_HOLE[1], *O), 12, "round magnet pocket")
    else:
        g = cut(g, room, 2 * ml * 2 * mw * md, "magnet pocket")
    if RING:
        g = cut(g, ring_groove(), 400, "groove for the floor ring")
    return cut(g, D.rod_z(INS_R, TENON[1] - INS_DEPTH, TENON[1] + 1, *O), 70, "shaft insert")


def make_magnet_mount(hole=MOUNT_HOLE, marks=3):
    """Push-in mount for gearbox 1's printed gear: a small block that fills the rectangular pocket, with a round
    hole on the axis for the magnet, `hole` wide and 2 mm deep, open towards the sensor. Above the hole a 0.4 mm skin
    keeps the block in one piece however thin the walls beside the hole get, and stops the magnet level with the
    gear's face. Thin ribs on all four sides crush as it goes in, so it sits in the middle of the pocket; the top
    1 mm (which goes in first) has no ribs. Prints hole down. PRINTED on 2026-12-05 with the 4.2 mm hole (three
    dimples in the skin; 3.6 and 3.9 were drawn with one and two): the magnet fitted, the block itself was a little
    loose in the gear's pocket and was glued in."""
    (hx, hy), t, rib, rw, rh = MOUNT["half"], MOUNT["t"], MOUNT["rib"], MOUNT["rib_w"], MOUNT["rib_h"]
    z0 = LO[0]
    m = box(O[0] - hx, O[0] + hx, O[1] - hy, O[1] + hy, z0, z0 + t)
    for x in (-3.6, 3.6):                                   # ribs on the long sides, clear of the magnet's hole
        for s in (-1, 1):
            m += plan(ccw([(O[0] + x - rw / 2, O[1] + s * (hy - 0.05)), (O[0] + x + rw / 2, O[1] + s * (hy - 0.05)),
                           (O[0] + x, O[1] + s * (hy + rib))]), z0, z0 + rh)
    for y in (-1.3, 1.3):                                   # and on the two ends
        for s in (-1, 1):
            m += plan(ccw([(O[0] + s * (hx - 0.05), O[1] + y - rw / 2), (O[0] + s * (hx - 0.05), O[1] + y + rw / 2),
                           (O[0] + s * (hx + rib), O[1] + y)]), z0, z0 + rh)
    m = cut(m, D.rod_z(hole / 2, z0 - 1, z0 + MOUNT["depth"], *O), 0.7 * math.pi * hole ** 2 / 4 * MOUNT["depth"],
            "mount's magnet hole")
    for k in range(marks):
        m = cut(m, D.rod_z(0.6, z0 + t - 0.2, z0 + t + 1, O[0] - hx + 1.1, O[1] - 1.4 + 1.4 * k), 0.15, "mark")
    bb = m.bounding_box()
    assert abs(bb.size.Z - t) < 0.01 and abs(bb.size.X - 2 * (hx + rib)) < 0.01 and abs(bb.size.Y - 2 * (hy + rib)) < 0.01, \
        f"the mount came out {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f}"
    assert len(m.solids()) == 1, "the mount fell into pieces"
    return m


def make_disc(fit=DISC_FIT, play=DISC_PLAY):
    """The arm's disc: three inserts for the arm, a flat-sided socket for the shaft's end, a hole for the M3x6."""
    zb = ZL + play - 0.1                                    # the hub is 0.1 under the lid, so this much play in all
    d = D.rod_z(DISC_R, zb, DISC_TOP, *O)
    d = cut(d, dd(JOURNAL_R + fit, FLAT + fit, zb - 1, TENON[1], O), 450, "disc socket")
    d = cut(d, D.rod_z(CLEAR_R, TENON[1] - 1, DISC_TOP + 1, *O), 14, "disc screw hole")
    for c in ARM_HOLES:
        d = cut(d, D.rod_z(INS_R, zb - 1, DISC_TOP + 1, *c), 75, "arm insert")
    return d


def make_pinion(fit=PINION_FIT):
    """The motor's gear: 12 teeth, a hub that turns in the lid and takes the motor's shaft, a stub that turns in the
    floor. So the gear is held at both ends by the box and the motor's wobbly shaft only turns it."""
    g = gear(P, Z_PIN, X12, CUT12, UP[0], UP[1], PH_PIN)
    ring = D.rod_z(R_PIN[2] + 1.0, UP[1] - 1.9, UP[1] + 0.01, *P)
    ring -= Pos(P[0], P[1], UP[1] - 0.95) * Cone(PIN_HUB_R + 1.9, PIN_HUB_R, 1.9)
    g = cut(g, ring, 10, "tooth chamfer")                    # teeth slope in to the hub at 45 deg: no overhang, hub down
    g += D.rod_z(PIN_HUB_R, UP[1] - 0.01, PIN_HUB_TOP, *P) + D.rod_z(STUB_R, STUB_END, UP[0] + 0.01, *P)
    sock = dd(BO["shaft_r"] + fit, 1.85 + fit, PIN_HUB_TOP - SOCKET_DEPTH, PIN_HUB_TOP + 1, P)
    return cut(g, sock, 150, "motor shaft socket")


TIGHT = dict(flank=0.04, turn=0.18)     # a closer double gear, after gearbox 1's first run (2026-12-05): the sensor read
#                                         about 2 deg of free play at the disc with light rocking by hand, 4-5 deg with
#                                         firmer rocking. Thinner tooth gaps and a closer fit on the post; untested.
#                                         Each is one step closer than what ran freely on gearbox 1 (0.06 and 0.25),
#                                         not two: the user asked whether it would run smoothly, and 0.02 / 0.12 was
#                                         a gamble. The floor ring's 0.20 is the lid bearing's clearance, which ran.


def make_double(flank=FLANK, turn=TURN):
    """Double gear: 30 teeth above, 12 below, turning on the tub's post (`turn` = clearance per side on the post)."""
    g = gear(CC, Z_BIG, XW, 0.0, UP[0], BIG_TOP, PH_BIG, flank, bed="high")
    g += gear(CC, Z_SMALL, X12, CUT12, LO[0], UP[0] + 0.01, PH_SMALL, flank)
    return cut(g, D.rod_z(POST_R + turn, LO[0] - 1, BIG_TOP + 1, *CC), 450, "double gear bore")


def make_strap():
    """Motor strap: over the motor's gearbox, a foot each side. An M3x20 through each foot and the lid into the tub."""
    hw, top = MOTOR_HALF + 0.3, BO["t"]                     # no gap over the motor: the strap rests on it
    a, f = hw + 3.0, STRAP_FOOT
    pts = [(-23, 0), (-23, f), (-a, f), (-a, top + 3), (a, top + 3), (a, f), (23, f), (23, 0), (hw, 0), (hw, top),
           (-hw, top), (-hw, 0)]
    s = S.prism_xz([(P[0] + x, ZL + z) for x, z in pts], STRAP_Y - STRAP_W / 2, STRAP_Y + STRAP_W / 2)
    for c in STRAP_SCREWS:
        s = cut(s, S.tear_z(CLEAR_R, ZL - 1, ZL + f + 1, *c, (0, 1)), 100, "strap screw hole")
    return s


def make_sleeve():
    ro, ri, h = SLEEVE
    return cut(D.rod_z(ro, 0, h), D.rod_z(ri, -1, h + 1), 100, "sleeve hole")


FLIP, ON_SIDE = Rot(180, 0, 0), Rot(90, 0, 0)
# name, builder, how it lies on the bed: one of each, the parts of one gearbox
PRINTS = [
    ("lid", make_lid, None),
    ("tub", make_tub, None),
    ("base_block", make_block, None),
    ("output_gear_shaft", make_rotor, None),
    ("arm_disc", make_disc, FLIP),
    ("double_gear", lambda: make_double(**DOUBLE), FLIP),
    ("motor_strap", make_strap, ON_SIDE),
    ("motor_gear", make_pinion, FLIP),
]
PLATE = ["gearbox_one_set", [["lid", "tub"], ["base_block", "output_gear_shaft", "arm_disc", "double_gear"],
                             ["motor_strap", "motor_gear"]]]
BED, GAP = 180.0, 6.0


# ---------------------------------------------------------------- bought parts and screws, for the checks
def bought():
    out = {"bo motor": box(P[0] - MOTOR_HALF, P[0] + MOTOR_HALF, MY0, MY0 + BO["box"], ZL, ZL + BO["t"]),
           "bo shaft": dd(BO["shaft_r"], 1.85, ZL - 9.3, ZL + 0.01, P),
           "bo nub": D.rod_z(2.0, ZL - 1.9, ZL + 0.01, P[0], P[1] + BO["nub"]),
           "can motor": D.rod_y(BO["can_r"], MY0 + BO["box"], MY0 + BO["box"] + BO["can"], P[0], ZL + BO["t"] / 2),
           "sens board": box(O[0] - SENS["s"] / 2, O[0] + SENS["s"] / 2, O[1] - SENS["s"] / 2, O[1] + SENS["s"] / 2,
                             REC_Z, REC_Z + SENS["t"]),
           "sens chip": box(O[0] - 2.5, O[0] + 2.5, O[1] - 2.0, O[1] + 2.0, REC_Z + SENS["t"], REC_Z + SENS["t"] + 1.0)}
    for s in (-1, 1):                                        # pin strips: plastic bar in the slot, pins out underneath
        y = O[1] + s * 9.3
        out[f"sens pins {s:+d}"] = box(O[0] - 5.1, O[0] + 5.1, y - 1.27, y + 1.27, ZB - 6.0, REC_Z)
    out["magnet"] = D.rod_z(MAGNET[0], LO[0], LO[0] + MAGNET[1], *O)
    return out


def screws():
    """name: (x, y, z under the head, length, what the thread goes into, how deep that thread starts below the head)."""
    out = {}
    for i, c in enumerate(BLOCK_SCREWS):
        out[f"tub to block {i + 1}"] = (*c, ZB + 2.5, 6.0, "insert in the block", 2.5)
    for i, c in enumerate(LID_SCREWS):
        out[f"lid {i + 1}"] = (*c, ZL, 6.0, "insert in the tub", 3.0)
    for i, c in enumerate(STRAP_SCREWS):
        out[f"strap {i + 1}"] = (*c, ZL + STRAP_FOOT, 20.0, "insert in the tub", STRAP_FOOT + 3.0)
    out["tab (the deck's own screw)"] = (*GATE, Z1 + TAB_SEAT, 6.0, "battery box's insert", TAB_SEAT + T.TOP["t"])
    out["disc clamp"] = (*O, DISC_TOP, 6.0, "insert in the shaft's end", DISC_FLOOR)
    return out


def screw_solids():
    out = {}
    for n, (x, y, z, length, _into, _start) in screws().items():
        out[f"screw {n}"] = D.rod_z(1.45, z - length, z, x, y) + D.rod_z(3.5, z + 0.02, z + HEAD_H, x, y)
        out[f"driver {n}"] = D.rod_z(3.0, z + HEAD_H, z + HEAD_H + 40.0, x, y)
    return out


def assembly():
    out = {"block": make_block(), "tub": make_tub(), "lid": make_lid(), "gear output": make_rotor(),
           "disc": make_disc(), "pinion": make_pinion(), "gear double": make_double(**DOUBLE), "strap": make_strap()}
    if ROTOR_POCKET == "pair":
        out["mount"] = make_magnet_mount()
    return out


# ---------------------------------------------------------------- checks
def mesh_play(za, xa, cuta, ca, pha, fa, zb, xb, cutb, cb, phb, fb, steps=40):
    """Turn gear a through one tooth, gear b with it. Returns the least and most free play of b (mm on its pitch
    circle); a negative least means the teeth pass through each other."""
    import numpy as np
    from matplotlib.path import Path
    pa, pb = np.array(gear_pts(za, xa, cuta, 22, fa)), np.array(gear_pts(zb, xb, cutb, 22, fb))

    def at(pts, c, ph):
        ca_, sa_ = math.cos(ph), math.sin(ph)
        return pts @ np.array([[ca_, sa_], [-sa_, ca_]]) + np.array(c)

    def hit(a, b):
        return Path(b).contains_points(a).any() or Path(a).contains_points(b).any()
    plays = []
    for k in range(steps):
        d = 2 * math.pi / za * k / steps
        a, base = at(pa, ca, pha + d), phb - d * za / zb
        if hit(a, at(pb, cb, base)):
            plays.append(-1.0)
            continue
        total = 0.0
        for sign in (1, -1):
            lo, hi = 0.0, 0.06
            for _ in range(18):
                mid = (lo + hi) / 2
                lo, hi = (lo, mid) if hit(a, at(pb, cb, base + sign * mid)) else (mid, hi)
            total += lo
        plays.append(total * M * zb / 2)
    return min(plays), max(plays)


def contact_ratio(ra1, rb1, ra2, rb2, a):
    return (math.sqrt(ra1 ** 2 - rb1 ** 2) + math.sqrt(ra2 ** 2 - rb2 ** 2) - a * math.sin(ALPHA)) / (math.pi * M * math.cos(ALPHA))


def checks(parts, robot):
    bad = []
    for n, p in parts.items():
        if not p.is_valid or len(p.solids()) != 1:
            bad.append(f"{n} is not one sound solid ({len(p.solids())} pieces)")
    # gears
    fd = DOUBLE.get("flank", FLANK)
    for name, a, b in (("motor gear / big wheel", (Z_PIN, X12, CUT12, P, PH_PIN, FLANK), (Z_BIG, XW, 0.0, CC, PH_BIG, fd)),
                       ("small wheel / output gear", (Z_SMALL, X12, CUT12, CC, PH_SMALL, fd),
                        (Z_OUT, XW, 0.0, O, PH_OUT, FLANK))):
        lo, hi = mesh_play(*a, *b)
        ra, rb = gear_radii(a[0], a[1], a[2]), gear_radii(b[0], b[1], b[2])
        eps = contact_ratio(ra[2], ra[1], rb[2], rb[1], math.dist(a[3], b[3]))
        print(f"{name}: free play {lo:.2f} to {hi:.2f} mm as drawn, {eps:.2f} teeth in contact on average")
        if lo <= 0.02:
            bad.append(f"{name}: the teeth bind")
        if eps < 1.2:
            bad.append(f"{name}: too few teeth in contact")
        PLAY[name] = hi
    # every solid against every other one it could touch
    things = dict(parts)
    things.update(bought())
    things.update(screw_solids())
    fixed = {n: p for n, p in robot.items() if not n.endswith(T.GUESS)}
    bbs = {n: p.bounding_box() for n, p in {**things, **fixed}.items()}
    names, tested = list(things), 0
    for i, a in enumerate(names):
        for b in names[i + 1:] + list(fixed):
            if a.split()[0] in ("screw", "driver") and b.split()[0] in ("screw", "driver"):
                continue
            if (a, b) == ("bo motor", "can motor") or not R.near(bbs[a], bbs[b], 0.2):
                continue
            tested += 1
            v = R.overlap(things[a], (things | fixed)[b])
            if v > 0.5:
                what = "has no way in for the driver past" if "driver" in (a.split()[0], b.split()[0]) else "passes through"
                bad.append(f"{a} {what} {b} ({v:.0f} mm3)")
    print(f"{tested} neighbouring pairs tested for overlap (printed parts, motor, sensor, magnets, screws, the robot)")
    # screws: is there thread left where it is needed
    for n, (_x, _y, _z, length, into, start) in screws().items():
        bite = length - start
        print(f"screw {n}: M3x{length:.0f}, {bite:.1f} mm into the {into}")
        if bite < 2.0 or bite > 5.6:
            bad.append(f"screw {n}: {bite:.1f} mm of thread")
    return bad


PLAY = {}


def export():
    stl = OUT / "stl"
    stl.mkdir(parents=True, exist_ok=True)
    for old in list(stl.glob("*.stl")) + list(OUT.glob("*.3mf")):
        old.unlink()
    bad, flat = [], {}
    for name, builder, orient in PRINTS:
        part = builder()
        if MIRROR:                                              # gearbox 2 is the mirror image, for the other side
            part = mirror(part, Plane.YZ)
            if not part.is_valid or len(part.solids()) != 1:
                bad.append(f"{name} did not survive mirroring")
        flat[name] = S.flat(part, orient)
        export_stl(flat[name], str(stl / f"{name}.stl"))
        over, bridges = OH.check(stl / f"{name}.stl")
        bb = flat[name].bounding_box()
        print(f"{name}: {bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f} mm, about {grams(flat[name]):.0f} g, "
              f"{'OVERHANG' if over else 'no overhang'}" + (f", {len(bridges)} small bridges" if bridges else ""))
        for area, w, z, _bb in over:
            bad.append(f"{name} overhangs: {area:.0f} mm2, {w:.1f} wide, {z:.1f} above the bed")
    fname, rows = PLATE
    placed, y, total = [], 0.0, 0.0
    for row in rows:
        x, h = 0.0, 0.0
        for name in row:
            bb = flat[name].bounding_box()
            placed.append(Pos(x - bb.min.X, y - bb.min.Y, 0) * flat[name])
            x, h = x + bb.size.X + GAP, max(h, bb.size.Y)
            total += grams(flat[name])
        y += h + GAP
    w = max(q.bounding_box().max.X for q in placed)
    d = max(q.bounding_box().max.Y for q in placed)
    if w > BED - 10 or d > BED - 10:
        bad.append(f"{fname} is {w:.0f} x {d:.0f} mm: too big for the bed")
    m = Mesher()
    for q in placed:
        m.add_shape(Pos(-w / 2, -d / 2, 0) * q)
    m.write(str(OUT / f"{fname}.3mf"))
    print(f"{fname}: {len(placed)} parts, {w:.0f} x {d:.0f} mm on the bed, about {total:.0f} g")
    PLACED[fname] = placed
    if GEARBOX != 1:
        return bad
    extras = (("magnet_mount", make_magnet_mount, None), ("double_gear_tight", lambda: make_double(**TIGHT), FLIP))
    for name, builder, orient in extras:
        part = builder()
        if not part.is_valid or len(part.solids()) != 1:
            bad.append(f"{name} is not one sound solid")
        flat[name] = S.flat(part, orient)
        export_stl(flat[name], str(stl / f"{name}.stl"))
        over, _bridges = OH.check(stl / f"{name}.stl")
        bb = flat[name].bounding_box()
        print(f"{name}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, {'OVERHANG' if over else 'no overhang'}")
        bad += [f"{name} overhangs: {a:.0f} mm2, {w:.1f} wide" for a, w, _z, _b in over]
    for name in ("magnet_mount", "double_gear_tight"):
        m = Mesher()
        m.add_shape(flat[name])
        m.write(str(OUT / f"{name}.3mf"))
    return bad


PLACED = {}


def grams(p):
    """Rough printed weight: 3 walls and skins, 20 % inside."""
    shell = min(p.volume, p.area * 1.25)
    return (shell + 0.20 * (p.volume - shell)) * 1.24 / 1000


# ---------------------------------------------------------------- picture
COL = dict(tub="#1f9e8f", lid="#35b8a6", block="#167a6e", gear="#f3efe6", pinion="#d6312b", disc="#e8a33d",
           strap="#0f5d54", bo="#f2c200", can="#b9bec5", sens="#3b7dd8", magnet="#222222", screw="#111111", mount="#e03131",
           robot="#aab0b8", insert="#c9a227")


def picture(parts, robot):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    def tz(p):
        t = C.tessellate(p)
        if MIRROR:                                             # show it where it really sits: mirror, and keep the faces' sense
            t = t.copy()
            t[:, :, 0] *= -1
            t = t[:, ::-1]
        return t
    side = "LEFT" if MIRROR else "right"
    b, sc = bought(), {n: p for n, p in screw_solids().items() if n.startswith("screw")}
    near = {f"robot {n}": C.tessellate(p) for n, p in robot.items() if n in ("bridge", "top deck", "core")}
    whole = {n: tz(p) for n, p in {**parts, **b, **sc}.items()}
    opened = {n: tz(p) for n, p in {**parts, **b}.items() if n.split()[0] in ("tub", "block", "gear", "pinion", "sens")
              and n != "sens pins +1" and n != "sens pins -1"}
    slab = box(0, 200, -200, O[1], 0, 200)                             # cut away everything in front of the output axis
    sect = {}
    for n, p in {**parts, **b, **sc}.items():
        if n in ("tub", "lid", "gear output", "disc", "block", "screw disc clamp", "sens board", "sens chip", "magnet", "mount"):
            sect[n] = tz(p - slab)
    turn = Rot(180, 0, 0) * Pos(-O[0], -O[1], -LO[0])                  # underside up, the axis at the origin
    under = {"gear output": tz(turn * parts["gear output"]), "magnet in": tz(turn * b["magnet"]),
             "magnet alone": tz(Pos(34, -6, 0) * D.rod_z(MAGNET[0], 0, MAGNET[1]))}
    if "mount" in parts:
        under.update({"mount in": tz(turn * parts["mount"]), "mount alone": tz(Pos(34, 4, 0) * turn * parts["mount"])})
    cap_open = ("lid off: the red ring pieces on the floor hold the output gear's lower end;\n"
                "the sensor board's recess is inside them, its pins go down through two slots" if RING else
                "lid off: real gear teeth; the output gear's shaft; the sensor board's recess\n"
                "is under the output gear, its pins go down through two slots")
    cap_under = ("the output gear from below: the groove that sits over the floor ring,\n"
                 "and the round pocket in the middle with the magnet (black) in it" if RING else
                 "magnet mount (red) pushed into the printed gear's pocket, the magnet\n"
                 "(black) on the axis; right: the mount and the magnet on their own")
    if RING:
        opened["mount ring"] = tz(ring_pads())
        sect["mount ring"] = tz(ring_pads() - slab)
    kind = ["lid", "tub", "block", "gear", "disc", "gear", "strap", "pinion"]      # colours, in the plate's order
    plate = {f"{kind[i]} {i}": C.tessellate(q) for i, q in enumerate(PLACED[PLATE[0]])}
    fig, axes = plt.subplots(2, 3, figsize=(24, 15), facecolor="#f4f1ea")
    ex = -1 if MIRROR else 1
    views = ((dict(near, **whole), (ex * 1.0, -1.1, 0.9), f"on the robot's {side} side: tub on the open block, flat lid with its low tab,\n"
                                                     "motor under the strap (2 long screws), the arm's disc with 3 holes"),
             (opened, (ex * 0.5, -0.8, 1.3), cap_open),
             (sect, (0.0001, -1.0, 0.12), "cut through the output: gear + shaft in one piece, disc on its\nflat-sided end, one short screw; "
                                          + ("the red pieces are the floor ring\nin the gear's groove; magnet (black) above the sensor (blue)" if RING
                                             else "the magnet (black)\nin its red mount, above the sensor (blue)")),
             (under, (ex * 0.4, -0.8, 1.1), cap_under),
             (plate, (0.3, -1.0, 1.1), "the one plate as it prints: lid, tub; block, output gear (teeth down), disc (top down),\n"
                                       "double gear (big wheel down); strap on its side, motor gear (hub down)"),
             (plate, (0.0001, -0.02, 1.0), "the same plate from above: 8 parts, one of each"))
    for ax, (what, eye, title) in zip(axes.flat, views):
        C.draw(ax, what, eye, COL)
        ax.set_title(title, fontsize=14)
    fig.suptitle(f"Arm base gearbox {GEARBOX}, for the robot's {side} side" + (": mirror image of the first, with the floor ring, "
                 "the closer double gear and the round magnet pocket" if GEARBOX == 2 else ": no overhangs, two-piece output, 3 holes, low tab"),
                 fontsize=18)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    target = OUT / "gearbox.png"
    fig.savefig(target, dpi=70, facecolor=fig.get_facecolor())
    print("picture:", target)


def main():
    if "2" in sys.argv[1:]:
        configure(2)
        PLATE[0] = "gearbox_2_left_side"
    OUT.mkdir(parents=True, exist_ok=True)
    parts, robot = assembly(), A.robot_parts()
    deck = T.make_top()
    if MIRROR:                # everything is built on the right side; test it against the robot's mirror image instead
        robot = {n: mirror(p, Plane.YZ) for n, p in robot.items()}
        deck = mirror(deck, Plane.YZ)
    print(f"GEARBOX {GEARBOX}: " + ("mirror image for the left side, floor ring, closer double gear, round magnet pocket" if GEARBOX == 2
                                    else "as printed, for the right side"))
    bad = checks(parts, robot) + export()
    play = PLAY["small wheel / output gear"] / (M * Z_OUT / 2) + PLAY["motor gear / big wheel"] / (M * Z_BIG / 2) * Z_SMALL / Z_OUT
    print(f"gear ratio {RATIO:.2f} to 1; play at the arm from the teeth alone, as drawn: up to {math.degrees(play):.2f} deg")
    print(f"tub underside {ZB:.0f}; sensor pins reach down to {ZB - 6:.0f}; arm's disc top at {DISC_TOP:.2f} (the concept had "
          f"{A.ZDISC:.1f})")
    uncut = sum(R.overlap(parts[n], deck) for n in ("tub", "lid"))
    print(f"with the deck's side strip NOT cut off, the tub and lid would pass through the deck by {uncut:.0f} mm3")
    if "--no-pictures" not in sys.argv:
        picture(parts, A.robot_parts())
    for b in bad:
        print("PROBLEM:", b)
    print("ARM GEARBOX: PASS" if not bad else f"ARM GEARBOX: {len(bad)} PROBLEMS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
