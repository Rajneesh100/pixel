"""Mini arm for MG90S micro servos: 4 servos in the arm (shoulder, elbow, wrist, gripper).

It stands on the rover's existing rotating base and bolts to that base's round disc (three M3 screws).
Look and layout follow the "v2 R.A.D." arm (Build Some Stuff): round-ended links, a yoke turret, a rack-and-pinion
parallel gripper. Nothing is scaled from that model: every size here comes from the MG90S itself.

    uv run python cad/mini_arm.py            # checks + STLs + pictures into out/mini_arm/
    uv run python cad/mini_arm.py quick      # parts and checks only, no pictures

Frames. Every arm part is drawn in the ARM frame: X along the link, Y across its thickness, Z along the servo shafts
(joint axes are parallel to Z). The servo's own frame: shaft on +Z through the origin, bottom at z=0, body towards +X.
"""
import math
import sys
from pathlib import Path

import numpy as np
import islands
from build123d import (Align, Box, CenterOf, Circle, Cone, Cylinder, Mesher, Plane, Polygon, Pos, Rectangle, Rot,
                      Sphere, mirror,
                      export_stl, extrude)
from PIL import Image, ImageDraw

OUT = Path(__file__).resolve().parent.parent / "out" / "mini_arm"

# ---------------------------------------------------------------- the servo (TowerPro MG90S, data-sheet numbers)
# CHECK WITH CALIPERS BEFORE PRINTING: these are catalogue values, clones differ by a few tenths.
L, W = 22.8, 12.3            # body length, body width (sheets say 12.2 to 12.4)
TAB_SPAN = 32.3              # over both mounting tabs
TAB_Z0, TAB_T = 16.0, 2.5    # underside of the tabs above the servo bottom, tab thickness
TAB_Z1 = TAB_Z0 + TAB_T
CASE_H = 22.7                # top of the case
BOSS_H, BOSS_D = 28.4, 12.2  # top of the round gear boss, its diameter
LOBE_X, LOBE_D = 5.4, 6.5    # the small second bump beside the boss (towards the body centre)
SPL_H, SPL_D = 32.5, 4.9     # top of the splined shaft. Catalogue 4.8; a printed 4.5 mm hole did NOT go on (2026-12-12)
AX = 6.1                     # shaft axis from the near end of the body
HOLE = 27.8                  # tab screw spacing
E = (TAB_SPAN - L) / 2       # how far each tab sticks out past the body
SERVO_G = 13.4
STALL = 1.8                  # kg-cm at 4.8 V (2.2 at 6.6 V)
# the single-arm horn from the servo bag, as the user measured it on 2026-12-12 with a printed caliper (approx.):
# 22 mm end to end, 8 mm across the round (hub) end, 5 mm across the thin end
HORN_LEN, HORN_HUB_W, HORN_TIP_W = 22.0, 8.0, 5.0
HUB_D, HORN_T = HORN_HUB_W, 2.0
# from the user's two photos of it: the arm is a straight taper, about 7 mm wide where it leaves the round hub
HORN_R0, HORN_R1 = 3.5, HORN_TIP_W / 2                            # arm half-width at the hub and at the tip
HORN_LA = HORN_LEN - HORN_HUB_W / 2 - HORN_R1                     # hub centre to the tip circle's centre
HORN_CLR = 0.35              # slot is this much bigger all round (the caliper is rough, and filing a slot is no fun)
H_SEAT = 31.0                # underside of the horn arm above the servo bottom, horn pushed fully home

C = 0.15                     # clearance per side around a servo
PILOT = 0.8                  # radius of the hole a servo-bag screw (2 mm self-tapper) cuts its thread in
SCREW_CLR = 1.15             # radius of the hole such a screw passes through

# ---------------------------------------------------------------- the arm
R = 15.0                     # half thickness of a link = radius of its round ends
RN, ZN, ZN2 = R, 9.0, 12.5     # links are straight-walled (RN = R). Below z=ZN2 the forks' back walls are open: cables
EAR_R = R + 2.0              # cross there, lying on the round end between the ear plates, which are this big to hide them
WALL, RIB = 1.2, 0.9          # link walls: three lines of plastic, as on the test print the user called the right balance
Z_LID0, Z_LID1 = -1.7, -0.3  # inner-link lid
Z_TOPW0, Z_TOP = 28.0, 29.2  # inner-link shaft-side wall
ZO_M0, ZO_M1 = -3.5, -1.9    # outer-link plate on the lid side (carries the pivot stud); 0.2 from the lid
ZO_P0, ZO_P1 = 29.4, 33.0    # outer-link plate on the shaft side (carries the horn slot); 0.2 from the link
STUD_R, STUD_TIP = 4.0, -0.45
SWING = R + 0.8              # nothing of an outer link comes closer than this to the joint axis
ZC = (ZO_M1 + ZO_P0) / 2     # centre plane of the arm = the base's turning axis
L1 = 48.0                    # shoulder axis to elbow axis
Q1_MIN, Q1_MAX = -68, 112    # shoulder travel: 0 is straight up; on its working side it dips 22 degrees below level,
                             # which is what lets the claws reach the ground

# the rotating base's disc (from cad/arm_gearbox.py: DISC_R, ARM_HOLES)
DISC_R, DISC_HOLES_R = 18.0, 12.0
M3_PILOT, M3_CLR, M3_HEAD = 1.3, 1.7, 2.9

# turret (arm frame, shoulder axis at the origin, "down" is -X): a round drum the size of the disc, two ears
XT1 = -SWING                 # top of the drum
XT0 = XT1 - 15.0             # floor of its hollow; tall enough that the arm, level, clears the base's motor strap
TFLOOR = 2.0                 # an M3x6 through it leaves 4 mm of thread for the disc's insert
XTB = XT0 - TFLOOR           # underside: sits on the disc
RE = R + 2.5                 # radius of the turret's ears (bigger than the link, so the horn fits pointing up)
RD = 20.5                    # the drum widens from the disc's 18 to this, so the ears join it at full thickness;
                             # no wider, or it comes too close to the base's own motor as it turns
EAR_T = ZO_P1 - ZO_P0        # both turret ears are this thick
Z_SPLIT = ZO_M1              # the loose ear's foot is the slice of the drum beyond its own inner face
DOVE_NECK, DOVE_DEPTH = 14.0, 4.0  # its dovetail tongue into the drum
PIN_X, PIN_Z = XT1 - 8.0, Z_SPLIT + 2.2   # the M3x20 that pins the tongue (its head is at the back)
PIN_HEAD = math.sqrt(RD ** 2 - (PIN_Z - ZC) ** 2) - 3.0   # how far from the middle its head seats, 3 mm deep
STUD_CONE = STUD_TIP - ZO_M1  # the shoulder's stud is a 45-degree cone, so it prints sideways without support

# forearm (arm frame, elbow axis at the origin): a fork over the elbow, then the wrist servo with its body
# pointing back at the elbow. Its shaft-side face is one flat plane, so the wrist servo sits FD further along Z.
L2 = 40.0                    # elbow axis to wrist axis
FD = ZO_P1 - Z_TOP           # wrist servo's bottom
FT0 = ZO_P1 - WALL           # inner face of the forearm's shaft-side wall
# FROZEN: the forearm body is the first part that was printed (2026-12-12), and the user called it the right balance:
# 1.2 mm walls, 30 mm thick, ONE round screw post for a servo-bag screw. Its servo pocket fitted. Do not change it.
# (Its horn slot was too small as printed and was opened by hand; the slot in the model is the corrected one.)
FB_POSTS = [(SWING + 2.4, -(R - WALL - 2.0))]
POST = 2.6                   # half width of a square screw post (M3x6 cuts its own thread in it)

# hand (arm frame, wrist axis at the origin): a fork over the wrist, then the gripper servo, shaft forward
HM1 = ZO_M0 - 0.2            # lid-side plate: 0.2 from the forearm's lid
HM0 = HM1 - 1.6
HP0 = ZO_P1 + 0.2            # shaft-side plate
HP1 = FD + H_SEAT + HORN_T   # flush with the top of the wrist horn
XH0 = 16.8                   # back wall: clears the forearm's wrist end whether that forearm is 30 or 32 mm thick
XG0 = XH0 + 1.2              # gripper servo bottom
# Hand, second version (2026-12-12, after the first one was fought with for an afternoon): the floor of the rack lanes
# is level with the top of the servo's round boss, so the whole splined shaft stands in the gear space and the gear
# goes fully onto it; the front wall is round the boss, not in front of it.
XS0 = XG0 + BOSS_H + 0.3     # floor of the rack lanes
XFW0 = XS0 - 1.6             # front wall (the boss passes through it)
XS1 = XS0 + 5.3
XLIP = XS1 + 2.4             # front face of the head
CG = 0.3                     # clearance per side round the gripper servo (the first pocket, at 0.15, pinched it)
POST_DEPTH = 12.0            # depth of a lid screw post below the lid (an M3x6 goes 4.4 mm into it; the hole is 7 deep)
HEAD_H = 26.0                # height of the gripper head's two channels, from the shaft-side face. A rail is guided over
                             # at least 16 mm of it at every opening; the full 39 mm of the hand was not needed
LID_GAP = 3.0                # room left between the lid's two bumps and the gripper servo (the user's order: the first
                             # lid pressed on the servo and had to be chipped away; they pack this gap with paper)
YH0, HW = -R, WALL
YH1 = L - AX + E + 0.2 + HW  # top of the hump over the servo's long end
ZG = (HM0 + HP1) / 2
# hand lid: two M3x6 at opposite corners (one at the back was not enough: the user's order, 2026-12-12). The second
# stands in the corner in front of the servo's case, beside its short end, against the side wall and the front wall.
H_POSTS = [(XH0 + 2.6, YH1 - HW - 1.7), (XG0 + BOSS_H + 0.3 - 1.6 - 1.4, YH0 + HW + 1.8)]
UP_POST = (L1 / 2, 0.0)      # upper arm lid: one M3 in the middle, between the two servos' tabs
BEAM = (3.0, 1.6)            # stiffening beams inside the upper arm's side walls: along the link, out from the wall
MOD, TEETH = 1.0, 12         # rack and pinion
PR = MOD * TEETH / 2         # pitch radius
TRAVEL = 16.5                # each claw: 158 degrees of the servo. No end stop: the gear keeps the claws in
RACK_LEN = 24.0
FINGER = 25.0                # claw length
CLAW_H, TIP_H = 14.0, 8.0     # half height of a claw at its root and at its tip

PLA = 1.24e-3                # g per mm3
SKIN, INFILL = 0.84, 0.15    # as sliced: 2 wall loops / 4 skin layers of about this thickness, sparse grid inside


# ---------------------------------------------------------------- small helpers
def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def cyl(x, y, r, z0, z1):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


def rect(x0, x1, y0, y1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(abs(x1 - x0), abs(y1 - y0))


def st(x0, x1, r):
    """Round-ended link outline."""
    return rect(x0, x1, -r, r) + Pos(x0, 0) * Circle(r) + Pos(x1, 0) * Circle(r)


def prism(sk, z0, z1):
    return Pos(0, 0, z0) * extrude(sk, z1 - z0)


def poly(*pts):
    """Polygon from its corners, always counter-clockwise so that it is pushed out the way the sketch plane faces."""
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    return Polygon(*(pts if area > 0 else pts[::-1]), align=None)


def xprism(sk_yz, x0, x1):
    """Sketch drawn in (y, z), pushed along X."""
    return Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * extrude(sk_yz, x1 - x0)


def yprism(sk_xz, y0, y1):
    """Sketch drawn in (x, z), pushed along Y."""
    return Plane(origin=(0, y1, 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * extrude(sk_xz, y1 - y0)


def xcyl(x0, x1, y, z, r):
    return xprism(Pos(y, z) * Circle(r), x0, x1)


def vol(p):
    try:
        return p.volume
    except Exception:
        return 0.0


def clash(a, b):
    return vol(a & b)


def print_g(p, skin=SKIN):
    """Rough weight as printed: a solid skin all over, sparse grid inside whatever is thicker than two skins."""
    v = p.volume
    shell = min(v, skin * p.area)
    return PLA * (shell + INFILL * (v - shell))


# ---------------------------------------------------------------- bought parts, for checks and pictures
def servo(wire=False):
    b = box(-AX, L - AX, -W / 2, W / 2, 0, CASE_H)
    b += box(-AX - E, L - AX + E, -W / 2, W / 2, TAB_Z0, TAB_Z1)
    b += cyl(0, 0, BOSS_D / 2, CASE_H, BOSS_H) + cyl(LOBE_X, 0, LOBE_D / 2, CASE_H, BOSS_H)
    b += cyl(0, 0, SPL_D / 2, BOSS_H, SPL_H)
    if wire:
        b += box(-AX - 3.0, -AX, -1.8, 1.8, 0.5, 4.5)
    return b


def horn_sk(clear=0.0):
    r0, r1 = HORN_R0 + clear, HORN_R1 + clear
    return (Circle(HUB_D / 2 + clear) + Circle(r0) + Pos(HORN_LA, 0) * Circle(r1)
            + poly((0, r0), (HORN_LA, r1), (HORN_LA, -r1), (0, -r0)))


def horn():
    return prism(horn_sk(), H_SEAT, H_SEAT + HORN_T) + cyl(0, 0, HUB_D / 2, H_SEAT - 2.2, H_SEAT + HORN_T)


def at(a, d):
    """Place something drawn in the servo frame on a link: shaft at x=a, body towards +X (d=1) or -X (d=-1)."""
    return Pos(a, 0, 0) * Rot(0, 0, 0 if d > 0 else 180)


GRIP = Plane(origin=(XG0, 0, ZG), x_dir=(0, -1, 0), z_dir=(1, 0, 0)).location  # gripper servo: shaft forward, long end -Y


# ---------------------------------------------------------------- upper arm (holds the shoulder and elbow servos)
UP_SERVOS = ((0.0, 1), (L1, -1))


def upper_outer():
    return prism(st(0, L1, R), Z_LID1, Z_TOP)


def upper_inner():
    return prism(st(0, L1, R - WALL), Z_LID1, Z_TOPW0)


def upper_body():
    inner = upper_inner()
    p = upper_outer() - inner
    yr = W / 2 + C
    ra, rb = -AX + 2.0, L1 + AX - 2.0        # ribs stop 2 mm inside each servo's end: the round ends stay open
    add = box(ra, rb, yr, yr + RIB, 6.0, Z_TOPW0) + box(ra, rb, -yr - RIB, -yr, 6.0, Z_TOPW0)
    for a, d in UP_SERVOS:
        s = lambda u: a + d * u
        add += box(s(-R), s(-AX - C), -yr - RIB, yr + RIB, TAB_Z1, Z_TOPW0)            # ledge over the near tab
        add += box(s(L - AX + C), s(L - AX + E + C + 1.5), -yr - RIB, yr + RIB, TAB_Z1, Z_TOPW0)  # and the far one
    hw = (L1 - 2 * (L - AX + E)) / 2 - C              # the post fills the gap between the two servos' tab tips
    for x in (0.0, L1):                               # upright beams on the thin side walls, at both ends: they tie
        for sy in (1, -1):                            # the shaft-side wall to the lid's seat and stop the wall flexing
            add += box(x - BEAM[0] / 2, x + BEAM[0] / 2, sy * (R - WALL - BEAM[1]), sy * (R - WALL), 1.7, Z_TOPW0)
    add += box(UP_POST[0] - hw, UP_POST[0] + hw, -POST, POST, Z_LID1, Z_TOPW0)
    p += add & inner
    p -= cyl(*UP_POST, M3_PILOT, Z_LID1 - 0.01, Z_LID1 + 7.0)
    for a, d in UP_SERVOS:
        s = lambda u: a + d * u
        for u in (L / 2 - AX - HOLE / 2, L / 2 - AX + HOLE / 2):
            p -= cyl(s(u), 0, PILOT, TAB_Z1, TAB_Z1 + 7.0)
        # the boss and the small bump come up through the shaft-side wall
        p -= prism(Pos(a, 0) * Circle(BOSS_D / 2 + 0.4) + Pos(s(LOBE_X), 0) * Circle(LOBE_D / 2 + 0.5)
                   + rect(a, s(LOBE_X), -LOBE_D / 2 - 0.5, LOBE_D / 2 + 0.5), Z_TOPW0 - 0.01, Z_TOP + 0.01)
        p -= box(s(-RN - 1.0), s(-RN + WALL + 1.0), -4.0, 4.0, Z_LID1, 8.0)             # cable port at the tip
    return p


def upper_lid():
    p = prism(st(0, L1, RN), Z_LID0, Z_LID1)
    r = RN - WALL - 0.15
    rim = prism(st(0, L1, r), Z_LID1, 1.5) - prism(st(0, L1, r - 1.0), Z_LID1 - 0.01, 1.51)
    for a, d in UP_SERVOS:
        rim -= box(a + d * (-RN - 1), a + d * (-7.5), -4.6, 4.6, Z_LID1 - 0.01, 2.0)
    p += rim
    p -= cyl(*UP_POST, M3_CLR, Z_LID0 - 0.01, Z_LID1 + 0.01)                     # the lid's own screw
    p -= cyl(L1, 0, STUD_R + 0.15, Z_LID0 - 0.01, Z_LID1 + 0.01)                 # elbow: the forearm's stud
    c = STUD_R + 0.15                                                           # shoulder: the turret's cone stud
    p -= cyl(0, 0, c, Z_LID0 - 0.01, Z_LID1 + 0.01)
    p -= Pos(0, 0, Z_LID0 - 0.01) * Cone(c + STUD_TIP - Z_LID0, c, STUD_TIP - Z_LID0 + 0.01,
                                         align=(Align.CENTER, Align.CENTER, Align.MIN))
    return p


# ---------------------------------------------------------------- turret (yoke bolted on the base's disc)
def disc_holes():
    return [(DISC_HOLES_R * math.cos(math.radians(a)), ZC + DISC_HOLES_R * math.sin(math.radians(a)))
            for a in (90, 210, 330)]      # none on the loose ear's side, where the drum is solid


def ycyl(y0, y1, x, z, r):
    """Hole along Y, pointed on its +X side (the side that prints as its roof), so it needs no bridging."""
    w = r * math.sin(math.radians(45))
    return yprism(Pos(x, z) * Circle(r) + poly((x + w, z - w), (x + w, z + w), (x + 2 * w, z)), y0, y1)


def _dove(clear):
    """Dovetail section in (y, z): narrow at the split plane, wider inside the drum."""
    n, w = DOVE_NECK / 2 + clear, DOVE_NECK / 2 + clear + (DOVE_DEPTH + clear) * math.tan(math.radians(30))
    return poly((-n, Z_SPLIT - 0.3), (n, Z_SPLIT - 0.3), (n, Z_SPLIT), (w, Z_SPLIT + DOVE_DEPTH + clear),
                (-w, Z_SPLIT + DOVE_DEPTH + clear), (-n, Z_SPLIT))


def _xcone(x0, r0, r1, h):
    return Plane(origin=(x0, 0, ZC), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Cone(
        r0, r1, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


def _drum():
    """Round base: the disc's own size where it sits on the disc, widening at 45 degrees to RD."""
    f = (RD - DISC_R) * 1.12                    # a little steeper than 45 degrees
    return _xcone(XTB, DISC_R, RD, f) + xcyl(XTB + f, XT1, 0, ZC, RD)


def _ear(z0, z1):
    """A turret ear, full thickness right down to the drum; only its two lower corners are cut at 45 degrees so
    that it prints standing without support."""
    return prism(Circle(RE) + rect(XT1 - 0.01, 0, -RE, RE), z0, z1) & _xcone(XT1, RD, RD + 54, 60)


def _dip_relief():
    """The space the upper arm sweeps between the ears when it dips below level on its working side (+Y)."""
    out = None
    for a in range(90, Q1_MAX + 3, 3):
        b = Rot(0, 0, a) * box(0, 70, -SWING, SWING, ZO_M1, ZO_P0)
        out = b if out is None else out + b
    return out


def turret_body():
    """Drum + the horn-side ear in one piece; prints standing, as it sits on the disc."""
    p = _drum() & box(XTB - 1, XT1 + 1, -40, 40, Z_SPLIT, ZC + 40)
    p -= xcyl(XT0, XT1 + 0.01, 0, ZC, 17.0) & box(XT0 - 1, XT1 + 1, -40, 40, ZC - 10.0, ZC + 15.2)
    p += _ear(ZO_P0, ZO_P1)
    for y, z in disc_holes():                                                             # three M3x6 into the disc
        p -= xcyl(XTB - 0.01, XT0 + 0.01, y, z, M3_CLR)
    p -= xcyl(XTB - 0.01, XT0 + 0.01, 0, ZC, 3.6)                                         # the disc's own screw head
    p -= box(XT1 - 10.0, XT1 + 0.01, -RD - 1, -16.0, ZC - 2.0, ZC + 2.0)                  # slim slot: cables leave here
    # shoulder horn points up; its slot runs out of the top so the servo's shaft can drop in from above
    p -= horn_slot(0, ZO_P0, ZO_P1) + box(0, RE + 1, -2.9, 2.9, ZO_P0 - 0.01, ZO_P1 + 0.01)
    # seat for the loose ear: a wide dovetail groove, and the screw that pins the tongue
    p -= xprism(_dove(0.15), XTB - 0.01, XT1 + 0.01)       # right through the floor: the tongue stands on the disc
    p -= ycyl(-40, 0, PIN_X, PIN_Z, M3_CLR) + ycyl(-40, -PIN_HEAD, PIN_X, PIN_Z, 3.1)     # head sinks below the surface
    p -= _dip_relief()
    return p


def horn_slot(angle, z0, z1):
    return prism(Rot(0, 0, angle) * horn_sk(HORN_CLR), z0 - 0.01, z1 + 0.01)


def turret_ear():
    """The loose ear on the lid side, same thickness and shape as the fixed one. Its foot is the whole slice of the
    drum under it: it stands on the disc and keys into the drum with a wide dovetail; one M3x20 pins it.
    Prints standing."""
    p = _drum() & box(XTB - 1, XT1 + 1, -40, 40, ZC - 40, Z_SPLIT - 0.1)
    p += _ear(ZO_M1 - EAR_T, ZO_M1)
    p += xprism(_dove(0.0), XTB, XT1)
    p += Pos(0, 0, ZO_M1) * Cone(STUD_R + STUD_CONE, STUD_R, STUD_CONE, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p -= ycyl(-40, 20 - PIN_HEAD + 0.6, PIN_X, PIN_Z, M3_PILOT)
    p -= _dip_relief() - cyl(0, 0, 8.0, ZO_M1 - 1, ZO_P0 + 1)          # trims the tongue's front; the pivot stays
    return p


def disc_standin():
    """The base's disc with its centre screw, and the three M3 heads inside the turret: for checks and pictures."""
    d = xcyl(XTB - 6.5, XTB, 0, ZC, DISC_R) + xcyl(XTB, XTB + 2.2, 0, ZC, 2.9)
    for y, z in disc_holes():
        d += xcyl(XT0, XT0 + 2.0, y, z, M3_HEAD)
    return d


# ---------------------------------------------------------------- forearm (fork over the elbow + wrist servo)
WRIST = Pos(0, 0, FD) * at(L2, -1)          # the wrist servo in the forearm


def _fore(r, x0=SWING):
    return rect(x0, L2, -r, r) + Pos(L2, 0) * Circle(r)


def forearm_outer():
    return prism(_fore(R), ZO_M1, ZO_P1)


def forearm_inner():
    return prism(_fore(R - WALL, SWING - 5.0), ZO_M1 - 0.01, FT0)


def forearm_body():
    outer, inner = forearm_outer(), forearm_inner()
    p = outer - inner
    p += box(SWING, SWING + 1.0, -R, R, ZN2, FT0)                                        # back wall, open below
    p += prism(Circle(EAR_R) + rect(0, SWING, -R, R), ZO_P0, ZO_P1)                     # the ear over the elbow
    yr = W / 2 + C
    s_ = lambda u: L2 - u
    rb = L2 + AX - 2.0
    add = box(SWING, rb, yr, yr + RIB, FD + 6.0, FT0) + box(SWING, rb, -yr - RIB, -yr, FD + 6.0, FT0)
    add += box(s_(-R), s_(-AX - C), -yr - RIB, yr + RIB, FD + TAB_Z1, FT0)              # ledge over the near tab
    add += box(s_(L - AX + C), s_(L - AX + E + C + 1.5), -yr - RIB, yr + RIB, FD + TAB_Z1, FT0)
    for x, y in FB_POSTS:
        add += cyl(x, y, 2.2, ZO_M1, FT0)                                                # round screw post, as printed
    p += add & (inner & outer)
    for u in (L / 2 - AX - HOLE / 2, L / 2 - AX + HOLE / 2):
        p -= cyl(s_(u), 0, PILOT, FD + TAB_Z1, FD + TAB_Z1 + 7.0)
    p -= prism(Pos(L2, 0) * Circle(BOSS_D / 2 + 0.4) + Pos(s_(LOBE_X), 0) * Circle(LOBE_D / 2 + 0.5)
               + rect(L2, s_(LOBE_X), -LOBE_D / 2 - 0.5, LOBE_D / 2 + 0.5), FT0 - 0.01, ZO_P1 + 0.01)
    p -= box(L2 + RN - WALL - 1.0, L2 + RN + 1.0, -4.0, 4.0, ZO_M1 - 0.01, 8.0)          # cable port at the wrist
    for x, y in FB_POSTS:
        p -= cyl(x, y, PILOT, ZO_M1 - 0.01, ZO_M1 + 8.0)
    p -= horn_slot(0, ZO_P0, ZO_P1)
    return p


def forearm_lid():
    p = prism(Circle(EAR_R) + rect(0, SWING, -R, R) + _fore(RN), ZO_M0, ZO_M1)
    p += cyl(0, 0, STUD_R, ZO_M1, STUD_TIP)
    r = RN - WALL - 0.15
    rim = prism(_fore(r, SWING + 0.3), ZO_M1, ZO_M1 + 2.2) - prism(_fore(r - 1.0, SWING - 1.0), ZO_M1 - 0.01, 5.0)
    rim -= box(L2 + 7.5, L2 + RN + 1, -4.6, 4.6, ZO_M1 - 0.01, 5.0)                      # leave the cable port open
    for x, y in FB_POSTS:
        rim -= box(SWING, x + POST + 0.3, y - POST - 0.3, y + POST + 0.3, ZO_M1 - 0.01, 5.0)
    p += rim
    for y in (-3.0, 3.0):                                                                # under the servo's bottom
        p += box(L2 - 14.0, L2 - 5.0, y - 0.6, y + 0.6, ZO_M1, FD - 0.3)
    p -= cyl(L2, 0, STUD_R + 0.15, ZO_M0 - 0.01, ZO_M1 + 0.01)                           # the hand's pivot stud
    for x, y in FB_POSTS:
        p -= cyl(x, y, SCREW_CLR, ZO_M0 - 0.01, ZO_M1 + 0.01)
    return p


# ---------------------------------------------------------------- hand (fork over the wrist + gripper)
def hand_body():
    """The pocket is drawn with the servo's long end towards +Y, then mirrored: the hump is on the -Y side, away from
    the rover when the arm reaches down on its working side. The gripper head is added after, in the final frame."""
    return mirror(_hand_body(), about=Plane.XZ) + _head()


def _hand_body():
    zt = HP1 - WALL                                # inner face of the shaft-side plate
    p = prism(Circle(EAR_R) + rect(0, XH0, -R, R), HP0, HP1)                   # the ear, with the horn slot
    p += prism(rect(XH0, XS0, YH0, YH1), zt, HP1)
    z0 = HM1
    p += box(XH0, XS0, YH0, YH0 + HW, z0, zt) + box(XH0, XS0, YH1 - HW, YH1, z0, zt)   # bottom and top walls
    p += box(XH0, XH0 + 1.0, YH0, YH1, ZN2, zt)                                         # back wall, open below
    p += box(XFW0, XS0, YH0, YH1, z0, zt)                                               # front wall
    yr0, yr1 = -AX - CG, L - AX + CG                                                     # servo body, across
    zs = ZG - W / 2 - CG
    p += box(XG0 + 6.0, XG0 + TAB_Z0 - CG, yr0 - RIB, yr0, zs, zt)                       # side rails
    p += box(XG0, XG0 + TAB_Z0 - CG, yr1, yr1 + RIB, zs, zt)
    for y in (-2.0, 12.0):                                                               # servo rests on these
        p += box(XG0 + 2.0, XG0 + 14.0, y - 0.9, y + 0.9, ZG + W / 2 + CG, zt)
    for xa, xb in ((XG0 + TAB_Z0 - CG - 2.0, XG0 + TAB_Z0 - CG), (XG0 + TAB_Z1 + CG, XG0 + TAB_Z1 + CG + 2.0)):
        p += box(xa, xb, yr1, YH1 - HW, zs, zt)                                          # grooves for the tabs
        # at the short end these two walls used to stop just past the tab and stood on the floor alone, 2 mm thick and
        # 25 mm tall: they snapped (2026-12-12). Now they run on to the side wall and are joined to it all the way up.
        p += box(xa, xb, YH0 + HW, yr0, zs, zt)
    p += box(XG0 + 6.0, XG0 + 7.6, YH0 + HW, yr0, zs, zt)                               # and the thin rail's free end is tied to the wall
    for x, y in H_POSTS:
        # screw posts: a block in the corner, only as deep as a screw needs (they were pillars the whole height of the
        # hand). Its underside slopes at 45 degrees from the side wall it stands against, so it prints without support.
        wall, free = (YH1 - HW, y - POST) if y > 0 else (YH0 + HW, y + POST)
        p += box(x - POST, x + POST, y - POST, y + POST, z0, z0 + POST_DEPTH)
        p += xprism(poly((wall, z0 + POST_DEPTH - 0.01), (free, z0 + POST_DEPTH - 0.01), (wall, z0 + POST_DEPTH + abs(wall - free))),
                    x - POST, x + POST)
    # fence and lip the lid's front edge tucks under
    p += box(XFW0 + 0.3, XS0, YH0, YH1, HM0, z0)
    p += yprism(poly((XFW0 + 0.3, HM0 + 1.3), (XFW0 + 0.3, HM0), (XFW0 - 1.0, HM0)), YH0, YH1)
    # no wall at all in the middle (the user's order): the servo's whole round boss, the bump beside it and the shaft
    # stand in the open, and the gear touches nothing but the shaft. What is left of the front wall is a strip each
    # side, behind each rail.
    p -= box(XFW0 - 1.1, XS0 + 0.01, -MID_OPEN, MID_OPEN, HM0 - 0.01, zt)
    for x, y in H_POSTS:
        p -= cyl(x, y, M3_PILOT, z0 - 0.01, z0 + 7.0)
    p -= horn_slot(0, HP0, HP1)
    return p


MID_OPEN = LOBE_X + LOBE_D / 2 + 0.65   # half width of the open middle of the front wall (9.3: clears the bump beside the boss)
RACK_Y1 = PR + 7.0                 # the rack's flat back, from the gear's axis
LANE_Y = (4.8, RACK_Y1 + 0.2)      # a rack's lane, across (the rack's tooth tips are at PR - 0.8 = 5.2)
HEAD_W = LANE_Y[1] + 1.6           # half width of the head


LIP_Y = 10.4                       # the strip of the outer wall that wraps round a lane's front starts here


def _head():
    """The gripper head, in the final frame. Each side of the gear: the outer wall, which comes round the front as a
    straight strip, the full height of the head (it prints straight up from the bed, nothing starts in the air). That
    L-shaped channel and the strip of front wall behind it are all that holds a rail: back, front and behind. The gear
    holds it from the fourth side. The middle is open from one side of the head to the other."""
    f0, f1 = HP1 - HEAD_H, HP1                     # they start on the bed when printing, so the cut is on the lid side
    yb = LANE_Y[1]
    head = None
    for s in (1, -1):
        side = box(XS0, XLIP, s * yb, s * HEAD_W, f0, f1) + box(XS1, XLIP, s * LIP_Y, s * yb, f0, f1)
        head = side if head is None else head + side
    return head


def hand_lid():
    return mirror(_hand_lid(), about=Plane.XZ)


def _hand_lid():
    xe = XFW0 + 0.15                                # front edge
    p = prism(Circle(EAR_R) + rect(0, XH0, -R, R) + rect(XH0, xe, YH0, YH1), HM0, HM1)
    p -= yprism(poly((xe - 1.3, HM0 - 0.01), (xe + 0.01, HM0 - 0.01), (xe + 0.01, HM0 + 1.3)), YH0 - 0.01, YH1 + 0.01)   # bevel under the lip
    p += cyl(0, 0, STUD_R, HM1, ZO_M1)
    for y in (-2.0, 12.0):                                                               # hold the servo down
        p += box(XG0 + 3.0, XG0 + 13.0, y - 0.9, y + 0.9, HM1, ZG - W / 2 - LID_GAP)
    p += box(24.0, 30.0, YH0 + HW + 0.15, YH0 + HW + 1.15, HM1, HM1 + 2.1)                # locating fins
    p += box(24.0, 30.0, YH1 - HW - 1.15, YH1 - HW - 0.15, HM1, HM1 + 2.1)
    for x, y in H_POSTS:
        p -= cyl(x, y, M3_CLR, HM0 - 0.01, HM1 + 0.01)
    return p


RACK_X0 = XS0 + 0.15


# Zigzag on the gripping face that MESHES when the claws close. Both claws are the same part, the second turned half a
# turn about the gear's axis, which swaps the face's two halves across its width. So one half carries ridges where the
# other half has grooves: a ridge of one claw always lands in a groove of the other. 45-degree flanks.
GRIP_TEETH, GRIP_PITCH, GRIP_DEPTH = 4, 2.4, 0.6   # ridges per half, their spacing, height above the flat face
GRIP_GAP = 0.1                     # each ridge this much smaller and each groove this much bigger than the nominal zigzag
GRIP_MID = 0.3                     # half width of the plain channel down the middle, between the two halves
CLAW_T = (5.0, 3.2)                # claw thickness at the root and at the tip
# Claws, third version (2026-12-12). The first broke where the claw stood on one rack tooth; the second had a second
# rail, webs and an end stop that made it a fight to assemble. The user's brief for this one: ONE smooth rail per claw,
# no stop, "the gear itself is the locking mechanism". So: a toothed rail, toothed from end to end, with a thick flat
# back; a web standing on that solid back (never on the teeth); a plain rectangular claw. The gear goes on the servo
# first, then each claw is pushed in from its own side and rolls the gear as it goes.
ROOT_H = 10.0                      # the claw's root and the web, above the gripping face
RACK_Z = (-26.0, ROOT_H)           # the rail, along its travel, from the gripping face: in mesh over the servo's whole turn
WEB_Y = (PR + 1.5, LIP_Y - 0.25)   # the web, across: on the rail's solid back (tooth roots at PR + 1.25), inside the strip
CLAW_Y = RACK_Y1                   # half width of the claw; its edge is level with the rail's back, which is the bed


def rack_finger():
    """One claw, drawn closed, on the +Y side of the gear and above its axis. Both claws are this same part (the other
    is turned half a turn about the gear's axis). It prints lying on the rail's back, the claw standing on its edge."""
    p_ = math.pi * MOD
    tan = math.tan(math.radians(20))
    ht = (p_ / 2 - 0.15) / 2
    y_tip, y_root, y_back = PR - 0.8 * MOD, PR + 1.25 * MOD, RACK_Y1
    z0, z1 = ZG + RACK_Z[0], ZG + RACK_Z[1]
    pts = [(z0, y_back), (z0, y_root)]
    k = math.ceil((RACK_Z[0] + 0.3 + ht + 1.25 * MOD * tan) / p_ - 0.5)
    while True:                                        # teeth from one end to the other; a gap is centred on z = ZG
        c = ZG + (k + 0.5) * p_
        if c + ht + 1.25 * MOD * tan > z1 - 0.3:
            break
        pts += [(c - ht - 1.25 * MOD * tan, y_root), (c - ht + 0.8 * MOD * tan, y_tip),
                (c + ht - 0.8 * MOD * tan, y_tip), (c + ht + 1.25 * MOD * tan, y_root)]
        k += 1
    pts += [(z1, y_root), (z1, y_back)]
    rack = Plane(origin=(RACK_X0 + 5.0, 0, 0), x_dir=(0, 0, 1), z_dir=(-1, 0, 0)) * extrude(poly(*pts), 5.0)
    xn, xf, xe = RACK_X0 + 5.0, XLIP + 0.5, XLIP + 0.5 + FINGER
    web = box(xn, xf, WEB_Y[0], WEB_Y[1], ZG, z1)
    t0, t1 = CLAW_T
    # full ROOT_H for the first millimetre, down at 45 degrees to the plate's thickness, then a gentle taper to the tip
    xa = xf + 1.0 + (ROOT_H - t0)
    claw = box(xf, xe, -CLAW_Y, CLAW_Y, ZG, ZG + ROOT_H)
    claw -= yprism(poly((xf + 1.0, ZG + ROOT_H + 0.01), (xf + 1.0, ZG + ROOT_H), (xa, ZG + t0), (xe + 0.01, ZG + t1),
                        (xe + 0.01, ZG + ROOT_H + 0.01)), -30, 30)
    # no window in the claw (the user's order: "just print it simple")
    # meshing zigzag near the tip: ridges stand out of the flat face, grooves are cut into it, the two halves swapped
    outline = box(xf, xe, -CLAW_Y, CLAW_Y, ZG - 2.0, ZG + 1.0)
    rdg, grv = GRIP_DEPTH - GRIP_GAP, GRIP_DEPTH + GRIP_GAP
    for half, (ya, yb) in ((0, (GRIP_MID, 30.0)), (1, (-30.0, -GRIP_MID))):
        for i in range(GRIP_TEETH):
            gx = xe - 1.0 - GRIP_PITCH * i
            xr_, xg_ = (gx, gx - GRIP_PITCH / 2) if half == 0 else (gx - GRIP_PITCH / 2, gx)
            claw += yprism(poly((xr_ - rdg, ZG + 0.01), (xr_ + rdg, ZG + 0.01), (xr_, ZG - rdg)), ya, yb) & outline
            claw -= yprism(poly((xg_ - grv, ZG - 0.01), (xg_ + grv, ZG - 0.01), (xg_, ZG + grv)), ya, yb)
    band0 = xe - 1.0 - GRIP_PITCH * (GRIP_TEETH - 0.5) - grv
    claw -= box(band0, xe + 0.01, -GRIP_MID, GRIP_MID, ZG - 0.01, ZG + grv)
    return rack + web + claw


def lower(part):
    """Half a turn about the pinion axis."""
    return Pos(0, 0, ZG) * Rot(180, 0, 0) * Pos(0, 0, -ZG) * part


# The first gear's hole (5.1 mm, as asked after 4.5 would not go on) slid on easily and then slipped on the shaft under
# load. The shaft's ridged part is about 4.8 to 4.9 across. So the hole is a little under that, with a funnel at the
# mouth: the gear's own screw pulls it fully on, the metal ridges cut their own grooves in the plastic, and that is
# what turns the gear.
# two gears on the plate (the user's order: one alone "can again end up in mess"): 4.75 (1 dimple) and 4.9 (2 dimples),
# both between the 4.5 that would not go on and the 5.1 that slipped. Printed holes come out a little under size.
PINION_BORES = (4.75, 4.9)
PINION_H, PINION_CAP = 4.6, 0.8              # height of the teeth, and of the plain cap above them the screw sits on
SHAFT_IN = SPL_H - BOSS_H - 0.3              # how far the shaft reaches into the gear, which sits 0.3 above the boss


def pinion_local(bore=PINION_BORES[0], marks=0):
    """Teeth from z=0 (0.3 above the servo's boss) to PINION_H, a plain cap above for the horn screw. The hole takes the
    whole ridged shaft. marks: that many small dimples on the cap, to tell the hole sizes apart. Prints teeth down."""
    z, m = TEETH, MOD
    rp, rb, ra, rf = PR, PR * math.cos(math.radians(20)), PR + m, PR - 1.25 * m
    inv = lambda a: math.tan(a) - a
    half = lambda r: math.pi / (2 * z) + inv(math.radians(20)) - inv(math.acos(min(1.0, rb / r)))
    pts = []
    rs = [rb + (ra - rb) * i / 6 for i in range(7)]
    for k in range(z):
        c = 2 * math.pi * k / z
        left = [(rf, c - half(rb))] + [(r, c - half(r)) for r in rs]
        right = [(r, c + half(r)) for r in reversed(rs)] + [(rf, c + half(rb))]
        pts += [(r * math.cos(a), r * math.sin(a)) for r, a in left + right]
    top = PINION_H + PINION_CAP
    p = prism(poly(*pts), 0, PINION_H) + cyl(0, 0, 4.0, PINION_H - 0.01, top)
    p -= cyl(0, 0, bore / 2, -0.01, SHAFT_IN + 0.1) + cyl(0, 0, 1.35, SHAFT_IN, top + 0.01)
    p -= Pos(0, 0, -0.01) * Cone(bore / 2 + 0.3, bore / 2, 0.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for i in range(marks):
        a = math.radians(50 * i)
        p -= cyl(2.8 * math.cos(a), 2.8 * math.sin(a), 0.45, top - 0.5, top + 0.01)
    return p


def pinion_set():
    """All the hole sizes as one block for the bed: smallest first, 1 to 5 dimples on the hub end (which prints up)."""
    out = None
    for i, b in enumerate(PINION_BORES):
        g = Pos(18.0 * (i % 3), 18.0 * (i // 3), 0) * (BED["pinion"] * pinion_local(b, i + 1 if len(PINION_BORES) > 1 else 0))
        out = g if out is None else out + g
    return out


PIN = Plane(origin=(XS0, 0, ZG), x_dir=(0, 1, 0), z_dir=(1, 0, 0)).location


# ---------------------------------------------------------------- putting it together
def arm_to_world(yaw=0.0):
    """World: Z up, the base's turning axis on Z, the top of its disc at z=0, the arm swings in the X-Z plane."""
    m = Plane(origin=(0, 0, 0), x_dir=(0, 0, 1), z_dir=(0, 1, 0)).location          # arm (x,y,z) -> world (y,z,x)
    return Rot(0, 0, yaw) * m * Pos(-XTB, 0, -ZC)


def joints(q1, q2, q3=0.0):
    """Upper arm, forearm and hand in the arm frame. q1=0: upper arm straight up; q2, q3 = 0: in line."""
    c, s = math.cos(math.radians(q1)), math.sin(math.radians(q1))
    up = Rot(0, 0, q1)
    fo = Pos(L1 * c, L1 * s, 0) * Rot(0, 0, q1 + q2)
    return up, fo, fo * Pos(L2, 0, 0) * Rot(0, 0, q3)


def printed():
    return {"turret_body": turret_body(), "turret_ear": turret_ear(),
            "upper_body": upper_body(), "upper_lid": upper_lid(), "forearm_body": forearm_body(),
            "forearm_lid": forearm_lid(), "hand_body": hand_body(), "hand_lid": hand_lid(),
            "jaw": rack_finger(), "pinion": pinion_local()}


# how each part lies on the bed (rotation applied to the part as drawn)
BED = {"turret_body": Rot(0, -90, 0), "turret_ear": Rot(0, -90, 0),
       "upper_body": Rot(180, 0, 0), "upper_lid": Rot(0, 0, 0), "forearm_body": Rot(180, 0, 0),
       "forearm_lid": Rot(0, 0, 0), "hand_body": Rot(180, 0, 0), "hand_lid": Rot(0, 0, 0),
       "jaw": Rot(-90, 0, 0), "pinion": Rot(0, 0, 0)}


def scene(P, q1=0.0, q2=0.0, q3=0.0, yaw=0.0, grip=0.0, lids=True, servos=True, wire=True):
    """Everything in the world frame: list of (name, kind, solid). grip: 0 closed .. 1 open."""
    A = arm_to_world(yaw)
    up, fo, ha = joints(q1, q2, q3)
    dz = grip * TRAVEL
    out = [("disc", "base", A * disc_standin()),
           ("turret_body", "print", A * P["turret_body"]), ("upper_body", "print", A * up * P["upper_body"]),
           ("forearm_body", "print", A * fo * P["forearm_body"]), ("hand_body", "print", A * ha * P["hand_body"]),
           ("jaw_a", "print", A * ha * Pos(0, 0, dz) * P["jaw"]),
           ("jaw_b", "print", A * ha * Pos(0, 0, -dz) * lower(P["jaw"])),
           ("pinion", "print", A * ha * PIN * Rot(0, 0, math.degrees(dz / PR)) * P["pinion"])]
    if lids:
        out += [("turret_ear", "print", A * P["turret_ear"]), ("upper_lid", "print", A * up * P["upper_lid"]),
                ("forearm_lid", "print", A * fo * P["forearm_lid"]), ("hand_lid", "print", A * ha * P["hand_lid"])]
    if servos:
        S, H = servo(wire=wire), horn()
        out += [("servo_shoulder", "servo", A * up * at(0, 1) * S), ("horn_shoulder", "horn", A * H),
                ("servo_elbow", "servo", A * up * at(L1, -1) * S), ("horn_elbow", "horn", A * fo * H),
                ("servo_wrist", "servo", A * fo * WRIST * S), ("horn_wrist", "horn", A * ha * Pos(0, 0, FD) * H),
                ("servo_grip", "servo", A * ha * GRIP * S)]
    return out


# ---------------------------------------------------------------- checks
STEPS = (0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.75, 1.0)


def play(host, part):
    """How far the part can move each way before it hits the host (mm). 0 = touching, 1.0 = nothing within 1 mm."""
    out = {}
    for name, d in (("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)),
                    ("+z", (0, 0, 1)), ("-z", (0, 0, -1))):
        free = 0.0
        for s_ in STEPS:
            if clash(host, Pos(d[0] * s_, d[1] * s_, d[2] * s_) * part) > 1e-3:
                break
            free = s_
        out[name] = free
    return out


def _row(name, host, part, note=""):
    c = clash(host, part)
    txt = "  ".join(f"{k} {v:.2f}" if v < 1.0 else f"{k} open" for k, v in play(host, part).items())
    print(f"  {name:22s} overlap {c:5.2f} mm3 | {txt} | {note}")
    return c < 0.01


def check_fits(P):
    S = servo()
    up, fo, ha = joints(0, 0, 0)
    upper = P["upper_body"] + P["upper_lid"]
    fore = P["forearm_body"] + P["forearm_lid"]
    hand = P["hand_body"] + P["hand_lid"]
    turret = P["turret_body"] + P["turret_ear"]
    wr = Pos(L2, 0, 0)
    print("\nSERVO FIT  (mm the servo can move before touching plastic; over 0.5 is loose unless a screw holds it)")
    ok = _row("shoulder servo", upper + turret, at(0, 1) * S, "2 screws hold -z")
    ok &= _row("elbow servo", upper + fo * fore, at(L1, -1) * S, "2 screws hold -z")
    ok &= _row("wrist servo", fore + wr * hand, WRIST * S, "2 screws hold -z")
    ok &= _row("gripper servo", hand, GRIP * S, "tab grooves; 3 mm left under the lid on purpose, packed with paper")
    print("\nJOINTS AND LIDS  (same scan)")
    ok &= _row("upper arm in turret", turret, upper)
    ok &= _row("forearm on upper arm", upper, fo * fore)
    ok &= _row("hand on forearm", fore, wr * hand)
    ok &= _row("upper arm lid", P["upper_body"] + turret + fo * fore, P["upper_lid"], "1 M3 in the middle + trapped by both forks")
    ok &= _row("turret loose ear", P["turret_body"] + upper + disc_standin(), P["turret_ear"],
               "stands on the disc, dovetail; an M3x20 pin stops +x")
    ok &= _row("forearm lid", P["forearm_body"] + Pos(-L1, 0, 0) * upper + wr * hand, P["forearm_lid"],
               "1 servo-bag screw at the back + trapped by the hand")
    ok &= _row("hand lid", P["hand_body"] + Pos(-L2, 0, 0) * fore, P["hand_lid"], "lip at the front + 2 M3 at opposite corners")
    ok &= _row("jaw, closed", hand, P["jaw"], "the pinion holds y")
    ok &= _row("jaw, open", hand, Pos(0, 0, TRAVEL) * P["jaw"])
    return ok


POSES = ((0, 0, 0, 0), (0, 0, 0, 1), (Q1_MAX, 0, 0, 0), (Q1_MIN, 0, 0, 1), (0, 90, 0, 0), (0, -90, 0, 1), (0, 0, 90, 0),
         (0, 0, -90, 1), (Q1_MAX, -90, 90, 0), (Q1_MIN, 90, -90, 0), (45, 60, 45, 0.5), (0, 90, 45, 0), (0, -90, -45, 0),
         (Q1_MAX, 68, 0, 1))
# a horn sits on its servo's shaft and the pinion is pressed on one: those pairs overlap by design
ALLOWED = {frozenset(p) for p in (("pinion", "jaw_a"), ("pinion", "jaw_b"), ("pinion", "servo_grip"),
                                  ("servo_shoulder", "horn_shoulder"), ("servo_elbow", "horn_elbow"),
                                  ("servo_wrist", "horn_wrist"))}


def check_clashes(P):
    print(f"\nPART-TO-PART OVERLAP in {len(POSES)} poses (shoulder, elbow, wrist, gripper)")
    worst = 0.0
    for q1, q2, q3, g in POSES:
        sc = scene(P, q1, q2, q3, 0, g)
        bbs = [s.bounding_box() for _, _, s in sc]
        hits = []
        for i in range(len(sc)):
            for j in range(i + 1, len(sc)):
                if frozenset((sc[i][0], sc[j][0])) in ALLOWED:
                    continue
                a, b = bbs[i], bbs[j]
                if (a.max.X < b.min.X or b.max.X < a.min.X or a.max.Y < b.min.Y or b.max.Y < a.min.Y
                        or a.max.Z < b.min.Z or b.max.Z < a.min.Z):
                    continue
                v = clash(sc[i][2], sc[j][2])
                if v > 0.01:
                    hits.append(f"{sc[i][0]} x {sc[j][0]} {v:.2f} mm3")
                    worst = max(worst, v)
        print(f"  shoulder {q1:4d}  elbow {q2:4d}  wrist {q3:4d}  grip {g:3.1f}: "
              + ("clear" if not hits else "; ".join(hits)))
    return worst < 0.01


def check_torque(P):
    """Arm stretched straight out, level: the worst case for every joint."""
    _, fo, ha = joints(0, 0, 0)
    items = []
    for n, loc in (("upper_body", None), ("upper_lid", None), ("forearm_body", fo), ("forearm_lid", fo),
                   ("hand_body", ha), ("hand_lid", ha), ("jaw", ha), ("jaw", ha), ("pinion", ha * PIN)):
        p = P[n] if loc is None else loc * P[n]
        items.append((n, print_g(p), p.center(CenterOf.MASS).X))
    S = servo()
    items.append(("elbow servo", SERVO_G, (at(L1, -1) * S).center(CenterOf.MASS).X))
    items.append(("wrist servo", SERVO_G, (fo * WRIST * S).center(CenterOf.MASS).X))
    items.append(("gripper servo", SERVO_G, (ha * GRIP * S).center(CenterOf.MASS).X))
    items.append(("4 cables + screws", 7.0, (L1 + L2) * 0.5))
    grip_x = L1 + L2 + XLIP + 0.5 + FINGER - 6.0
    print("\nTORQUE, arm level and straight  (printed weights estimated for 2 wall loops and 15 % grid infill)")
    for n, g, x in items:
        print(f"  {n:18s} {g:5.1f} g at {x:6.1f} mm")
    print(f"  moving arm {sum(g for _, g, _ in items):.0f} g, reach from shoulder to grip {grip_x:.0f} mm")
    res = {}
    for joint, x0 in (("shoulder", 0.0), ("elbow", L1), ("wrist", L1 + L2)):
        t = sum(g * (x - x0) for _, g, x in items if x > x0 + 12) / 10 / 1000        # kg-cm
        per10 = 10 * (grip_x - x0) / 10 / 1000
        res[joint] = t
        print(f"  {joint:8s} {t:.2f} kg-cm empty = {100 * t / STALL:3.0f}% of stall at 4.8 V, {100 * t / 2.2:3.0f}% "
              f"at 6.6 V; each 10 g in the gripper adds {100 * per10 / STALL:.0f}%")
    res.update(reach=grip_x, grams=sum(g for _, g, _ in items))
    one = sum((print_g(P[n], SKIN / 2) if n in P else g) * x for n, g, x in items) / 10 / 1000
    print(f"  with 1 wall loop instead of 2 in the slicer, the shoulder would be at {100 * one / STALL:.0f}% (4.8 V), "
          f"{100 * one / 2.2:.0f}% (6.6 V)")
    return res


PLUG = (7.6, 2.6)            # the servo lead's plug, across


def check_wiring(P):
    ok = True
    print("\nWIRING SPACE  (a servo lead is 3 wires, about 3.6 x 1.2 mm; its plug is 7.6 x 2.6 mm)")
    for name, a, b in (("port at each tip of the upper arm", 8.0, 8.0 - Z_LID1),
                       ("port at the forearm's wrist end", 8.0, 8.0 - ZO_M1),
                       ("window in the back of the forearm", 2 * (RN - WALL), ZN2 - ZO_M1),
                       ("window in the back of the hand", YH1 - YH0 - 2 * HW, ZN2 - HM1),
                       ("slot at the back of the turret", 4.0, 10.0),
                       ("channel each side of the servos, upper arm", R - WALL - W / 2 - C - RIB, Z_TOPW0 - Z_LID1),
                       ("turn past a servo's end into that channel", R - WALL - math.hypot(AX + E, W / 2) + E, TAB_Z0),
                       ("room under the wrist servo, forearm", 2 * (RN - WALL), FD - ZO_M1)):
        fits = min(a, b) >= PLUG[1] + 0.4 and max(a, b) >= PLUG[0] + 0.3
        ok &= fits
        print(f"  {name:44s} {a:4.1f} x {b:4.1f} mm   {'plug passes' if fits else 'PLUG DOES NOT PASS'}")
    # the drawn cables against every part, arm straight
    sc = scene(P, 0, 0, 0, 0, 0.0, wire=False)
    A = arm_to_world(0)
    print("  cables drawn 1.9 mm thick, arm straight: overlap with any part or servo")
    for name, pts in cable_paths().items():
        t = A * tube(pts, 0.95)
        bb = t.bounding_box()
        hits = []
        for n, _, sol in sc:
            b = sol.bounding_box()
            if (bb.max.X < b.min.X or b.max.X < bb.min.X or bb.max.Y < b.min.Y or b.max.Y < bb.min.Y
                    or bb.max.Z < b.min.Z or b.max.Z < bb.min.Z):
                continue
            v = clash(t, sol)
            if v > 0.05:
                hits.append(f"{n} {v:.1f} mm3")
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        joints_crossed = {"gripper": 3, "wrist": 2, "elbow": 1, "shoulder": 1}[name]
        slack = joints_crossed * RN * math.pi / 2
        ok &= not hits
        print(f"    {name:9s} {'clear' if not hits else '; '.join(hits):34s} run to the turret's slot {length:4.0f} mm "
              f"+ {slack:.0f} mm slack for the joints")
    # the space the cable sweeps round each joint, at every angle
    ring = lambda x0, zb: ((cyl(x0, 0, RN + 1.9, zb, 7.5) - cyl(x0, 0, RN + 0.3, zb - 1, 8.5))
                           & box(x0, x0 + 40, -40, 40, zb - 1, 9))
    upper = P["upper_body"] + P["upper_lid"]
    fore = P["forearm_body"] + P["forearm_lid"]
    hand = P["hand_body"] + P["hand_lid"]
    worst = 0.0
    for q in range(-90, 91, 15):
        worst = max(worst, clash(ring(L1, 0.5), upper), clash(ring(L1, 0.5), Pos(L1, 0, 0) * Rot(0, 0, q) * fore),
                    clash(ring(L2, -1.0), fore), clash(ring(L2, -1.0), Pos(L2, 0, 0) * Rot(0, 0, q) * hand))
    ok &= worst < 0.05
    print(f"  wrap space round the elbow and wrist, joint swept -90..90 in 15-degree steps: "
          f"{'clear' if worst < 0.05 else f'BLOCKED, {worst:.1f} mm3'}")
    return ok


def _hit(la, lb):
    v = 0.0
    for a in la:
        ba = a.bounding_box()
        for b in lb:
            bb = b.bounding_box()
            if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or bb.max.Y < ba.min.Y
                    or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
                continue
            v += clash(a, b)
    return v


def check_sweep(P):
    """Every joint through its whole travel, alone and in combination, jaws open (widest)."""
    S = servo()
    T = [P["turret_body"], P["turret_ear"], disc_standin()]
    U = [P["upper_body"], P["upper_lid"], at(0, 1) * S, at(L1, -1) * S]
    F = [P["forearm_body"], P["forearm_lid"], WRIST * S]
    H = [P["hand_body"], P["hand_lid"], GRIP * S, Pos(0, 0, TRAVEL) * P["jaw"], Pos(0, 0, -TRAVEL) * lower(P["jaw"])]
    mv = lambda loc, parts: [loc * x for x in parts]
    fine, mid, coarse = range(-90, 91, 15), range(-90, 91, 30), range(-90, 91, 45)
    s_fine, s_mid, s_coarse = (range(Q1_MIN, Q1_MAX + 1, k) for k in (15, 30, 45))
    print("\nROTATION SWEEP")
    ok = True
    for name, A_, B_, loc, rng in (("shoulder", T, U, lambda q: Rot(0, 0, q), s_fine),
                                   ("elbow", U, F, lambda q: Pos(L1, 0, 0) * Rot(0, 0, q), fine),
                                   ("wrist", F, H, lambda q: Pos(L2, 0, 0) * Rot(0, 0, q), fine)):
        bad = [q for q in rng if _hit(A_, mv(loc(q), B_)) > 0.01]
        ok &= not bad
        print(f"  {name:8s} alone, {rng[0]}..{rng[-1]} every 15 degrees: "
              + ("clear all the way" if not bad else f"TOUCHES at {bad}"))
    bad = []
    for q1 in s_mid:
        for q2 in mid:
            up, fo, _ = joints(q1, q2)
            if _hit(T, mv(fo, F)) > 0.01:
                bad.append((q1, q2))
    print(f"  forearm against the turret, {len(mid) ** 2} shoulder/elbow combinations: "
          + ("never touch" if not bad else f"touch at (shoulder, elbow) {bad}"))
    bad = []
    for q2 in mid:
        for q3 in mid:
            _, fo, ha = joints(0, q2, q3)
            if _hit(U, mv(ha, H)) > 0.01:
                bad.append((q2, q3))
    print(f"  hand against the upper arm, {len(mid) ** 2} elbow/wrist combinations: "
          + ("never touch" if not bad else f"touch at (elbow, wrist) {bad}"))
    bad = []
    for q1 in s_coarse:
        for q2 in coarse:
            for q3 in coarse:
                _, _, ha = joints(q1, q2, q3)
                if _hit(T, mv(ha, H)) > 0.01:
                    bad.append((q1, q2, q3))
    print(f"  hand against the turret, {len(coarse) ** 3} shoulder/elbow/wrist combinations: "
          + ("never touch" if not bad else f"touch at (shoulder, elbow, wrist) {bad}"))
    return ok


def export(P):
    d = OUT / "stl"
    d.mkdir(parents=True, exist_ok=True)
    for f in d.glob("*.stl"):
        f.unlink()
    todo = {n: BED[n] * p for n, p in P.items() if n != "pinion"}
    todo["jaw_2"] = todo["jaw"]
    for i, b in enumerate(PINION_BORES):
        todo[f"gear_hole_{b:.2f}"] = BED["pinion"] * pinion_local(b, i + 1 if len(PINION_BORES) > 1 else 0)
    print("\nPRINTED PARTS as they lie on the bed")
    for n, p in todo.items():
        bb = p.bounding_box()
        p = Pos(-bb.min.X, -bb.min.Y, -bb.min.Z) * p
        export_stl(p, str(d / f"{n}.stl"), tolerance=0.02, angular_tolerance=0.2)
        print(f"  {n:18s} {bb.size.X:5.1f} x {bb.size.Y:5.1f} x {bb.size.Z:5.1f} mm   about {print_g(p):4.1f} g "
              f"(with 1 wall loop {print_g(p, SKIN / 2):4.1f} g)")
    return d


BED_SIZE, BED_GAP = 176.0, 5.0       # Bambu A1 mini, with room for a brim round each part
PLATE = [["upper_body", "forearm_body"], ["hand_body", "turret_body", "turret_ear", "jaw"],
         ["forearm_lid", "upper_lid"], ["hand_lid", "jaw", "gears"]]


# printed first, alone, to try the real servo, horn and shaft before the rest: this one part has a servo pocket
# (the wrist's, the same pocket as the shoulder's and elbow's) and a horn slot; the gears try the shaft fit
FIT_PLATE = [["forearm_body", "gears"]]
# everything for the first arm except the forearm body, which is already printed
# the second hand: body, lid, two claws, three gears (one per hole size)
HAND2_PLATE = [["hand_body", "hand_lid"], ["jaw", "jaw", "gears"]]
REST_PLATE = [["upper_body", "hand_lid"], ["hand_body", "turret_body", "turret_ear", "jaw"],
              ["forearm_lid", "upper_lid"], ["jaw", "gears"]]


def plate(P, rows=None, name="mini_arm_one_arm"):
    """Parts on one A1 mini bed, each lying the way it prints: one 3MF for Bambu Studio. Default: one whole arm."""
    parts = {n: BED[n] * p for n, p in P.items()}
    parts["gears"] = pinion_set()
    placed, y = [], 0.0
    for row in rows or PLATE:
        x, h = 0.0, 0.0
        for n in row:
            bb = parts[n].bounding_box()
            placed.append((n, Pos(x - bb.min.X, y - bb.min.Y, -bb.min.Z) * parts[n]))
            x += bb.size.X + BED_GAP
            h = max(h, bb.size.Y)
        y += h + BED_GAP
    w = max(q.bounding_box().max.X for _, q in placed)
    d = max(q.bounding_box().max.Y for _, q in placed)
    assert w <= BED_SIZE and d <= BED_SIZE, f"plate is {w:.0f} x {d:.0f}: too big for the bed"
    m = Mesher()
    for _, q in placed:
        m.add_shape(Pos(-w / 2, -d / 2, 0) * q)
    path = OUT / f"{name}.3mf"
    m.write(str(path))
    print(f"\nPLATE {path}: {len(placed)} parts, {w:.0f} x {d:.0f} mm of the {BED_SIZE:.0f} mm bed")
    return path


# ---------------------------------------------------------------- pictures (small z-buffer renderer)
COL = {"print": (0.90, 0.89, 0.86), "servo": (0.22, 0.24, 0.29), "horn": (0.97, 0.97, 0.97),
       "cable": (0.93, 0.45, 0.10), "base": (0.55, 0.62, 0.70)}


def tess(solid, tol=0.12):
    v, t = solid.tessellate(tol, 0.3)
    return np.array([(p.X, p.Y, p.Z) for p in v], float), np.array(t, int)


def tube(pts, r=1.0):
    out = None
    for a, b in zip(pts, pts[1:]):
        d = [b[i] - a[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in d))
        if n < 1e-6:
            continue
        seg = Plane(origin=a, z_dir=tuple(c / n for c in d)) * Cylinder(r, n, align=(Align.CENTER, Align.CENTER, Align.MIN))
        seg += Pos(*b) * Sphere(r)
        out = seg if out is None else out + seg
    return out


def render(items, az, el, path, size=(1500, 1100), ss=2, title=None):
    """items: (solid, rgb). Orthographic view from azimuth/elevation (degrees), Z up."""
    a, e = math.radians(az), math.radians(el)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.cross([0, 0, 1.0], d)
    right /= np.linalg.norm(right)
    up = np.cross(d, right)
    light = 0.35 * right + 0.55 * up + 0.75 * d
    light /= np.linalg.norm(light)
    meshes = [(*tess(s), rgb) for s, rgb in items]
    allv = np.vstack([m[0] for m in meshes])
    px, py = allv @ right, allv @ up
    Wp, Hp = size[0] * ss, size[1] * ss
    sc = 0.9 * min(Wp / (px.max() - px.min()), Hp / (py.max() - py.min()))
    cx, cy = (px.max() + px.min()) / 2, (py.max() + py.min()) / 2
    img = np.ones((Hp, Wp, 3)) * np.array([0.965, 0.968, 0.975])
    zb = np.full((Hp, Wp), -1e9)
    idb = np.zeros((Hp, Wp), int)
    for mi, (V, T, rgb) in enumerate(meshes, 1):
        X = (V @ right - cx) * sc + Wp / 2
        Y = Hp / 2 - (V @ up - cy) * sc
        Z = V @ d
        nrm = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])
        ln = np.linalg.norm(nrm, axis=1)
        ln[ln == 0] = 1
        shade = 0.38 + 0.62 * np.abs((nrm / ln[:, None]) @ light)
        rgb = np.array(rgb)
        for i, (ia, ib, ic) in enumerate(T):
            x0, y0, x1, y1, x2, y2 = X[ia], Y[ia], X[ib], Y[ib], X[ic], Y[ic]
            den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(den) < 1e-9:
                continue
            xa, xb = max(int(min(x0, x1, x2)), 0), min(int(max(x0, x1, x2)) + 1, Wp - 1)
            ya, yb = max(int(min(y0, y1, y2)), 0), min(int(max(y0, y1, y2)) + 1, Hp - 1)
            if xa > xb or ya > yb:
                continue
            gx, gy = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
            w0 = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / den
            w1 = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / den
            w2 = 1 - w0 - w1
            z = w0 * Z[ia] + w1 * Z[ib] + w2 * Z[ic]
            sub = zb[ya:yb + 1, xa:xb + 1]
            m = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4) & (z > sub)
            if m.any():
                sub[m] = z[m]
                img[ya:yb + 1, xa:xb + 1][m] = rgb * shade[i]
                idb[ya:yb + 1, xa:xb + 1][m] = mi
    edge = np.zeros((Hp, Wp), bool)
    for ax in (0, 1):
        e_ = (np.abs(np.diff(zb, axis=ax)) > 1.2) | (np.diff(idb, axis=ax) != 0)
        if ax == 0:
            edge[1:, :] |= e_
            edge[:-1, :] |= e_
        else:
            edge[:, 1:] |= e_
            edge[:, :-1] |= e_
    img[edge] *= 0.32
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize(size, Image.LANCZOS)
    if title:
        ImageDraw.Draw(im).text((24, 20), title, fill=(40, 44, 52))
    path.parent.mkdir(parents=True, exist_ok=True)
    im.save(path)
    return path


def cable_paths():
    """Where the four servo cables run with the arm straight: points in the arm frame, servo to turret notch.
    In the upper arm they rise beside the servo's end and run in the side channels above the cable belt; in the
    forearm they run under the wrist servo."""
    e, w = L1, L1 + L2
    yc, xg = 9.0, 8.0                                   # side channel; the gap past a servo's end

    def upper(side, z, y):                              # elbow port -> one side channel -> shoulder port
        return [(e + RN + 1.0, y, 4.0), (e + xg, y, 4.0), (e + xg, y, z), (e + xg, side * yc, z),
                (-xg, side * yc, z), (-xg, y, z), (-xg, y, 6.5), (-RN - 1.5, y, 6.5)]

    def out(y, k):                                      # shoulder port -> down into the drum -> out of its slot
        nx = XT1 - 1.2 - 2.1 * k
        return [(-RN - 2.6, y, 6.8), (nx, -10.0, ZC), (nx, -RD - 6.0, ZC)]

    grip = [(w + XG0 + 2.5, 8.0, ZG), (w + XG0 + 2.5, 10.0, 4.0), (w + XH0 - 1.0, 9.5, 3.0),
            (w + RN + 1.0, -2.5, 3.0), (w + 8.3, -2.5, 3.0), (w + 8.3, -2.5, 0.0), (w + 4.0, 5.2, 0.0),
            (e + SWING + 2.0, 5.2, 0.0), (e + SWING + 0.6, 4.0, 1.5)] + upper(-1, 13.5, -2.9) + out(-2.9, 0)
    wrist = [(w + AX + 0.5, 0.0, FD + 2.5), (w + 8.3, 0.0, FD + 2.5), (w + 8.3, 0.0, 2.4), (w + 4.0, 5.2, 2.4),
             (e + SWING + 2.0, 5.2, 2.4), (e + SWING + 0.8, 4.5, 2.6)] + upper(1, 13.5, 2.9) + out(2.9, 1)
    elbow = [(e + AX + 0.5, 0.0, 2.5), (e + xg, -0.9, 2.5), (e + xg, -0.9, 14.9), (e + xg, -yc, 14.9),
             (-xg, -yc, 14.9), (-xg, -0.9, 14.9), (-xg, -0.9, 6.5), (-RN - 1.5, -0.9, 6.5)] + out(-0.9, 2)
    shoulder = [(-AX - 1.4, 0.0, 2.5), (-8.6, 0.9, 6.5), (-RN - 1.5, 0.9, 6.5)] + out(0.9, 3)
    return {"gripper": grip, "wrist": wrist, "elbow": elbow, "shoulder": shoulder}


def cables(r=1.0):
    """The four cables as solids in the world frame (arm straight up)."""
    A = arm_to_world(0)
    return [A * tube(p, r) for p in cable_paths().values()]


def pictures(P):
    d = OUT
    made = []
    col = lambda kind: COL[kind]
    sc = scene(P, 30, 55, 30, -30, 0.7)
    made.append(render([(s, col(k)) for _, k, s in sc], 38, 22, d / "arm_view.png",
                       title="Mini arm on the rotating base's disc (blue): shoulder, elbow, wrist, gripper"))
    sc = scene(P, 0, 0, 0, 0, 0.0, lids=False)
    made.append(render([(s, col(k)) for _, k, s in sc] + [(c, COL["cable"]) for c in cables()], -90, 6,
                       d / "arm_inside.png", size=(1100, 1500),
                       title="Lids off: servos (dark) in their pockets, cables (orange) in their channels"))
    hand = ("hand", "jaw", "pinion", "servo_grip")
    sc = scene(P, 0, 0, 0, 0, 0.6)
    made.append(render([(s, col(k)) for n, k, s in sc if n.startswith(hand)], -52, 18, d / "gripper.png",
                       title="Gripper, part open: two identical claws, flat faces with zigzag teeth"))
    made.append(render([(BED["jaw"] * P["jaw"], COL["print"])], -55, 30, d / "jaw.png", size=(900, 800),
                       title="One claw as it prints: the rail on its back, the claw standing on its edge"))
    x = y = rowh = 0.0
    lay = []
    for n in ("turret_body", "turret_ear", "upper_body", "upper_lid", "forearm_body", "forearm_lid",
              "hand_body", "hand_lid", "jaw", "jaw", "pinion"):
        p = BED[n] * P[n]
        bb = p.bounding_box()
        if x + bb.size.X > 170:
            x, y, rowh = 0.0, y + rowh + 8, 0.0
        lay.append((Pos(x - bb.min.X, y - bb.min.Y, -bb.min.Z) * p, COL["print"]))
        x += bb.size.X + 8
        rowh = max(rowh, bb.size.Y)
    made.append(render(lay, -60, 48, d / "print_layout.png", title="Every printed part, lying the way it prints"))
    return made


def main():
    quick = "quick" in sys.argv
    P = printed()
    ok = check_fits(P)
    ok &= check_clashes(P)
    ok &= check_wiring(P)
    ok &= check_sweep(P)
    strong = check_torque(P)["shoulder"] < STALL * 0.6
    stl = export(P)
    plate(P)
    plate(P, FIT_PLATE, "fit_check_forearm")
    print("\nFLOATING REGIONS (anything that would start printing in mid-air)")
    for f in sorted(stl.glob("*.stl")):
        bad = islands.floating(f)
        ok &= not bad
        if bad:
            print(f"  {f.stem}: FLOATING {bad[:3]}")
    print("  none" if ok else "  see above")
    plate(P, REST_PLATE, "rest_of_first_arm")
    print(f"\nSTLs in {stl}")
    if not quick:
        for f in pictures(P):
            print("picture", f)
    print("\nFITS AND CLEARANCES PASS" if ok else "\nA FIT OR CLEARANCE CHECK FAILED: see above")
    if not strong:
        print("SHOULDER IS OVER 60% OF STALL WITH THE ARM EMPTY")


if __name__ == "__main__":
    main()
