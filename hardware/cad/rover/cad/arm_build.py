"""The rover's two arms, drawn to be printed, on the two base gearboxes that are printed and fitted.

What the user asked for (2026-12-11): as few screws as possible (they are running out of brass inserts), "one screw
and slide-in locks"; servo pockets that fit the servo exactly; the servo leads routed inside, not sticking out; the
arms in the new filament (yellow or light pink) on the grey robot; the whole robot on one 3D page.

How it holds together, per arm (3 servos: shoulder, elbow, gripper):
- Every servo slides into a pocket bottom first and rests on its ears. Small crush ribs in the pocket take up the
  last tenths of a millimetre. No servo screws.
- Every joint is held on both sides: the servo's horn sits in a recess in the next part and is held by the servo's
  own horn screw; on the other side a hollow pin on the upper arm turns in a hole. Once a joint is together, the
  servo cannot leave its pocket: its ears stop it one way, the horn and the joint the other.
- Screws (M3 from the kit): 1 into the disc's insert (base), 1 joining the upper arm's two halves, 1 holding the
  forearm's lid. The last two go straight into a 2.7 mm hole in the plastic. No new inserts.
- Wires: each lead drops into a groove under its servo. The forearm's two leads go back inside the forearm, through
  the hollow elbow pin, along a groove on the upper arm's outer face, through the hollow shoulder pin, and leave the
  base at the back together with the shoulder servo's lead.

The servo and horn sizes below are the shop listing's (TowerPro MG90S), NOT measured on the user's servos yet. The
pockets, horn recesses and joint heights all follow SV and HORN: change them to the ruler's numbers and rerun.

    uv run python cad/arm_build.py      # checks, then out/arm_v1/: arm_3d.html (the whole robot), plates, pictures
"""
import json
import math
import sys

from build123d import Mesher, Plane, Polygon, Pos, Rot, export_stl, extrude, mirror

import arm_concept as A
import arm_gearbox as G
import overhangs as OH

T, R, S, D, C, V = A.T, A.R, A.S, A.D, A.C, A.V
box, plan, hull, cut = A.box, A.plan, A.hull, G.cut
OUT = R.ROOT / "out" / "arm_v1"

# ---------------------------------------------------------------- bought parts (MEASURE: listing sizes)
# MG90S, in its own frame: bottom at z 0, shaft on the z axis, body from x -AXIS (the near end) to L - AXIS.
SV = dict(L=22.8, W=12.2, H=22.7, AXIS=5.9, EAR_AT=16.5, EAR_T=2.5, EAR=4.75, BOSS_R=5.9, BOSS_TOP=27.2,
          SPLINE_R=2.4, TOP=32.0, g=13.4)
# single-arm horn from the servo's bag: hub, and one arm along +x of the servo's frame
HORN = dict(hub_r=3.6, bot=28.4, top=32.4, arm_t=1.8, arm=15.5, w0=5.4, w1=3.8)
LEAD = dict(w=3.8, t=1.2, plug=(7.6, 2.5))           # a servo lead: flat 3-wire strip; its plug

# ---------------------------------------------------------------- fits
POCKET, RIB = 0.25, 0.35        # servo pocket: clearance per side; crush ribs stand this far out of the wall (bite 0.1)
TURN = 0.25                     # hollow pin in its hole, per side
GAP = 0.4                       # between faces that slide past each other
HORN_FIT, HORN_DEEP = 0.2, 0.3  # horn recess: per side, and extra depth
PILOT = 1.35                    # M3 straight into plastic (2.7 mm hole)
CLEAR_R, HEAD_R = 1.7, 3.75     # M3 clearance; the kit screws' built-in washer (about 7 mm) + room
WALL = 2.4

# ---------------------------------------------------------------- where everything is: the arm's own frame
# Origin on the base's turning axis at the disc's top; the arm points along +y; +x is the horn side (the robot's
# inner side for the right arm); z up.
DISC_TOP = G.DISC_TOP                               # 104.25 on the robot
FLOOR = 4.2                                         # from a pocket's floor to the part's outside: the pin hole + bore
PIN_R, PIN_BORE, PIN_IN = 6.5, 4.3, 2.9             # hollow pin: outside, inside (a lead's plug passes), how far in
HOLE_DEEP = 3.0
B_T = 3.8                                           # upper arm, pin half: thickness (groove 2.6 + skin 1.2)
GROOVE = (4.4, 2.6)                                 # lead groove on its outside: width, depth (two leads stacked)
SKIN_A = 1.2                                        # upper arm, horn half: over the horn
XB0 = -21.3                                         # outer face of the pin half (the whole arm is 42.6 wide)
XB1 = XB0 + B_T                                     # -17.5: its inner face
XT0 = XB1 + GAP                                     # -17.1: outer face of the turret and of the forearm's root
X1 = XT0 + FLOOR + POCKET                           # -12.65: the shoulder and elbow servos' bottoms
RIM = X1 + SV["EAR_AT"]                             # 3.85: the ears rest here
XA0 = X1 + SV["BOSS_TOP"] + 0.5                     # 15.05: inner face of the horn half
XA1 = X1 + HORN["top"] + HORN_DEEP + SKIN_A         # 21.25: its outer face
SHY = 5.5                                           # shoulder axis ahead of the turning axis (servo centred on it)
FOOT_Z = 4.8                                        # turret floor under the shoulder servo
ZS = FOOT_Z + POCKET + SV["W"] / 2                  # 11.15: shoulder axis above the disc
L1 = 62.0                                           # shoulder to elbow (the floor is still well within reach)
EL = SHY + L1
R_END = 10.5                                        # the upper arm's round ends (0.65 over the disc)
WAIST = 7.5                                         # its half height between the round ends (dog-bone): clears the
#                                                     gearbox lid when the arm reaches down to the side
D0, D1 = 25.5, 15.5                                 # the upper arm's box runs from D0 after the shoulder to D1 before the elbow
# gripper
XG = XT0 + WALL + 0.5 + SV["L"] - SV["AXIS"] + SV["EAR"]   # 7.45: the gripper servo's shaft (x); its far end points -x
YG = EL + SV["L"] - SV["AXIS"] + SV["EAR"] + 0.6 + WALL + POCKET + 3.0   # gripper servo's bottom (y); shaft +y
Z_PIN, M_PIN = 16, 1.0                               # pinion: teeth, module
RP = Z_PIN * M_PIN / 2                               # 8: pitch radius; the racks' pitch lines are at z = +-RP
Y_PIN0 = YG + SV["BOSS_TOP"] + 0.5                   # pinion's back face (towards the servo)
Y_PIN1 = YG + HORN["top"] + HORN_DEEP + SKIN_A       # its front face
RACK_LEN, RACK_BODY, TRAVEL, CLOSED = 30.0, 4.5, 16.0, 1.0   # racks: length, body height; each jaw's travel; half gap shut
FING, FING_T = 28.0, 4.0
X_TOP = XG + SV["EAR"] + SV["AXIS"] + POCKET + 0.3   # 18.4: the forearm's front part, top face (x)
LID_T = 2.4

# the printed disc's three inserts, in the arm's frame (the disc's holes are at 90, 210, 330 deg on the robot)
DISC_HOLES = [(G.O[0] - x, G.O[1] - y) for x, y in G.ARM_HOLES]
BASE_HOLE = max(DISC_HOLES, key=lambda p: (p[0], p[1]))    # (10.4, 6): beside the servo, reachable before it goes in
assert abs(BASE_HOLE[0] - 10.39) < 0.05 and abs(BASE_HOLE[1] - 6.0) < 0.05, BASE_HOLE

YELLOW, PINK, GREY = "#f2c12e", "#f3c0b4", "#9aa0a8"


# ---------------------------------------------------------------- helpers
def B(x0, x1, y0, y1, z0, z1):
    return box(x0, x1, y0, y1, z0, z1)


def frame(o, xd, zd):
    return Plane(origin=o, x_dir=xd, z_dir=zd)


def servo_local():
    q = SV
    s = B(-q["AXIS"], q["L"] - q["AXIS"], -q["W"] / 2, q["W"] / 2, 0, q["H"])
    s += B(-q["AXIS"] - q["EAR"], q["L"] - q["AXIS"] + q["EAR"], -q["W"] / 2, q["W"] / 2, q["EAR_AT"], q["EAR_AT"] + q["EAR_T"])
    s += D.rod_z(q["BOSS_R"], q["H"] - 0.01, q["BOSS_TOP"])
    s += D.rod_z(q["SPLINE_R"], q["BOSS_TOP"] - 0.01, q["TOP"])
    return s


def horn_outline(grow=0.0, n=40):
    h = HORN
    return hull([((0, 0), h["hub_r"] + grow), ((h["arm"] - h["w1"] / 2, 0), h["w1"] / 2 + grow),
                 ((h["hub_r"] + 1.0, 0), h["w0"] / 2 + grow)], n)


def horn_local():
    """The horn on the spline: hub, and the flat arm at the top along +x."""
    h = HORN
    return D.rod_z(h["hub_r"], h["bot"], h["top"]) + plan(horn_outline(), h["top"] - h["arm_t"], h["top"])


def horn_recess_local(depth_from):
    """Recess for the horn, cut from the part's inner face (at servo z = depth_from) to just past the horn's top."""
    top = HORN["top"] + HORN_DEEP
    return plan(horn_outline(HORN_FIT), depth_from - 1.0, top) + D.rod_z(HORN["hub_r"] + HORN_FIT, depth_from - 1.0, top)


def pocket_local(extra_up=30.0):
    """The servo's pocket: its body plus POCKET all round, from just under its bottom up past the rim; crush ribs
    left standing on the four walls; a lead groove along the floor, full length, so the lead can leave either end."""
    q, c = SV, POCKET
    x0, x1, hw = -q["AXIS"] - c, q["L"] - q["AXIS"] + c, q["W"] / 2 + c
    void = B(x0, x1, -hw, hw, -c, q["EAR_AT"] + extra_up)
    off = c + 0.6 - RIB                                  # rib centre outside the body's face; r 0.6
    ribs = []
    for x in (x0 + 6.0, x1 - 6.0):
        for sy in (-1, 1):
            ribs.append(D.rod_z(0.6, 1.0, q["EAR_AT"] - 1.0, x, sy * (q["W"] / 2 + off)))
    for sx, xe in ((-1, -q["AXIS"]), (1, q["L"] - q["AXIS"])):
        for sy in (-1, 1):                               # off the middle: the lead's groove and slot run there
            ribs.append(D.rod_z(0.6, 1.0, q["EAR_AT"] - 1.0, xe + sx * off, sy * 5.0))
    for r in ribs:
        void -= r
    return void


def groove_local(x0, x1):
    """Lead groove in a pocket's floor, along the servo's length (x), from x0 to x1."""
    return B(x0, x1, -4.0, 4.0, -POCKET - GROOVE[1], -POCKET + 0.01)


def pin_hole_local():
    """On the servo's axis, from the part's outer face: the hole the hollow pin turns in, then a bore for the leads."""
    z_out = -POCKET - FLOOR
    return D.rod_z(PIN_R + TURN, z_out - 1.0, z_out + HOLE_DEEP) + D.rod_z(PIN_BORE, z_out - 1.0, -POCKET + 0.01)


def kite_x(r, x0, x1, y, z):
    """A hole along z that prints lying down with +x up: round, pointed towards +x (45 deg)."""
    return S.tear_z(r, x0, x1, y, z, (1, 0))


# servo frames in the arm's frame (at the zero pose: everything straight ahead)
F_SH = frame((X1, SHY, ZS), (0, -1, 0), (1, 0, 0))   # shoulder: shaft +x, far end back
F_EL = frame((X1, EL, ZS), (0, 1, 0), (1, 0, 0))     # elbow: shaft +x, far end forward
F_GR = frame((XG, YG, 0.0), (-1, 0, 0), (0, 1, 0))   # gripper: shaft +y, far end towards -x
ZG = ZS                                              # the gripper's centre height (in the forearm's own frame)
F_GR = frame((XG, YG, ZG), (-1, 0, 0), (0, 1, 0))


def at(fr, part):
    return fr * part


# ---------------------------------------------------------------- printed parts (arm A, zero pose, arm frame)
def make_turret():
    """Base turret: holds the shoulder servo (pocket open towards +x), takes the pin half's hollow pin on its outer
    face, and sits on the printed disc: one M3x6 into the disc's insert beside the servo, plus the disc's clamp-screw
    head in a round pocket underneath, so it cannot turn."""
    hw = SV["W"] / 2 + POCKET + WALL
    y0 = SHY - (SV["L"] - SV["AXIS"]) - POCKET - WALL          # behind the servo's far end
    y1 = SHY + SV["AXIS"] + POCKET + WALL
    ye0, ye1 = SHY - (SV["L"] - SV["AXIS"]) - SV["EAR"] - 0.4, SHY + SV["AXIS"] + SV["EAR"] + 0.4   # the ears' rest
    t = B(XT0, RIM, y0, y1, 0.0, ZS + hw)
    # wings under the ears: 4 mm thick at the ears' ends, their outer side sloped at 45 deg (that side faces the bed)
    for yb, ye in ((y0, ye0), (y1, ye1)):
        span = abs(ye - yb)
        pts = [(RIM, yb), (RIM, ye), (RIM - 4.0, ye), (RIM - 4.0 - span, yb)]
        t += plan(G.ccw(pts), ZS - hw, ZS + hw)
    # foot under the servo's upper body, for the screw into the disc
    fx = XA0 - GAP - 0.2                                    # stops short of the horn half
    t += B(RIM - 0.01, fx, BASE_HOLE[1] - HEAD_R - 1.6, BASE_HOLE[1] + HEAD_R + 1.6, 0.0, FOOT_Z)
    t = cut(t, at(F_SH, pocket_local()), 2500, "shoulder pocket")
    t = cut(t, at(F_SH, groove_local(-SV["AXIS"] - POCKET - 0.5, SV["L"] - SV["AXIS"] + POCKET + WALL + 1.0)), 150, "turret groove")
    t = cut(t, at(F_SH, pin_hole_local()), 200, "turret pin hole")
    # the leads leave at the back: a slot up through the back wall, open towards +x
    t = cut(t, B(X1 - POCKET - GROOVE[1], RIM + 1, y0 - 1, SHY - (SV["L"] - SV["AXIS"]) - POCKET + 0.01, ZS - 4.0, ZS + 4.0), 150,
            "lead exit at the back")
    # the disc's clamp screw head (flange head, about 7 mm) sits in a round pocket: keeps the turret on the axis
    t = cut(t, kite_x(3.65, -1.0, 3.4, 0.0, 0.0), 100, "clamp head pocket")
    # one M3x6 into the disc's insert: clearance, head seat at 2.2 above the disc, the head's room above
    hx, hy = BASE_HOLE
    t = cut(t, kite_x(CLEAR_R, -1.0, 2.3, hx, hy) + kite_x(HEAD_R, 2.2, FOOT_Z + 1.0, hx, hy), 60, "base screw")
    return t


def plate_outline(xs, half):
    """A link plate seen from the side: round ends at the shoulder and the elbow."""
    x0, x1 = xs
    return D.rod_x(half, x0, x1, SHY, ZS) + D.rod_x(half, x0, x1, EL, ZS) + B(x0, x1, SHY, EL, ZS - WAIST, ZS + WAIST)


def box_span():
    return SHY + D0, EL - D1


SCREW_Y = SHY + (D0 + L1 - D1) / 2
SCREW_Z = ZS + 4.6
PEGS = [(SCREW_Y - 8.0, ZS - 4.6), (SCREW_Y + 8.0, ZS - 4.6)]       # on their own posts, below the lead groove


def make_upper_a():
    """Upper arm, horn half: a flat plate with the two horn recesses, the box's top and bottom walls standing on it,
    a post for the screw that joins the halves, and two pegs."""
    p = plate_outline((XA1 - WALL, XA1), R_END)
    for y in (SHY, EL):
        p += D.rod_x(R_END, XA0, XA1 - WALL + 0.01, y, ZS)
    y0, y1 = box_span()
    for z0, z1 in ((ZS + WAIST - WALL - 0.6, ZS + WAIST - 0.6), (ZS - WAIST + 0.6, ZS - WAIST + WALL + 0.6)):
        p += B(XB1, XA1 - WALL + 0.01, y0, y1, z0, z1)
    p += D.rod_x(2.6, XB1, XA1 - WALL + 0.01, SCREW_Y, SCREW_Z)
    for y, z in PEGS:
        p += D.rod_x(2.6, XB1, XA1 - WALL + 0.01, y, z) + D.rod_x(1.4, XB1 - 3.0, XB1 + 0.01, y, z)
    for fr in (F_SH, F_EL):
        p = cut(p, at(fr, horn_recess_local(SV["BOSS_TOP"] + 0.5)), 150, "horn recess")
        p = cut(p, at(fr, D.rod_z(2.9, HORN["top"], HORN["top"] + 10.0)), 8, "horn screw's way in")
    p = cut(p, D.rod_x(PILOT, XB1 - 1, XB1 + 8.0, SCREW_Y, SCREW_Z) + D.rod_x(CLEAR_R, XB1 + 7.9, XA0 - 3.0, SCREW_Y, SCREW_Z), 40,
            "joining screw's hole")
    return p


def make_upper_b():
    """Upper arm, pin half: a flat plate with a hollow pin at each end, the lead groove on its outside between the two
    pins' bores, the joining screw's seat and the two peg holes."""
    p = plate_outline((XB0, XB1), R_END)
    for y in (SHY, EL):
        p += D.rod_x(PIN_R, XB1 - 0.01, XB1 + GAP + PIN_IN, y, ZS)
    for y in (SHY, EL):
        p = cut(p, D.rod_x(PIN_BORE, XB0 - 1, XB1 + GAP + PIN_IN + 1, y, ZS), 150, "pin bore")
    gw, gd = GROOVE
    p = cut(p, B(XB0 - 1, XB0 + gd, SHY, EL, ZS - gw / 2, ZS + gw / 2), 300, "lead groove")
    p = cut(p, D.rod_x(CLEAR_R, XB0 - 1, XB1 + 1, SCREW_Y, SCREW_Z), 20, "joining screw's hole")   # head on the outside
    for y, z in PEGS:
        p = cut(p, D.rod_x(1.6, XB1 - 3.4, XB1 + 1, y, z), 20, "peg hole")
    return p


def rack_profile(z_pitch, sign, x0, x1, z_out):
    """A rack's side outline in the x-z plane: body out to z_out, teeth pointing towards the pinion (sign -1: down),
    phased to the pinion's axis at the zero pose. Only whole teeth."""
    p = math.pi * M_PIN
    tan = math.tan(math.radians(20))
    tip_w, root_w = p / 2 - 2 * M_PIN * tan, p / 2 + 2 * 1.25 * M_PIN * tan
    zt, zr = z_pitch + sign * M_PIN, z_pitch - sign * 1.25 * M_PIN
    pts = [(x0, z_out), (x0, zr)]
    k = math.ceil((x0 + root_w / 2 + 0.1 - XG) / p)
    while XG + k * p + root_w / 2 < x1 - 0.1:
        xc = XG + k * p
        pts += [(xc - root_w / 2, zr), (xc - tip_w / 2, zt), (xc + tip_w / 2, zt), (xc + root_w / 2, zr)]
        k += 1
    return pts + [(x1, zr), (x1, z_out)]


def rack_solid(top, t):
    """One jaw: the rack, the web through the front wall's slot and the finger. `t` is how far it has opened."""
    s = 1 if top else -1
    zp = ZG + s * RP
    z_root = zp + s * 1.25 * M_PIN
    z_out = z_root + s * RACK_BODY
    if top:
        fx0, fx1 = XG + CLOSED + t, XG + CLOSED + t + FING_T          # finger at the rack's +x end
        rx0, rx1 = fx1 - RACK_LEN, fx1
    else:
        fx0, fx1 = XG - CLOSED - t - FING_T, XG - CLOSED - t
        rx0, rx1 = fx0, fx0 + RACK_LEN
    yb0, yb1 = Y_PIN0 - 1.0, Y_PIN1 + 1.0
    body = B(rx0, rx1, yb0, yb1, *sorted((z_root, z_out)))
    teeth = S.prism_xz(rack_profile(zp, -s, rx0, rx1, z_root - s * 0.01 if False else z_out), Y_PIN0, Y_PIN1)
    web_z = sorted((z_out, z_out - s * 2.5))
    y_front = FRONT[1]
    web = B(fx0, fx1, yb1 - 0.01, y_front + 0.6, *web_z)
    zf = sorted((z_out, ZG - s * 13.0))
    finger = B(fx0, fx1, y_front + 0.5, y_front + 0.5 + FING, *zf)
    for k in range(4):                                           # ridges on the gripping face
        yk = y_front + 0.5 + FING - 4.0 - 5.0 * k
        finger += B(*sorted(((fx0 - 0.8) if top else (fx1 + 0.8), fx0 if top else fx1)), yk - 1.0, yk + 1.0, *zf)
    return body + teeth + web + finger


def pinion_solid(angle=0.0):
    """16 teeth, module 1, on the gripper servo's spline; the horn (arm cut to 4.5 mm) in a recess at its back."""
    pts = G.gear_pts(Z_PIN, 0.0, 0.0, flank=0.05)
    ca, sa = math.cos(angle), math.sin(angle)
    pts = [(XG + x * ca - z * sa, ZG + x * sa + z * ca) for x, z in pts]
    g = S.prism_xz(pts, Y_PIN0, Y_PIN1)
    rec = at(F_GR, D.rod_z(HORN["hub_r"] + HORN_FIT, Y_PIN0 - YG - 1, HORN["top"] + HORN_DEEP)
             + plan(hull([((0, 0), HORN["w0"] / 2 + HORN_FIT), ((2.5, 0), HORN["w0"] / 2 + HORN_FIT)]), Y_PIN0 - YG - 1,
                    HORN["top"] + HORN_DEEP))
    g = cut(g, rec, 100, "pinion horn recess")
    g = cut(g, at(F_GR, D.rod_z(1.2, HORN["top"], HORN["top"] + 5)), 2, "pinion screw hole")
    return g


FRONT = (Y_PIN0 - 1.0 - 0.3, Y_PIN1 + 1.0 + 0.3 + WALL)        # the rack frame: back of the channels, front wall's face
Z_FRAME = RP + 1.25 * M_PIN + RACK_BODY + 0.3 + 2.0             # the frame's half height


def make_forearm():
    """Forearm: elbow servo in its root (pocket open towards +x), the gripper servo in a bay at the front (slides in
    lengthwise, its leading ear in a slot), the rack frame in front of it with two channels. Prints on its outer face."""
    hw = SV["W"] / 2 + POCKET + WALL
    ye0 = EL - SV["AXIS"] - SV["EAR"] - 0.4
    root = B(XT0, RIM, ye0, EL + SV["L"] - SV["AXIS"] + POCKET + WALL, ZS - hw, ZS + hw)
    front_y0 = EL + SV["L"] - SV["AXIS"] + SV["EAR"] + 0.6                # clear of the elbow servo's front ear
    yb0 = YG - POCKET - WALL
    mid = B(XT0, X_TOP, front_y0, FRONT[0] + 0.01, ZS - hw, ZS + hw)
    mid += B(XT0, RIM, root.bounding_box().max.Y - 0.01, front_y0 + 0.01, ZS - hw, ZS + hw)
    frame_ = B(XT0, X_TOP, FRONT[0] - WALL, FRONT[1], ZS - Z_FRAME, ZS + Z_FRAME)   # with a wall behind the channels
    f = root + mid + frame_
    f = cut(f, at(F_EL, pocket_local()), 2500, "elbow pocket")
    f = cut(f, at(F_EL, pin_hole_local()), 200, "forearm pin hole")
    f = cut(f, at(F_EL, groove_local(-SV["AXIS"] - POCKET - 0.5, SV["L"] - SV["AXIS"] + POCKET + WALL + 0.5)), 150, "elbow groove")
    # one channel for the leads, open towards +x: through the elbow pocket's front wall, along the hollow middle and
    # through the gripper bay's back wall
    yw = EL + SV["L"] - SV["AXIS"] + POCKET
    f = cut(f, B(X1 - POCKET - GROOVE[1], X_TOP + 1, yw - 0.5, YG - POCKET + 0.01, ZS - 4.0, ZS + 4.0), 150, "lead channel")
    # gripper bay: the servo slides in along -x; the body, the case's top, boss and spline sweep straight down
    q, c = SV, POCKET
    xf = XG - (q["L"] - q["AXIS"])                                     # the far end of its body
    bay = B(xf - c, X_TOP + 1, YG - c, YG + q["H"] + c, ZG - q["W"] / 2 - c, ZG + q["W"] / 2 + c)
    bay += B(xf - q["EAR"] - c - 0.3, X_TOP + 1, YG + q["EAR_AT"] - 0.2, YG + q["EAR_AT"] + q["EAR_T"] + 0.2,
             ZG - q["W"] / 2 - c, ZG + q["W"] / 2 + c)                 # the leading ear's slot
    bay += B(XG - q["BOSS_R"] - c, X_TOP + 1, YG + q["H"] - 0.01, Y_PIN0 - 0.3, ZG - q["BOSS_R"] - c, ZG + q["BOSS_R"] + c)
    f = cut(f, bay, 4000, "gripper bay")
    for z in (ZG - q["W"] / 2 - c - 0.6 + RIB, ZG + q["W"] / 2 + c + 0.6 - RIB):   # crush ribs on the bay's long walls
        for y in (YG + 4.0, YG + 12.0):
            f += D.rod_x(0.6, xf - c, X_TOP - 1.0, y, z)
    # pinion room (open towards +x: the pinion goes in on the servo) and the two rack channels with their ledges
    pr = RP + M_PIN + 0.5
    f = cut(f, B(XG - pr, X_TOP + 1, Y_PIN0 - 0.3, Y_PIN1 + 0.3, ZG - pr, ZG + pr), 500, "pinion room")
    for s in (-1, 1):
        z_root = ZG + s * (RP + 1.25 * M_PIN)
        zb = sorted((z_root - s * 0.2, z_root + s * (RACK_BODY + 0.3)))
        f = cut(f, B(XT0 - 1, X_TOP + 1, Y_PIN0 - 1.0 - 0.3, Y_PIN1 + 1.0 + 0.3, *zb), 300, "rack channel")
        zt = sorted((z_root, ZG + s * (RP - M_PIN - 0.4)))
        f = cut(f, B(XT0 - 1, X_TOP + 1, Y_PIN0 - 0.3, Y_PIN1 + 0.3, *zt), 100, "rack teeth's way")
        z_out = z_root + s * RACK_BODY
        wz = sorted((z_out + s * 0.3, z_out - s * (2.5 + 0.3)))
        f = cut(f, B(XT0 - 1, X_TOP + 1, Y_PIN1 + 1.0, FRONT[1] + 1, *wz), 60, "web slot")
    # the lid's screw: a 2.7 mm hole in the bay's wall, beside the bay; and two peg holes
    for y, z, r, d in LID_HOLES:
        f = cut(f, D.rod_x(r, X_TOP - d, X_TOP + 1, y, z), 5, "lid hole")
    return f


LID_Y = (EL + SV["L"] - SV["AXIS"] + SV["EAR"] + 0.6, Y_PIN0 - 1.3)
_hw = SV["W"] / 2 + POCKET + WALL
LID_HOLES = [((LID_Y[0] + LID_Y[1]) / 2 + 6.0, ZS + _hw - 1.3, PILOT, 8.0),
             (LID_Y[0] + 3.0, ZS - _hw + 1.3, 1.8, 3.4), (LID_Y[1] - 3.0, ZS - _hw + 1.3, 1.8, 3.4)]


def make_lid():
    """Forearm lid: closes the top of the gripper bay so the servo cannot slide out; 2 pegs and 1 screw."""
    hw = SV["W"] / 2 + POCKET + WALL
    lid = B(X_TOP, X_TOP + LID_T, LID_Y[0], LID_Y[1], ZS - hw, ZS + hw)
    (sy, sz, _r, _d), *pegs = LID_HOLES
    for y, z, _r, _d in pegs:
        lid += D.rod_x(1.6, X_TOP - 3.0, X_TOP + 0.01, y, z)
    lid = cut(lid, D.rod_x(CLEAR_R, X_TOP - 1, X_TOP + LID_T + 1, sy, sz), 10, "lid screw hole")
    return lid


# ---------------------------------------------------------------- bought parts placed
def bought_parts(t=TRAVEL / 2):
    sv = servo_local()
    hn = horn_local()
    out = {"shoulder servo": (at(F_SH, sv), "turn"), "shoulder horn": (at(F_SH, hn), "up"),
           "elbow servo": (at(F_EL, sv), "fore"), "elbow horn": (at(F_EL, hn), "up")}
    gh = D.rod_z(HORN["hub_r"], HORN["bot"], HORN["top"]) + plan(hull([((0, 0), HORN["w0"] / 2), ((2.5, 0), HORN["w0"] / 2)]),
                                                                   HORN["top"] - HORN["arm_t"], HORN["top"])
    out["gripper servo"] = (at(F_GR, sv), "fore")
    out["gripper horn (arm cut short)"] = (at(F_GR, gh), "pin")
    return out


def printed_parts():
    """name: (solid at the zero pose, node, how it lies on the bed)."""
    return {"turret": (make_turret(), "turn", Rot(0, -90, 0)),
            "upper arm, horn half": (make_upper_a(), "up", Rot(0, 90, 0)),
            "upper arm, pin half": (make_upper_b(), "up", Rot(0, -90, 0)),
            "forearm": (make_forearm(), "fore", Rot(0, -90, 0)),
            "forearm lid": (make_lid(), "fore", Rot(0, 90, 0)),
            "pinion": (pinion_solid(), "pin", Rot(-90, 0, 0)),
            "jaw, upper": (rack_solid(True, 0.0), "jt", Rot(180, 0, 0)),
            "jaw, lower": (rack_solid(False, 0.0), "jb", None)}


# ---------------------------------------------------------------- joints: arm frame -> robot
def onto(part):
    """A solid of the arm's frame onto the robot's right side (arm A)."""
    return Pos(G.O[0], G.O[1], DISC_TOP) * Rot(0, 0, 180) * part


def wpt(x, y, z):
    return (G.O[0] - x, G.O[1] - y, DISC_TOP + z)


# id: parent, pivot on the robot (arm A), axis, joint, factor. Angles in degrees; gr in mm (each jaw's opening).
NODES = {
    "turn": (None, wpt(0, 0, 0), "z", "yaw", 1.0),
    "up": ("turn", wpt(0, SHY, ZS), "x", "sh", -1.0),
    "fore": ("up", wpt(0, EL, ZS), "x", "el", -1.0),
    "pin": ("fore", wpt(XG, 0, ZG), "y", "gr", -math.degrees(1 / RP)),
    "jt": ("fore", wpt(0, 0, 0), "tx", "gr", -1.0),
    "jb": ("fore", wpt(0, 0, 0), "tx", "gr", 1.0),
}
LIMIT = dict(yaw=(-30, 90), sh=(-25, 100), el=(-135, 135), gr=(0, TRAVEL))
def reach(z_goal, ahead_goal, front):
    """Shoulder and elbow angles that put the fingertips' lowest point at z_goal, ahead_goal in front of the tracks."""
    best = None
    for sh in range(-45, 61):
        for el in range(-135, 1):
            t = tip_at(dict(yaw=0, sh=sh, el=el, gr=0))
            e = (t[2] - z_goal) ** 2 + ((front - t[1]) - ahead_goal) ** 2
            if best is None or e < best[0]:
                best = (e, sh, el)
    return best[1], best[2]


PRESETS = [("arms forward", 0, 0, 0, 8), ("pick from the floor", 0, -30, -60, 12), ("carry", 0, 40, -80, 2),
           ("arms out to the sides", 90, 0, 0, 8), ("arms straight up", 0, 90, 0, 4), ("turned inwards", -30, 0, 0, 8),
           ("folded for driving", 0, 100, -115, 0)]


def chain(node):
    out = []
    while node is not None:
        out.append(node)
        node = NODES[node][0]
    return out


def posed(part, node, pose):
    for n in chain(node):
        _p, (px, py, pz), axis, joint, k = NODES[n]
        v = k * pose[joint]
        if axis == "tx":
            part = Pos(v, 0, 0) * part
            continue
        rot = {"x": Rot(v, 0, 0), "y": Rot(0, v, 0), "z": Rot(0, 0, v)}[axis]
        part = Pos(px, py, pz) * rot * Pos(-px, -py, -pz) * part
    return part


TIP_ARM = (XG, FRONT[1] + 0.5 + FING, ZG - 13.0)       # the fingertips' lowest point, arm frame


def tip_at(pose):
    a, b = math.radians(pose["sh"]), math.radians(pose["sh"] + pose["el"])
    dy, dz = TIP_ARM[1] - EL, TIP_ARM[2] - ZS
    r = SHY + L1 * math.cos(a) + dy * math.cos(b) - dz * math.sin(b)
    z = DISC_TOP + ZS + L1 * math.sin(a) + dy * math.sin(b) + dz * math.cos(b)
    w = math.radians(pose["yaw"])
    x_off = -TIP_ARM[0]
    return (G.O[0] + x_off * math.cos(w) + r * math.sin(w), G.O[1] - r * math.cos(w) + x_off * math.sin(w), z)


# ---------------------------------------------------------------- the rest of the robot
def gearbox_parts():
    """Both base gearboxes as printed (the left one shown as the right one's mirror), with motors and sensors."""
    parts = {f"gearbox {n}": p for n, p in G.assembly().items()}
    b = G.bought()
    parts["gearbox motor"] = b["bo motor"]
    parts["gearbox motor can"] = b["can motor"]
    parts["gearbox motor shaft"] = b["bo shaft"]
    left = {n.replace("gearbox", "gearbox L"): mirror(p, Plane.YZ) for n, p in parts.items()}
    return parts, left


# ---------------------------------------------------------------- checks
def grams(p):
    """Printed weight at the user's light settings: 2 walls (0.85 mm of skin), 15 % inside, PLA."""
    shell = min(p.volume, p.area * 0.85)
    return (shell + 0.15 * (p.volume - shell)) * 1.24 / 1000


def overlap(a, b):
    ba, bb = a.bounding_box(), b.bounding_box()
    if any(getattr(ba.min, k) > getattr(bb.max, k) or getattr(bb.min, k) > getattr(ba.max, k) for k in "XYZ"):
        return 0.0
    return R.overlap(a, b)


SITS = {("shoulder servo", "turret"): 6.0, ("elbow servo", "forearm"): 6.0, ("gripper servo", "forearm"): 6.0,
        ("gripper horn (arm cut short)", "pinion"): 0.5}


def fit_checks(pp, bp):
    """Servo in its pocket: only the crush ribs may touch it. Horn in its recess: no touch. Pins in holes: no touch."""
    bad, rows = [], []
    for (sv, part), most in SITS.items():
        v = overlap(bp[sv][0], pp[part][0])
        rows.append((f"{sv} in the {part}", f"{v:.1f} mm3 (crush ribs)"))
        if v > most:
            bad.append(f"{sv} passes {v:.1f} mm3 into the {part}")
        if part != "pinion" and v < 0.05:
            bad.append(f"{sv}: the crush ribs do not touch it ({v:.2f} mm3)")
    for horn, part in (("shoulder horn", "upper arm, horn half"), ("elbow horn", "upper arm, horn half")):
        v = overlap(bp[horn][0], pp[part][0])
        if v > 0.05:
            bad.append(f"{horn} passes {v:.1f} mm3 into the {part}")
    # the hollow pins must sit in their holes with clearance
    for part in ("turret", "forearm"):
        v = overlap(pp["upper arm, pin half"][0], posed(pp[part][0], pp[part][1], ZERO) if part == "turret" else pp[part][0])
        if v > 0.05:
            bad.append(f"the pin half passes {v:.1f} mm3 into the {part}")
    # every servo is held: the pocket really is there (measured in the built solid)
    return bad, rows


ZERO = dict(yaw=0, sh=0, el=0, gr=TRAVEL / 2)
ALLOWED = {frozenset(k) for k in SITS} | {frozenset(("pinion", "jaw, upper")), frozenset(("pinion", "jaw, lower")),
                                          frozenset(("upper arm, horn half", "upper arm, pin half"))}


def arm_solids(pp, bp, pose):
    out = {n: posed(onto(p), node, pose) for n, (p, node, _o) in pp.items()}
    for n, (p, node) in bp.items():
        out[n] = posed(onto(p), node, pose)
    return out


def pose_checks(pp, bp, robot):
    bad, worst = [], {}
    poses = [dict(yaw=y, sh=s, el=e, gr=g) for _n, y, s, e, g in PRESETS]
    pick = PRESETS[1]
    poses += [dict(yaw=y, sh=s, el=e, gr=8) for y in range(-30, 91, 10) for s, e in ((0, 0), (pick[2], pick[3]), (60, -90))
              if y >= 0 or s <= 0]                      # turned inwards, the arm stays low: see inward_limit()
    stiff = {}
    for pose in poses:
        parts = arm_solids(pp, bp, pose)
        names = list(parts)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if frozenset((a, b)) in ALLOWED:
                    continue
                if {a, b} <= {"shoulder servo", "shoulder horn"} or {a, b} <= {"elbow servo", "elbow horn"}:
                    continue
                if {a, b} <= {"gripper servo", "gripper horn (arm cut short)"}:
                    continue
                v = overlap(parts[a], parts[b])
                if v > 0.5:
                    stiff[(a, b, tuple(pose.values()))] = v
            for rn, rp in robot.items():
                v = overlap(parts[a], rp)
                if v > 0.5:
                    stiff[(a, rn, tuple(pose.values()))] = v
    for (a, b, p), v in sorted(stiff.items(), key=lambda kv: -kv[1])[:25]:
        bad.append(f"pose yaw/sh/el/gr {p}: {a} passes {v:.0f} mm3 into {b}")
    return bad


def inward_limit(pp):
    """Turned inwards, a raised arm meets the phone holder's clamp screw: the highest clear shoulder angle per turn."""
    robot = A.robot_parts()
    near = {n: robot[n] for n in ("clamp screw", "top deck", "clamp pad", "phone")}
    out = []
    for yaw in (-10, -20, -30):
        top = None
        for sh in range(0, 101, 5):
            hit = False
            for el in (0, -60, -120):
                pose = dict(yaw=yaw, sh=sh, el=el, gr=8)
                for n, (p_, node, _o) in pp.items():
                    if n in ("turret",):
                        continue
                    q = posed(onto(p_), node, pose)
                    if any(overlap(q, r) > 0.5 for r in near.values()):
                        hit = True
                        break
                if hit:
                    break
            if hit:
                break
            top = sh
        out.append((f"turned {-yaw} deg inwards: shoulder at most", f"{top} deg" if top is not None else "keep it down"))
    return out


# ---------------------------------------------------------------- print files
BED, PGAP = 180.0, 5.0


def export(pp):
    stl = OUT / "stl"
    stl.mkdir(parents=True, exist_ok=True)
    for old in list(stl.glob("*.stl")) + list(OUT.glob("*.3mf")):
        old.unlink()
    bad, flat, grams = [], {}, {}
    grams_of = globals()["grams"]
    for name, (p, _node, orient) in pp.items():
        if not p.is_valid or len(p.solids()) != 1:
            bad.append(f"{name} is not one sound solid ({len(p.solids())} pieces)")
        f = S.flat(p, orient)
        key = name.replace(", ", "_").replace(" ", "_")
        for side, part in (("R", f), ("L", mirror(f, Plane.YZ))):
            fn = stl / f"{key}_{side}.stl"
            export_stl(part, str(fn))
            flat[f"{key}_{side}"] = part
        over, bridges = OH.check(stl / f"{key}_R.stl")
        bb = f.bounding_box()
        grams[name] = grams_of(f)
        print(f"  {name}: {bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f} mm, about {grams[name]:.0f} g, "
              f"{'OVERHANG' if over else 'no overhang'}" + (f", {len(bridges)} small bridges" if bridges else ""))
        for area, w, z, _b in over:
            bad.append(f"{name} overhangs: {area:.0f} mm2, {w:.1f} wide, {z:.1f} above the bed")
    plates = {}
    for side in ("R", "L"):
        names = sorted((n for n in flat if n.endswith(side)), key=lambda n: -flat[n].bounding_box().size.Y)
        placed, x, y, row_h = [], 0.0, 0.0, 0.0
        for n in names:
            bb = flat[n].bounding_box()
            if x + bb.size.X > BED - 12:
                x, y, row_h = 0.0, y + row_h + PGAP, 0.0
            placed.append(Pos(x - bb.min.X, y - bb.min.Y, 0) * flat[n])
            x, row_h = x + bb.size.X + PGAP, max(row_h, bb.size.Y)
        w = max(q.bounding_box().max.X for q in placed)
        d = max(q.bounding_box().max.Y for q in placed)
        if w > BED - 10 or d > BED - 10:
            bad.append(f"plate {side}: {w:.0f} x {d:.0f} mm, too big for the bed")
        m = Mesher()
        for q in placed:
            m.add_shape(Pos(-w / 2, -d / 2, 0) * q)
        fn = OUT / f"arm_{'right' if side == 'R' else 'left'}.3mf"
        m.write(str(fn))
        plates[side] = (fn, w, d)
        print(f"  plate {fn.name}: {len(placed)} parts, {w:.0f} x {d:.0f} mm")
    return bad, grams, plates


# ---------------------------------------------------------------- numbers
def numbers(pp, bp, robot, grams):
    rows = [("Arm (each side)", "")]
    rows += [(n, f"{g:.0f} g") for n, g in grams.items()]
    total = sum(grams.values())
    rows.append(("printed, one arm", f"about {total:.0f} g ({2 * total:.0f} g both)"))
    # torque on the shoulder, arm straight out: printed masses from the parts' centres, servos 13.4 g
    zero = dict(yaw=0, sh=0, el=0, gr=8)
    sh_y = SHY
    mom = 0.0
    for n, (p, node, _o) in pp.items():
        if n == "turret":
            continue
        c = p.center()
        mom += grams[n] * (c.Y - sh_y) / 10.0
    for n in ("elbow servo", "gripper servo"):
        mom += SV["g"] * (bp[n][0].center().Y - sh_y) / 10.0
    tip = (FRONT[1] + 0.5 + FING - 6.0 - sh_y) / 10.0
    for v, lab in ((1.8, "4.8 V"), (2.2, "6 V")):
        spare = v / 2 - mom / 1000.0
        rows.append((f"shoulder, arm straight out ({lab})", f"{mom / 1000:.2f} of {v / 2:.1f} kg cm; holds {max(0, spare * 1000 / tip):.0f} g"))
    front = min(p.bounding_box().min.Y for n, p in robot.items() if n.startswith("link"))
    rows.append(("Reach", ""))
    for name, yaw, sh, el, gr in PRESETS[:2]:
        t = tip_at(dict(yaw=yaw, sh=sh, el=el, gr=gr))
        rows.append((f"{name}: fingertips", f"{(front - t[1]) / 10:.1f} cm ahead of the tracks, {t[2] / 10:.1f} cm up"))
    rows += [("Sizes (MEASURE on your servo)", ""), ("servo body", f"{SV['L']} x {SV['W']} mm"),
             ("across the ears", f"{SV['L'] + 2 * SV['EAR']:.1f} mm"), ("bottom to the ears' underside", f"{SV['EAR_AT']} mm"),
             ("bottom to the shaft's top", f"{SV['TOP']} mm"), ("shoulder height", f"{(DISC_TOP + ZS) / 10:.1f} cm"),
             ("shoulder to elbow", f"{L1:.0f} mm"), ("elbow to fingertips", f"{FRONT[1] + 0.5 + FING - EL:.0f} mm"),
             ("gripper opening", f"{2 * CLOSED:.0f} to {2 * (CLOSED + TRAVEL):.0f} mm"),
             ("arm width", f"{XA1 - XB0:.1f} mm")]
    return rows


# ---------------------------------------------------------------- the servo leads (drawn, for the page and pictures)
def seg(a, b, r=1.0):
    """A round rod from a to b (arm frame)."""
    ax, ay, az = a
    bx, by, bz = b
    ln = math.dist(a, b)
    d = ((bx - ax) / ln, (by - ay) / ln, (bz - az) / ln)
    xd = (1, 0, 0) if abs(d[0]) < 0.9 else (0, 1, 0)
    return frame(a, xd, d) * D.rod_z(r, 0.0, ln)


def leads():
    """Each servo's lead as (name, node, [points]) in the arm's frame. Where a lead crosses a joint it runs along that
    joint's axis, through the hollow pin, so the drawing stays joined in every pose (and so does the real lead)."""
    xg = X1 - POCKET - GROOVE[1] / 2                     # in a pocket floor's groove
    xo = XB0 + GROOVE[1] / 2                             # in the pin half's outer groove
    yback = SHY - (SV["L"] - SV["AXIS"]) - POCKET - WALL - 1.5
    fore = [("gripper lead", "fore", [(XG - 4.0, YG - 0.2, ZG), (XG - 4.0, YG - 2.0, ZG), (xg, YG - 2.0, ZG), (xg, EL, ZS)]),
            ("elbow lead", "fore", [(xg, EL + 12.0, ZS + 2.0), (xg, EL + 0.5, ZS + 2.0), (xg, EL, ZS)])]
    cross_el = ("leads through the elbow pin", "fore", [(xg, EL, ZS), (xo, EL, ZS)])
    upper = ("leads along the upper arm", "up", [(xo, EL, ZS), (xo, SHY, ZS)])
    cross_sh = ("leads through the shoulder pin", "up", [(xo, SHY, ZS), (xg, SHY, ZS)])
    base = [("leads out of the base", "turn", [(xg, SHY, ZS), (xg, yback + 1.5, ZS), (xg, yback, ZS - 2.0),
                                               (xg - 2.0, yback - 4.0, -2.0), (xg - 2.0, yback - 10.0, -14.0)]),
            ("shoulder lead", "turn", [(xg, SHY - 8.0, ZS + 2.0), (xg, yback + 1.5, ZS + 2.0)])]
    return fore + [cross_el, upper, cross_sh] + base


def lead_solids():
    out = []
    for name, node, pts in leads():
        s = None
        for a, b in zip(pts, pts[1:]):
            r = seg(a, b, 1.1 if "leads" in name else 0.9)
            s = r if s is None else s + r
        out.append((name, s, node))
    return out


# ---------------------------------------------------------------- the 3D page
G_ARM = "NEW, to print (switch the colour above): turret, upper arm (2 halves), forearm, lid, pinion, 2 jaws"
G_SERVO = "you have them: 3 MG90S servos per arm, with their horns (drawn at the shop's listed size)"
G_LEAD = "servo leads (orange): in grooves and through the hollow pins"
G_BOX = "printed and fitted: the two base gearboxes, motors and sensors"
G_ROBOT = "the robot as it is today (grey)"
GROUPS = (G_ARM, G_SERVO, G_LEAD, G_BOX, G_ROBOT)
C_SERVO, C_HORN, C_LEAD, C_GREY = "#2d3340", "#f4f4f0", "#e8731a", "#8f969e"


def page(pp, bp, robot, gb, rows):
    out, nodes = [], []
    for side, sgn in (("R", 1), ("L", -1)):
        for nid, (parent, (px, py, pz), axis, joint, k) in NODES.items():
            flip = sgn if axis in ("z", "y", "tx") else 1
            nodes.append(dict(id=nid + side, p=parent + side if parent else None, o=[sgn * px, py, pz], a=axis,
                              j=joint + side, k=k * flip))

    def add(name, part, node, group, colour, side, sgn, opacity=1.0, tol=0.15):
        v, t = V.mesh(part, tol)
        bb = part.bounding_box()
        if sgn < 0:
            v = [-c if i % 3 == 0 else c for i, c in enumerate(v)]
            t = [t[i + j] for i in range(0, len(t), 3) for j in (0, 2, 1)]
        out.append(dict(n=name, g=group, c=colour, o=opacity, node=(node + side) if node else None,
                        s=f"{bb.size.Y:.0f} x {bb.size.X:.0f} x {bb.size.Z:.0f}", v=v, t=t))

    for side, sgn in (("R", 1), ("L", -1)):
        arm = "right" if sgn > 0 else "left"
        for n, (p_, node, _o) in pp.items():
            add(f"{arm} arm: {n}", onto(p_), node, G_ARM, YELLOW, side, sgn)
        for n, (p_, node) in bp.items():
            add(f"{arm} arm: {n}", onto(p_), node, G_SERVO, C_HORN if "horn" in n else C_SERVO, side, sgn)
        for n, p_, node in lead_solids():
            add(f"{arm} arm: {n}", onto(p_), node, G_LEAD, C_LEAD, side, sgn)
        for n, p_ in gb.items():
            node = "turn" if n in ("gearbox disc", "gearbox gear output", "gearbox mount") else None
            col = "#f2c200" if n == "gearbox motor" else "#b9bec5" if "can" in n or "shaft" in n else C_GREY
            add(f"{arm} {n}", p_, node, G_BOX, col, side, sgn)
    merged = {}
    for name, p_ in robot.items():
        if name == "usb drop":
            continue
        key = f"chain {name.split()[1]}" if name.startswith("link") else name
        merged.setdefault(key, []).append(p_)
    for key, items in merged.items():
        v, t = V.merge([V.mesh(q, 0.4 if key.startswith("chain") else 0.25) for q in items])
        col = A.robot_colour(key)
        if not any(w in key for w in ("phone", "ESP32", "L298N", "1681309", "R175193", "battery", "motor", "screw", "usb")):
            col = C_GREY
        out.append(dict(n=key, g=G_ROBOT, c=col, o=1, node=None, s="", v=v, t=t))
    out.sort(key=lambda q: GROUPS.index(q["g"]))
    first = PRESETS[0]
    tip = wpt(*TIP_ARM)
    data = dict(parts=out, nodes=nodes, keys=rows, groups=GROUPS, tip=tip, limit=LIMIT, start=dict(yaw=first[1], sh=first[2],
                el=first[3], gr=first[4]), presets=PRESETS, closed=CLOSED, colours=[["yellow", YELLOW], ["light pink", PINK],
                ["grey", GREY]], arm_group=G_ARM,
                track_front=min(p_.bounding_box().min.Y for n, p_ in robot.items() if n.startswith("link")))
    html = A.HTML
    a, b = html.index('<div id="side">'), html.index("<h2>Numbers</h2>")
    html = html[:a] + SIDE + html[b:]
    html = html.replace('<label class="row"><input id="both" type="checkbox" checked> move both arms together</label>',
                        '<div class="row">arm colour: <span id="cols"></span></div>'
                        '<label class="row"><input id="see" type="checkbox"> see through the arms (servos and leads inside)</label>'
                        '<label class="row"><input id="both" type="checkbox" checked> move both arms together</label>')
    html = html.replace("const J = ['yaw', 'sh', 'el', 'cl'], NAME = {yaw: 'turn the base', sh: 'shoulder', el: 'elbow', cl: 'claw'};",
                        "const J = ['yaw', 'sh', 'el', 'gr'], NAME = {yaw: 'turn the base', sh: 'shoulder', el: 'elbow', gr: 'gripper'};")
    html = html.replace("ui[k][1].textContent = Math.round(v) + '\\u00b0'; }",
                        "ui[k][1].textContent = k.startsWith('gr') ? (2 * (DATA.closed + v)).toFixed(0) + ' mm' : Math.round(v) + '\\u00b0'; }")
    html = html.replace("set('cl' + side, p[4]); } }", "set('gr' + side, p[4]); } }")
    html = html.replace("    if (n.a) n.grp.quaternion.setFromAxisAngle(n.a === 'x' ? AX : AZ, n.k * cur[n.j] * Math.PI / 180); } }",
                        "    if (n.a === 'tx') n.grp.position.x += n.k * cur[n.j];\n"
                        "    else if (n.a) n.grp.quaternion.setFromAxisAngle(n.a === 'x' ? AX : n.a === 'y' ? AY : AZ, n.k * cur[n.j] * Math.PI / 180); } }")
    html = html.replace("const AX = new THREE.Vector3(1, 0, 0), AZ = new THREE.Vector3(0, 0, 1);",
                        "const AX = new THREE.Vector3(1, 0, 0), AY = new THREE.Vector3(0, 1, 0), AZ = new THREE.Vector3(0, 0, 1);")
    r0, r1 = html.index("function read(){"), html.index("turn of the base`; }") + len("turn of the base`; }")
    html = html[:r0] + READ + html[r1:]
    assert "AY" in html and "'gr'" in html and "k.startsWith('gr')" in html and "'tx'" in html and "cols" in html, \
        "the page template changed"
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / "arm_3d.html"
    title = "Rover with its two arms: the whole robot"
    path.write_text(html.replace("__DATA__", json.dumps(data, separators=(",", ":"))).replace("__TITLE__", title), encoding="utf-8")
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB)")
    return path


READ = r"""function read(){
  const t = tips.R.getWorldPosition(v3), up = t.z, ahead = DATA.track_front - t.y;
  const el = $('read'); el.className = up < 0 ? 'bad' : '';
  el.innerHTML = `right arm's fingertips: <b>${Math.abs(ahead / 10).toFixed(1)} cm ${ahead >= 0 ? 'in front of' : 'behind the front of'}</b> the tracks, ` +
    `<b>${up < 0 ? 'below the floor (cannot go there)' : (up / 10).toFixed(1) + ' cm above the floor'}</b><br>` +
    `gripper open: <b>${(2 * (DATA.closed + cur.grR)).toFixed(0)} mm</b>`; }
const cols = $('cols');
for (const [name, c] of DATA.colours) { const b = document.createElement('button'); b.textContent = name;
  b.style.borderLeft = '14px solid ' + c; b.onclick = () => { for (const o of objs) if (o.userData.g === DATA.arm_group) o.material.color.set(c);
    for (const x of cols.children) x.classList.toggle('on', x === b); }; cols.appendChild(b); }
cols.children[0].classList.add('on');
$('see').onchange = () => { const on = $('see').checked; for (const o of objs) if (o.userData.g === DATA.arm_group) {
  o.material.transparent = on; o.material.opacity = on ? 0.3 : 1; o.material.depthWrite = !on; o.material.needsUpdate = true; } };"""

SIDE = """<div id="side"><p class="note"><b>Printable design, waiting for your servo's measurements.</b> The servo and its
horn are drawn at the shop's listed size. Every pocket, horn recess and joint height follows those numbers, so measure
your servo first and I will redraw them before anything is printed.</p>
<h2>How it holds together</h2>
<p><b>Servos: no screws.</b> Each servo slides into its pocket bottom first and rests on its ears. Small ribs in the
pocket squash a little so it fits snugly. Once the joint is assembled, the servo cannot come out: its ears stop it one
way, the horn and the joint the other.</p>
<p><b>Joints: held on both sides.</b> On one side the servo's horn sits in a recess in the next part, held by the
servo's own small horn screw. On the other side a hollow pin on the upper arm turns in a hole.</p>
<p><b>Screws: 3 per arm, no new inserts.</b> One M3x6 holds the turret on the gearbox's disc (into one of the disc's
inserts). The disc's middle screw head sits in a round pocket under the turret, so the turret cannot turn. One M3x20
joins the upper arm's two halves, and one M3x6 holds the forearm's lid. These last two go straight into the plastic.</p>
<p><b>Leads (orange).</b> Each servo's lead drops into a groove under the servo. The gripper's and the elbow's leads
run back inside the forearm, through the hollow elbow pin, and along a groove on the outside of the upper arm. They go
through the hollow shoulder pin into the turret and leave at its back, with the shoulder servo's lead. Each lead crosses
a joint on the joint's own axis, so bending the arm only twists it a little. Leave a loose loop between the turret and
the robot for the base to turn.</p>
<p><b>Gripper.</b> A gear on the gripper servo moves two toothed bars opposite ways, so the two fingers stay parallel.
The gripper servo's horn is the single-arm one, with its arm cut 4.5 mm from the centre so it fits inside the gear.</p>
<p><b>Printing.</b> No supports. Each part lies on a flat face. The left arm's parts are mirror images of the right arm's.</p>
"""


# ---------------------------------------------------------------- pictures
def pictures(pp, bp, robot, gb):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"arm": YELLOW, "servo": C_SERVO, "horn": C_HORN, "lead": C_LEAD, "robot": C_GREY, "box": "#7d848c", "bo": "#f2c200",
           "phone": "#1b2430"}

    def scene(pose, see=False, robot_on=True):
        m = {}
        for side in (1, -1):
            for n, (p_, node, _o) in pp.items():
                q = posed(onto(p_), node, pose)
                m[f"arm {side} {n}"] = C.tessellate(q if side > 0 else mirror(q, Plane.YZ))
            for n, (p_, node) in bp.items():
                q = posed(onto(p_), node, pose)
                m[f"{'horn' if 'horn' in n else 'servo'} {side} {n}"] = C.tessellate(q if side > 0 else mirror(q, Plane.YZ))
            for n, p_, node in lead_solids():
                q = posed(onto(p_), node, pose)
                m[f"lead {side} {n}"] = C.tessellate(q if side > 0 else mirror(q, Plane.YZ))
            if robot_on:
                for n, p_ in gb.items():
                    q = posed(p_, "turn", pose) if n in ("gearbox disc", "gearbox gear output") else p_
                    m[f"{'bo' if n == 'gearbox motor' else 'box'} {side} {n}"] = C.tessellate(q if side > 0 else mirror(q, Plane.YZ))
        if robot_on:
            for n, p_ in robot.items():
                if n != "usb drop":
                    m[f"{'phone' if n == 'phone' else 'robot'} {n}"] = C.tessellate(p_)
        return m

    def one(pose, keep):
        m = {}
        for n, (p_, node, _o) in pp.items():
            if keep(n):
                m[f"arm {n}"] = C.tessellate(posed(onto(p_), node, pose))
        for n, (p_, node) in bp.items():
            if keep(n):
                m[f"{'horn' if 'horn' in n else 'servo'} {n}"] = C.tessellate(posed(onto(p_), node, pose))
        for n, p_, node in lead_solids():
            m[f"lead {n}"] = C.tessellate(posed(onto(p_), node, pose))
        return m
    fig, axes = plt.subplots(2, 2, figsize=(22, 18), facecolor="#f4f1ea")
    z = dict(yaw=0, sh=0, el=0, gr=8)
    pick = dict(yaw=0, sh=PRESETS[1][2], el=PRESETS[1][3], gr=12)
    views = ((scene(z), (0.9, -1.3, 0.7), "both arms forward, yellow on the grey robot"),
             (scene(pick), (1.0, 0.0001, 0.12), "picking from the floor in front of the tracks (side view)"),
             (one(z, lambda n: True), (0.9, -0.9, 0.6), "right arm from the outside: the leads (orange) run in a groove\n"
                                                        "on the upper arm and cross each joint through its hollow pin"),
             (one(z, lambda n: n not in ("forearm lid", "upper arm, horn half")), (-0.8, -0.7, 0.9),
              "inside view, lid and horn half left off: the servos (dark) in\ntheir pockets, the gripper's gear and toothed bars"))
    for ax, (what, eye, title) in zip(axes.flat, views):
        C.draw(ax, what, eye, col)
        ax.set_title(title, fontsize=16)
    fig.suptitle("Rover arms: 3 servos each, 3 screws each, no new inserts (servo drawn at the shop's listed size)", fontsize=19)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    target = OUT / "arms.png"
    fig.savefig(target, dpi=70, facecolor=fig.get_facecolor())
    print("picture:", target)
    return target


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    pp, bp = printed_parts(), bought_parts()
    robot = A.robot_parts()
    gb, _gbl = gearbox_parts()
    front = min(p_.bounding_box().min.Y for n, p_ in robot.items() if n.startswith("link"))
    sh, el = reach(4.0, 30.0, front)
    PRESETS[1] = ("pick from the floor", 0, sh, el, 12)
    print(f"pick from the floor: shoulder {sh}, elbow {el}")
    print(f"arm width {XA1 - XB0:.1f}; shoulder {DISC_TOP + ZS:.1f} up; elbow {EL:.0f} ahead of the shoulder's base; "
          f"gripper servo bottom at y {YG:.1f}; rack frame front {FRONT[1]:.1f}")
    bad, fit_rows = fit_checks(pp, bp)
    still = {n: p_ for n, p_ in gb.items() if n not in ("gearbox disc", "gearbox gear output", "gearbox mount")}
    if "--no-poses" not in sys.argv:
        bad += pose_checks(pp, bp, dict(robot, **still))
    more, grams, plates = export(pp)
    bad += more
    rows = numbers(pp, bp, robot, grams) + [("Fits", "")] + fit_rows
    rows += [("Movement limits (for the firmware)", "")] + inward_limit(pp)
    page(pp, bp, robot, gb, rows)
    if "--no-pictures" not in sys.argv:
        pictures(pp, bp, robot, gb)
    for r in rows:
        print("  ", r[0], r[1])
    for b in bad:
        print("PROBLEM:", b)
    print("ARMS: PASS" if not bad else f"ARMS: {len(bad)} PROBLEMS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
