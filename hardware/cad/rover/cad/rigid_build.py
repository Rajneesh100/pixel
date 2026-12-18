"""Rigid track base: the balancer's body on the rover's printed tracks, with no suspension and no legs.

Reused as printed (never changed here): both sprockets, the 4 idlers, the track links, the motors, and the balancer's
core with everything on top of it. New prints, 3 big parts and 4 pins:

- track frame (right, left): one solid part per side, printed standing as it sits on the robot. A bar runs inside
  the track loop from idler to idler; at each end it forks into two tines, and the idler turns between them on a pin
  held at both ends; a ring of thin holes round each pin hole makes the slicer print that plastic solid. Beside each idler a thin guide cheek stands each side of the chain, so the chain cannot walk
  off sideways; the runs between the wheels stay open. A 12 mm block on the inside holds the motor's gearbox in a U-shaped cradle, set inboard by what the motor's shaft needs to bring the printed sprocket onto the idlers' line (see SHAFT), and a keel with a saddle plate reaches under the motor's can, so the motor rests at its far end too. A 7 mm plate at the front, the hip ear's own thickness, lies flat on the ear and
  screws to the balancer core's hip ear, where the legs used to pivot (2 x M3x20 into the hip inserts).
  The chain's pull runs sprocket -> motor -> cradle -> bar -> pins -> idlers inside this one part.
- motor bridge: both motor caps and the cross tie in one flat part. 4 x M3x20 down into inserts in the frames clamp
  the two motors and tie the frames together. The core's back half rests on its two rails.
- idler pin x4: a plain printed axle, no screw and no clip. A head at the outer end sits in a recess; the inner end
  is split and carries a small bulge on each half, which springs through the frame's hole and opens behind it.
  It comes out again when pushed back with some force.

    uv run python cad/rigid_build.py    # checks, then writes out/rigid/: stl/, PRINT_LIST.md, pictures

out/ is scratch (not in git). The files that were printed are kept in final/ and are never written here.
"""
import math
import sys
from pathlib import Path

from build123d import (Align, Box, Cone, Cylinder, Mesher, Plane, Pos, Rot, SlotOverall, export_stl, extrude,
                       mirror)

import concepts as C
import sample_build as S

D = S.D
box, prism_yz, tear_x = S.box, S.prism_yz, S.tear_x
ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "out" / "rigid"
sys.path.insert(0, str(ROOT.parent / "balancer" / "cad"))
import layout as BL  # noqa: E402  the balancer's geometry
from params import DEFAULT as BR  # noqa: E402
from parts import clamp as b_clamp, core as b_core, tray as b_tray  # noqa: E402
import bought as b_bought  # noqa: E402

# ---------------------------------------------------------------- frozen geometry (printed parts)
SO = S.SO                                          # 69: the motor's gearbox face, and the frame's outer face
REAR, FRONT, DRIVE = S.REAR, S.FRONT, S.DRIVE      # wheel centres (y, z)
DY, DZ = DRIVE
BORE_R = D.collar_bore(S.RT) / 2                   # 12.6: the bore that fitted the 25 mm gearbox on the balancer
IDLER_X = (S.SO + S.IDLER_BOSS + 0.5, S.WO - S.TRIM)   # 75.5 .. 83.5: the printed idler, where the chain puts it
SCR = S.S                                          # screw sizes: clear 3.4, insert 4.1 x 5.5
BL_ = BR.layout
EAR_FACE = BL_.body_w / 2 + BL_.ear_t + 1.5        # 41.5: face of the core's hip bosses

# ---------------------------------------------------------------- new sizes
Z0 = 8.0                                           # underside of both frames: the bed face, 2.1 mm above the chain
SLAB = dict(x0=62.0, top=27.0, y0=45.0, y=81.0)    # a 7 mm plate (the balancer hip ear's thickness) on the inside
#                                                    of each fork only, where the axle is held: x0..SO, y0..y at
#                                                    both ends, Z0..top. Between them the bar is the frame
CHAIN_X = (S.TX - S.RT.track.width / 2, S.TRACK_OUT)   # 70 .. 92: the chain's two edges
BEAM = dict(x1=90.6, y=51.0, top=21.0)             # bar inside the loop: SO..x1 (chain is 70..92)
WINDOWS = ()                                       # no windows through the bar: a closed box with sparse filling
#                                                    uses less plastic than rails and ties, which print solid
WINDOW_X = (73.0, 84.1)                            # leaves a 4 mm rail on the spine and the outer rail
GUIDE = dict(gap=0.7, t=2.0, inside=1.0, bevel=1.2)   # guide cheeks at the idlers, one each side of the chain: gap to
#                                                    the chain's edge, thickness, how far their rim stays inside the
#                                                    chain's outer face, bevel that leads a stray link back in
TINE_X1 = CHAIN_X[1] + GUIDE["gap"]                # the outer tine runs out to the outer cheek
NOSE_TRIM = 1.0                                    # cut flat off each cheek's end: the frame is 175 long, bed 176
SLOT = (75.0, 84.1)                                # the idler's slot between the tines (idler 75.5..83.5)
TINE_R = 10.5                                      # tine round the pin; the chain's hooks pass at 13.6
# The motor's shaft and the printed sprocket's hole. The sprocket is printed, so its hole is fixed (measured in the STL
# it was printed from): blind, 8.5 mm deep from the hub's end; the first 2.5 mm is a wide counterbore for the motor's
# boss, the last 6 mm is the D profile. The shaft's tip stops on the hole's floor, 3 mm short of the teeth's plane, so
# the shaft's length decides how far inboard of the chain the gearbox has to sit.
HUB_X = D.hub_in(S.RT)                             # 69.5: the hub's inner end, with the sprocket in the chain's plane
HOLE_END = S.WO - ((S.WO - HUB_X) - (S.M.shaft_len - 0.5) - 1.0)   # 78.0: the floor of the sprocket's shaft hole
D_START = S.SO + S.M.boss_h + 0.5                  # 72.0: the hole is D-shaped from here to its floor
# Shaft sizes: the dimension drawing of the 25 mm gearbox family (the TJZ25RB sheet the user sent on 2026-12-01, the one
# RoboticsDNA links from its 25GA listings): shaft 14 +-0.3 out of the gearbox's face, the last 10 +-0.1 D-shaped
# (4 round, 3.5 across the flat), boss 7 x 2. The user's ruler on the real motor agrees: 14-15 out, about 10 of it D.
SHAFT = dict(out=14.0,                             # shaft out of the gearbox's face
             lo=11.5, hi=15.0,                     # the range covered (other listings for 25 mm gearmotors say 11.5-12.1)
             flat=10.0,                            # D-shaped length at the tip
             d=4.0, boss=(7.0, 2.0),               # shaft diameter; the round boss on the gearbox's face (d, height)
             gearbox=19.0, body=50.0, tail=6.0)    # gearbox length for ratios up to 38:1 (the drawing's table); gearbox +
#                                                    370 can (19 + 31, and about 50 in the user's photo); solder tabs
MOTOR_FACE = HOLE_END - SHAFT["out"]               # 64.0: the gearbox's face when the shaft's tip is on the hole's floor
BLOCK = dict(x0=MOTOR_FACE - 12.0, x1=MOTOR_FACE, half=22.0, up=8.0)   # motor block, 12 mm long like the balancer
#                                                    foot's collar, moved inboard to where the shaft puts the gearbox:
#                                                    its outer face is level with the gearbox's face. x0..x1, +-half
#                                                    round the motor, `up` above its axis. The motor slides in it, so
#                                                    the sprocket is lined up on the chain before the cap is tightened
REST = dict(keel=2.4, x0=18.0, saddle=(20.0, 23.0), half=14.0, below=4.0)   # motor rest under the can: an upright
#                                                    keel from the block inwards (thickness, where it ends), and a
#                                                    saddle plate near the can's end (x0..x1, +-y, top below the axis)
CAP_GAP = 0.6                                      # bridge above the block until the screws pull it onto the motor
CAP_SCREW = ((BLOCK["x0"] + BLOCK["x1"]) / 2, 17.0)   # cap screws: x (middle of the block), +-y from the motor's axis
ZC = 62.0                                          # underside of the balancer core, resting on the bridge
YC = 0.0                                           # core centre along the robot; its hips are 60 mm in front
EAR_PLATE = BL_.body_w / 2 + BL_.ear_t             # 40.0: the flat outer face of the core's hip ear
TOWER = dict(gap=0.2, t=BL_.ear_t, y=(-10.0, 14.0), above=9.0, pocket_d=9.2)   # hip plate: a flat plate the SAME
#                                                    thickness as the core's hip ear (7 mm), lying flat on the ear's
#                                                    face (gap closed by the screws). From 10 mm behind the hip screws
#                                                    (the ear's stop peg is behind that) to 14 mm ahead (the ear's
#                                                    front edge); how far it stands above the top screw; the pockets
#                                                    that let it pass over the ear's two hip bosses. A foot of the
#                                                    same thickness joins its bottom to the fork plate
TOWER["x1"] = EAR_PLATE + TOWER["gap"] + TOWER["t"]   # its outer face, where the hip screws' heads sit
EAR_HOLE = 3.8                                     # hip screw holes: loose, so the core settles on the rails first
RAIL = dict(y=((-14.0, -9.0), (17.0, 22.0)), z0=54.5, x=58.0, brace=5.0)   # bridge rails, y from the motor's axis
# Idler pin: a plain printed axle, no screw and no clip. A head at the outer end, a split end at the inner end with
# a small bulge on each half: pushed in, the two halves spring together through the hole and open again behind it.
PIN = dict(shank_d=2.9, hole_d=3.5,                # shank; the frame's holes (the idler's own hole is 3.6)
           head_d=5.4, recess_d=6.2, recess=2.2,   # head, and its recess in the outer cheek: flush, 0.2 below the face
           slot=0.9, bulge=0.4,                    # split end: slot between the two halves, bulge on each half
           play=0.3, back=0.4, land=0.6, front=1.4, nose=0.4,   # bulge along the pin: free play behind the shoulder,
           #                                         45 deg back ramp (holds), flat, gentle front ramp (leads in), nose
           root=66.5)                              # the slot ends here: solid shank from here to the idler
PIN_SHOULDER = SLAB["x0"]                          # the spine's inner face: the split end opens just past it
INSERT_RING = 4.2                                  # the same trick round each cap-screw insert: 4 holes
BOSS = dict(n=6, d=1.2, r=4.6)                     # ring of thin holes round each pin hole: the slicer walls each
#                                                    one, so the plastic round the axle prints solid
HIP_Y = YC + BL_.hip_y
HIP_Z = (ZC + BL_.hip_z - BL_.body_z0, ZC + BL_.hip_z - BL_.pivot_gap - BL_.body_z0)   # upper, lower hip screw
BLOCK_TOP = DZ + BLOCK["up"]
PIN_OUT = TINE_X1 + GUIDE["t"]                     # outer cheek's face: the pin's head sits just below it
RP = D.r_pitch(S.RT)
CHAIN_OUT = RP + S.SNAP_PIN_H                      # from a wheel's centre to the chain's outer face on it
CHEEK_R = CHAIN_OUT - GUIDE["inside"]              # cheek radius: never proud of the chain, so the chain meets
#                                                    the ground or a wall first


# ---------------------------------------------------------------- track frame
def _tine_outline(c):
    """Front tine in (y, z): from the bar's end out round the pin. A circle TINE_R round the pin; underneath, flat on
    the bed and then 45 deg up to the circle, so nothing hangs."""
    cy, cz = c
    yb, r = BEAM["y"], TINE_R
    k = r / math.sqrt(2)
    y1 = cy - cz + r * math.sqrt(2) + Z0                           # where the 45 deg line leaves the bed
    px, pz = yb, BEAM["top"]
    ln = math.hypot(cy - px, cz - pz)
    a = math.atan2(cz - pz, cy - px) + math.asin(r / ln)           # upper tangent from the bar's top corner
    t = math.sqrt(ln * ln - r * r)
    top = (px + t * math.cos(a), pz + t * math.sin(a))
    return [(yb - 0.1, Z0), (y1, Z0), (cy + k, cz - k), (cy, cz), top, (yb - 0.1, pz)]


def _tines(x0, x1):
    front = prism_yz(_tine_outline(FRONT), x0, x1) + D.rod_x(TINE_R, x0, x1, *FRONT)
    return front + mirror(front, Plane.XZ)


def _cheek(x_chain, x_far):
    """One guide cheek at the front idler: a thin disc round the idler's pin, standing beside the chain's edge where
    the chain wraps the idler. x_chain is its face next to the chain, x_far the other. Its rim is bevelled on the
    chain's side, so a link that comes in off line slides back between the two cheeks. Cut off level with the
    frame's underside."""
    r, c = CHEEK_R, GUIDE["bevel"]
    sg = 1 if x_far > x_chain else -1
    disc = D.rod_x(r, x_chain + sg * c, x_far, *FRONT)
    disc += Pos(x_chain, *FRONT) * Rot(0, 90 * sg, 0) * Cone(r - c, r, c + 0.01, align=(Align.CENTER, Align.CENTER,
                                                                                    Align.MIN))
    disc -= box(-300, 300, FRONT[0] + r - NOSE_TRIM, 300, -50, 300)    # nose trimmed flat: the frame fits the bed
    return disc - box(-300, 300, -300, 300, -50, Z0)


def _cheeks():
    """Guide cheeks: at each idler, one on the spine inside the chain and one on the outer tine outside it. The
    chain's runs between the wheels stay open."""
    inner = _cheek(CHAIN_X[0] - GUIDE["gap"], CHAIN_X[0] - GUIDE["gap"] - GUIDE["t"])
    outer = _cheek(TINE_X1, PIN_OUT)
    front = inner + outer
    return front + mirror(front, Plane.XZ)


def make_frame(sx=1):
    """Track frame, right side by default. Prints standing as on the robot, its underside on the bed."""
    s, b, m = SLAB, BEAM, BLOCK
    part = box(s["x0"], SO, s["y0"], s["y"], Z0, s["top"]) + box(s["x0"], SO, -s["y"], -s["y0"], Z0, s["top"])   # fork plates
    part += box(SO - 0.1, b["x1"], -b["y"], b["y"], Z0, b["top"])                       # bar inside the loop
    part += _tines(SO - 0.1, SLOT[0]) + _tines(SLOT[1], TINE_X1)                        # forks
    part += _cheeks()                                                                   # guide cheeks at the idlers
    part += box(m["x0"], m["x1"], DY - m["half"], DY + m["half"], Z0, BLOCK_TOP)        # motor block
    part += box(m["x1"] - 0.1, SO, DY - m["half"], DY + m["half"], Z0, b["top"])        # its neck out to the bar, under
    #                                                                                     the bare length of the shaft
    tx = EAR_PLATE + TOWER["gap"]
    ty = (HIP_Y + TOWER["y"][0], HIP_Y + TOWER["y"][1])
    part += box(tx, TOWER["x1"], *ty, Z0, HIP_Z[0] + TOWER["above"])                    # hip plate, 7 mm
    part += box(TOWER["x1"] - 0.1, s["x0"] + 0.1, *ty, Z0, Z0 + TOWER["t"])             # its foot, 7 mm, to the fork plate
    r = REST                                                                            # motor rest: keel and saddle
    part += box(r["x0"], m["x0"] + 0.1, DY - r["keel"] / 2, DY + r["keel"] / 2, Z0, DZ - BORE_R)
    part += box(*r["saddle"], DY - r["half"], DY + r["half"], Z0, DZ - r["below"]) - D.rod_x(
        BORE_R, r["saddle"][0] - 1, r["saddle"][1] + 1, DY, DZ)
    for y0, y1 in WINDOWS:                                                              # straight down: no roof
        part -= box(*WINDOW_X, y0, y1, Z0 - 1, b["top"] + 1)
    # U cradle: half round under the gearbox, upright sides above its axis, open at the top
    part -= D.rod_x(BORE_R, m["x0"] - 1, m["x1"] + 1, DY, DZ) + box(m["x0"] - 1, m["x1"] + 1, DY - BORE_R,
                                                                   DY + BORE_R, DZ, BLOCK_TOP + 1)
    cx, cy = CAP_SCREW
    for sy in (-1, 1):                                                                  # inserts for the cap screws
        part -= D.rod_z(SCR.insert_d / 2, BLOCK_TOP - SCR.insert_depth, BLOCK_TOP + 1, cx, DY + sy * cy)
        part -= D.rod_z(SCR.clear_d / 2, BLOCK_TOP - SCR.insert_depth - 5.0, BLOCK_TOP - SCR.insert_depth + 0.1, cx,
                        DY + sy * cy)
        k = INSERT_RING / math.sqrt(2)                                                  # solid plastic round the insert
        for ax in (-k, k):
            for ay in (-k, k):
                part -= D.rod_z(BOSS["d"] / 2, BLOCK_TOP - SCR.insert_depth - 3.0, BLOCK_TOP + 1, cx + ax,
                                DY + sy * cy + ay)
    up = (0, 1)
    for c in (REAR, FRONT):                                                             # idler pins
        part -= tear_x(PIN["recess_d"] / 2, PIN_OUT - PIN["recess"], PIN_OUT + 1, *c, up)   # the head's recess
        part -= tear_x(PIN["hole_d"] / 2, PIN_SHOULDER - 1, PIN_OUT, *c, up)             # shank, held both sides
        for k in range(BOSS["n"]):                                                      # solid plastic round the axle
            a = math.radians(30 + k * 360 / BOSS["n"])
            part -= D.rod_x(BOSS["d"] / 2, PIN_SHOULDER - 1, PIN_OUT + 1, c[0] + BOSS["r"] * math.cos(a),
                            c[1] + BOSS["r"] * math.sin(a))
    for z in HIP_Z:                                                                     # hip screws into the core
        part -= tear_x(EAR_HOLE / 2, tx - 1, TOWER["x1"] + 1, HIP_Y, z, up)
        part -= tear_x(TOWER["pocket_d"] / 2, tx - 1, EAR_FACE + 0.4, HIP_Y, z, up)      # over the ear's hip boss
    return part if sx > 0 else mirror(part, Plane.YZ)


# ---------------------------------------------------------------- motor bridge
def make_bridge():
    """Both motor caps and the cross tie: two rails, and a diagonal from each cap to the middle of the front rail.
    Two rails alone are a ladder, which leans over when one track pushes forward and the other back; the diagonals
    make triangles of it. They meet on the front rail, clear of the two wire holes in the core's floor. Prints top
    face down: the grooves open upward, the rails and diagonals lie on the bed."""
    m = BLOCK
    z0 = BLOCK_TOP + CAP_GAP
    part = None
    for sx in (-1, 1):
        blk = box(sx * m["x0"], sx * m["x1"], DY - m["half"], DY + m["half"], z0, ZC)
        part = blk if part is None else part + blk
    for y0, y1 in RAIL["y"]:
        part += box(-RAIL["x"], RAIL["x"], DY + y0, DY + y1, RAIL["z0"], ZC)
    (r0, r1), (f0, f1) = RAIL["y"]                                   # rear rail, front rail
    ya, yb = DY + (r0 + r1) / 2, DY + (f0 + f1) / 2
    ln = math.hypot(m["x0"], yb - ya)
    for sx in (-1, 1):                                               # V brace: no more ladder that can lean over
        ang = math.degrees(math.atan2(yb - ya, -sx * m["x0"]))
        part += Pos(sx * m["x0"] / 2, (ya + yb) / 2, (RAIL["z0"] + ZC) / 2) * Rot(0, 0, ang) * Box(
            ln + 4.0, RAIL["brace"], ZC - RAIL["z0"])
    cx, cy = CAP_SCREW
    for sx in (-1, 1):
        part -= D.rod_x(BORE_R, sx * (m["x0"] - 1), sx * (m["x1"] + 1), DY, DZ)
        for sy in (-1, 1):
            part -= D.rod_z(SCR.clear_d / 2, z0 - 1, ZC + 1, sx * cx, DY + sy * cy)
    return part


# ---------------------------------------------------------------- idler pin
def pin_stations():
    """Along the pin, from the idler side: back ramp starts, flat starts, flat ends, front ramp ends, tip."""
    q = PIN
    xa = PIN_SHOULDER - q["play"]
    xb = xa - q["back"]
    xc = xb - q["land"]
    xd = xc - q["front"]
    return xa, xb, xc, xd, xd - q["nose"]


PIN_SETS = (("idler_pin_easy", 0.3, 1), ("idler_pin", 0.4, 2), ("idler_pin_firm", 0.5, 3))   # name, bulge, marks


def make_pin(sx=1, c=None, bulge=None, marks=0):
    """Idler pin (right rear by default), pushed in from outside the track until its head sits in the outer cheek's
    recess. The shank carries the idler and is held in the frame on both sides of it. The inner end is split by a
    slot; each half carries a small bulge that is wider than the hole. Going in, the halves spring together; past the
    hole's end they open again, and the pin stays put until it is pushed back out with some force. Prints lying on
    its flat with the slot upright, so the two halves bend within the layers."""
    y, z = c or REAR
    q = PIN
    rs, e = q["shank_d"] / 2, bulge or q["bulge"]
    xa, xb, xc, xd, tip = pin_stations()
    xh = PIN_OUT - q["recess"]
    pin = D.rod_x(q["head_d"] / 2, xh, PIN_OUT - 0.2, y, z) + D.rod_x(rs, xd, xh + 0.01, y, z)
    pin += Pos(tip, y, z) * Rot(0, 90, 0) * Cone(rs - 0.4, rs, q["nose"] + 0.01, align=(Align.CENTER, Align.CENTER,
                                                                                      Align.MIN))
    def ramp(sg, x0, x1, e0, e1):
        """The shank's own round section, shifted sideways by e0 at x0 and by e1 at x1: a true ramp. Kept below
        0.9 mm above the pin's axis: higher up the shifted surface runs almost along the shank's own, and the
        bulge would add nothing there."""
        ang = math.degrees(math.atan2(sg * (e1 - e0), x1 - x0))
        rod = Pos((x0 + x1) / 2, y + sg * (e0 + e1) / 2, z) * Rot(0, 0, ang) * Rot(0, 90, 0) * Cylinder(rs, 8.0)
        return rod & box(x1, x0, y - 5, y + 5, z - 5, z + 0.9)

    # the slot first, out of the plain shank: one round-ended cutter from beyond the tip to the root. Then each
    # half's bulge is added on its own side of the slot, so nothing has to be cut out of the bulges afterwards
    x0, w = tip - 2.0, q["slot"] / 2
    pin -= Pos((x0 + q["root"]) / 2, y, z - 5) * extrude(SlotOverall(q["root"] - x0, q["slot"]), 10)
    for sg in (-1, 1):                                             # back ramp (holds), flat, front ramp (leads in)
        side = box(x0, q["root"], y + sg * w, y + sg * 5, z - 5, z + 5)
        for x_a, x_b, e_a, e_b in ((xa, xb, 0.0, e), (xb, xc, e, e), (xc, xd, e, 0.0)):
            pin += ramp(sg, x_a, x_b, e_a, e_b) & side
    pin -= box(tip - 1, PIN_OUT + 1, y - 5, y + 5, z - 5, z - (rs - 0.1))               # the printing flat
    top = z + q["head_d"] / 2
    for k in range(marks):                                         # grooves across the head: 1 easy, 2 normal, 3 firm
        off = (k - (marks - 1) / 2) * 1.2
        pin -= box(xh - 1, PIN_OUT + 1, y + off - 0.3, y + off + 0.3, top - 0.7, top + 1)
    return pin if sx > 0 else mirror(pin, Plane.YZ)


def snap_numbers(bulge=None) -> dict:
    """The split end as a spring: how far each half bends, the strain at its root, and the push and pull forces.
    Printed holes come out about 0.3 small and printed pins about 0.1 big (the balancer's stud tests)."""
    q = dict(PIN, bulge=bulge or PIN["bulge"])
    xa, xb, xc, xd, tip = pin_stations()
    t = (q["shank_d"] - q["slot"]) / 2                             # each half, across the bend
    arm = q["root"] - (xb + xc) / 2                                # slot's end to the bulge
    hole = q["hole_d"] - 0.3
    bend = (q["shank_d"] + 0.1 + 2 * q["bulge"] - hole) / 2        # each half, to pass the hole
    stop = q["slot"] / 2                                           # the halves touch: it cannot bend further
    strain = lambda d: 3 * d * t / (2 * arm ** 2)                  # noqa: E731
    k = 3 * 2600 * (2.2 * t ** 3 / 12) / arm ** 3                  # N/mm per half (PLA 2600 MPa, half about 2.2 tall)
    fr = k * bend
    back, front = 1.0, q["bulge"] / q["front"]                     # ramp slopes
    force = lambda slope, mu: 2 * fr * (slope + mu) / (1 - mu * slope)   # noqa: E731
    return dict(t=t, arm=arm, bend=bend, stop=stop, strain=strain(bend), strain_stop=strain(stop), lip=bend,
                push=(force(front, 0.12), force(front, 0.38)), pull=(force(back, 0.12), force(back, 0.38)))


# ---------------------------------------------------------------- the balancer's body, as printed
def body() -> dict:
    """The balancer's core and what sits on it, moved to where the new frames hold it. Printed and bought parts:
    only for the checks and the pictures."""
    move = Pos(0, YC, ZC - BL_.body_z0)
    out = {"core": b_core.make_core(BR), "floor": b_core.make_floor(BR), "tray": b_tray.make_tray(BR),
           "traylid": b_tray.make_lid(BR), "clamp": b_clamp.make_base(BR)}
    blocks = b_bought.blocks(BR)
    for n in ("battery", "phone", "breadboard", "ESP32"):
        if n in blocks:
            out[n] = blocks[n]
    return {n: move * p for n, p in out.items()}


def motors(face=None, split=False) -> dict:
    """Both motors with their shafts, placed where the printed sprocket's hole puts them: the shaft's tip on the
    floor of the hole (0.05 mm off it, so the overlap test is clean), the sprocket in the chain's plane. The shaft is
    built in the sprocket's own frame, so its flat lies on the flat in the sprocket's hole. `face`: the gearbox
    face's x, for a shaft of another length. `split`: body and shaft as separate parts, for the pictures."""
    q = SHAFT
    f = MOTOR_FACE if face is None else face
    body = (D.rod_x(S.M.d / 2, f - q["body"], f, DY, DZ) + D.rod_x(5.0, f - q["body"] - q["tail"], f - q["body"], DY, DZ)
            + D.rod_x(q["boss"][0] / 2, f, f + q["boss"][1], DY, DZ))
    z_tip = S.WO - (f + (HOLE_END - MOTOR_FACE)) + 0.05              # along the sprocket's axis, 0 = its outer face plane
    z_flat, z_face = z_tip + q["flat"], S.WO - f
    r = q["d"] / 2
    d_part = D.rod_z(r, z_tip, z_flat) & box(-r - 1, r + 1, -(S.M.shaft_flat - r), r + 1, z_tip - 1, z_flat + 1)
    shaft = d_part + D.rod_z(r, z_flat - 0.01, z_face + 0.01)
    out = {}
    for sx, side in ((1, "R"), (-1, "L")):
        b = body if sx > 0 else mirror(body, Plane.YZ)
        sh = Pos(sx * S.WO, *DRIVE) * Rot(0, -90 * sx, 0) * Rot(0, 0, S.PHASES[side][0]) * shaft
        if split:
            out[f"motor {side}"], out[f"shaft {side}"] = b, sh
        else:
            out[f"motor {side}"] = b + sh
    return out


def shaft_checks(parts) -> list:
    """The motor's shaft against the printed sprocket, for the whole range of shaft lengths: the hole measured on the
    sprocket's solid, the shaft inside it without overlap, enough gearbox in the clamp, the two motors clear of each
    other in the middle."""
    bad, q, m = [], SHAFT, BLOCK
    sp = parts["sprocket R"]
    floor = (sp & D.rod_x(0.4, 60, 95, DY, DZ)).bounding_box().min.X       # first plastic on the axis
    hub = sp.bounding_box().min.X

    def solid(x):
        """Is there plastic 2.3 to 4 mm from the axis at x? (No in the counterbore, yes round the D hole.)"""
        ring = sp & (D.rod_x(4.0, x - 0.05, x + 0.05, DY, DZ) - D.rod_x(2.3, x - 0.06, x + 0.06, DY, DZ))
        return ring is not None and ring.volume > 0.5

    print(f"0. printed sprocket: hub end at x {hub:.2f}, shaft hole {floor - hub:.2f} mm deep (floor at x {floor:.2f}), "
          f"D-shaped for the last {floor - D_START:.1f} mm; teeth and idlers at x {S.TX:.1f}")
    if abs(floor - HOLE_END) > 0.02 or abs(hub - HUB_X) > 0.02 or solid(D_START - 0.3) or not solid(D_START + 0.3):
        bad.append("the sprocket's shaft hole is not where the motor's position assumes")
    for side in "RL":
        v = overlap(parts[f"motor {side}"], parts[f"sprocket {side}"])
        if v > 0.05:
            bad.append(f"motor {side}'s shaft does not fit the sprocket's hole: {v:.2f} mm3 overlap")
    if q["flat"] < HOLE_END - D_START:
        bad.append("the shaft's D length is shorter than the D part of the sprocket's hole")
    for name, ln in (("as measured", q["out"]), ("shortest", q["lo"]), ("longest", q["hi"])):
        f = HOLE_END - ln
        grip = min(m["x1"], f) - max(m["x0"], f - q["gearbox"])
        tails = 2 * (f - q["body"] - q["tail"])
        print(f"0. shaft {ln:.1f} mm ({name}): gearbox face at x {f:.1f}, {HUB_X - f:.1f} mm from the sprocket's hub; "
              f"{grip:.1f} mm of gearbox in the clamp; {min(q['flat'], HOLE_END - D_START):.0f} mm of D in the "
              f"sprocket; {tails:.0f} mm between the two motors' tails")
        if grip < 10.0 or tails < 5.0 or f + q["boss"][1] > D_START:
            bad.append(f"shaft {ln} mm: too little gearbox in the clamp, the motors meet in the middle, or the boss "
                       "hits the sprocket")
    lim = HOLE_END - q["hi"] - 2.5
    print(f"0. the two motors stay 5 mm apart as long as a motor is under {lim:.0f} mm from gearbox face to tab tips")
    return bad


def screws() -> dict:
    """Every new screw as (shank, head + the driver's way in), for the clearance check."""
    out = {}
    cx, cy = CAP_SCREW
    for sx, side in ((1, "R"), (-1, "L")):
        for sy in (-1, 1):
            x, y = sx * cx, DY + sy * cy
            out[f"cap {side}{sy:+d}"] = (D.rod_z(1.45, ZC - 20, ZC, x, y),
                                         D.rod_z(3.5, ZC + 0.05, ZC + 3.2, x, y) + D.rod_z(3.0, ZC + 3.2, ZC + 28, x, y))
        xh = TOWER["x1"]
        for k, z in enumerate(HIP_Z):
            shank = D.rod_x(1.45, xh - 20, xh, HIP_Y, z)
            head = D.rod_x(3.5, xh + 0.05, xh + 3.2, HIP_Y, z) + D.rod_x(3.0, xh + 3.2, 150, HIP_Y, z)
            out[f"hip {side}{k}"] = (shank, head) if sx > 0 else (mirror(shank, Plane.YZ), mirror(head, Plane.YZ))
    return out


def place() -> dict:
    parts = {"bridge": make_bridge()}
    for sx, side in ((1, "R"), (-1, "L")):
        parts[f"frame {side}"] = make_frame(sx)
        for k, c in enumerate((REAR, FRONT)):
            parts[f"pin {side} {k}"] = make_pin(sx, c)
    parts.update(motors())
    parts.update(S.tracks())
    parts.update(body())
    return parts


NEW = ("frame", "bridge", "pin")
# pairs that share space on purpose: a shaft in its hole, the battery in the core, boards in the tray
ALLOWED = [("battery", "core"), ("battery", "floor"), ("breadboard", "tray"), ("ESP32", "tray"),
           ("ESP32", "breadboard"), ("phone", "clamp")]


def _allowed(a, b):
    return any((a.startswith(p) and b.startswith(q)) or (a.startswith(q) and b.startswith(p)) for p, q in ALLOWED)


def overlap(a, b):
    """Shared volume by the union method (build123d's `&` sometimes returns nothing wrongly)."""
    return a.volume + b.volume - (a + b).volume


def near(a, b, pad=0.0):
    return all(getattr(a.min, k) - pad < getattr(b.max, k) and getattr(b.min, k) - pad < getattr(a.max, k)
               for k in "XYZ")


def checks(parts) -> list:
    bad = shaft_checks(parts)
    bbs = {n: p.bounding_box() for n, p in parts.items()}
    new = [n for n in parts if n.split()[0] in NEW]
    n_pairs = 0
    for a in new:                                                    # 1. new parts against everything
        for b in parts:
            if a == b or (b in new and b < a) or _allowed(a, b) or not near(bbs[a], bbs[b]):
                continue
            n_pairs += 1
            v = overlap(parts[a], parts[b])
            if v > 0.3:
                bad.append(f"{a} overlaps {b}: {v:.1f} mm3")
    print(f"1. {n_pairs} neighbouring pairs tested for overlap (new parts against every part)")
    for name, (shank, head) in screws().items():                     # 2. screws: shank, head, driver
        for n, p in parts.items():
            for what, solid in (("shank", shank), ("head/driver", head)):
                if near(solid.bounding_box(), bbs[n]) and overlap(p, solid) > 0.05:
                    bad.append(f"screw {name}: {what} blocked by {n}")
    print(f"2. {len(screws())} screws tested: shank, head and the driver's way in")
    gaps = {}                                                        # 3. room round the moving parts
    for side in ("R", "L"):
        f = parts[f"frame {side}"]
        inside = f & (box(SO + 0.5, 300, -300, 300, -50, 300) if side == "R" else box(-300, -SO - 0.5, -300, 300, -50, 300))
        ib = inside.bounding_box()
        for n in [q for q in parts if q.startswith(f"link {side} ")]:
            if near(bbs[n], ib, 6.0):
                gaps["bar, forks and guide cheeks to chain"] = min(gaps.get("bar, forks and guide cheeks to chain", 99.0),
                                                                  inside.distance_to(parts[n]))
        movers = [n for n in parts if n.endswith(f" {side}") and n.split()[0] in ("sprocket", "rear", "front")]
        movers += [n for n in parts if n.startswith(f"link {side} ")]
        for n in movers:
            if near(bbs[n], bbs[f"frame {side}"], 3.0):
                key = "chain" if n.startswith("link") else n.rsplit(" ", 1)[0]
                gaps[key] = min(gaps.get(key, 99.0), f.distance_to(parts[n]))
        for k, who in enumerate(("rear idler", "front idler")):
            g = parts[f"pin {side} {k}"].distance_to(parts[f"{who} {side}"])
            gaps["pin in idler hole"] = min(gaps.get("pin in idler hole", 99.0), g)
    for k, g in gaps.items():
        print(f"3. pin in the idler's hole: {g:.2f} mm clear all round" if k == "pin in idler hole" else
              f"3. smallest gap, {k}: {g:.2f} mm" if k.startswith("bar") else f"3. smallest gap, frame to {k}: {g:.2f} mm")
        if g < (0.3 if k == "pin in idler hole" else 0.45):
            bad.append(f"gap to {k} is only {g:.2f} mm")
    for name, builder, *_ in PRINTS:                                 # 4. one piece each, and a sound solid
        made = builder()
        if len(made.solids()) != 1:
            bad.append(f"{name} is {len(made.solids())} loose pieces")
        if not made.is_valid:
            bad.append(f"{name} is not a sound solid")
    print("4. every new part is one piece" if not any("loose" in b for b in bad) else "4. LOOSE PIECES")
    q = PIN                                                          # 4b. the pin's split end as a spring
    for name, bulge, marks in PIN_SETS:
        n = snap_numbers(bulge)
        print(f"4b. {name} ({marks} mark{'s' if marks > 1 else ''}, bulge {bulge}): each half bends {n['bend']:.2f} mm "
              f"to pass (it can bend {n['stop']:.2f}); strain {100 * n['strain']:.1f} %; push in {n['push'][0]:.0f}-"
              f"{n['push'][1]:.0f} N, pull out {n['pull'][0]:.0f}-{n['pull'][1]:.0f} N")
        if n["bend"] > n["stop"] - 0.04 or n["bend"] < 0.15 or n["strain_stop"] > 0.026:
            bad.append(f"{name}: its split end cannot pass the hole, holds too little, or bends too far")
        # the shape itself, measured: the slot is really cut, and the bulge and the shank are the sizes asked for
        pin = make_pin(bulge=bulge, marks=marks)
        xa, xb, xc, xd, tip = pin_stations()
        y, z = REAR
        left = pin & box(tip + 0.2, q["root"] - 1.0, y - q["slot"] / 2 + 0.1, y + q["slot"] / 2 - 0.1, z - 5, z + 5)
        wide = (pin & box(xc, xb, y - 5, y + 5, z - 0.2, z + 0.2)).bounding_box().size.Y
        shank = (pin & box(q["root"] + 2, q["root"] + 3, y - 5, y + 5, z - 0.2, z + 0.2)).bounding_box().size.Y
        if (left is not None and left.volume > 0.01) or abs(wide - q["shank_d"] - 2 * bulge) > 0.02                 or abs(shank - q["shank_d"]) > 0.02:
            bad.append(f"{name}: slot not cut, or bulge {wide:.2f} / shank {shank:.2f} not as designed")
    if q["shank_d"] > S.RT.track.idler_bore - 0.7 or q["head_d"] < q["hole_d"] + 1.5 or q["root"] > SLOT[0] - 5.0:
        bad.append("pin: shank too big for the idler, head too small to stop, or too little solid shank in the frame")
    return bad


def printed_g(part, walls=3, infill=0.10):
    """Roughly what the slicer uses: `walls` lines (0.42 mm) and 5 layers top and bottom from every face, infill inside."""
    v = part.volume
    shell = min(v, part.area * walls * 0.42)
    return (shell + infill * (v - shell)) / 1000 * 1.24


PRINTS = [  # name, builder, qty, how it lies on the bed, orientation, solid
    ("track_frame_R", lambda: make_frame(1), 1, "standing as on the robot, underside down", None, False),
    ("track_frame_L", lambda: make_frame(-1), 1, "standing as on the robot, underside down", None, False),
    ("motor_bridge", make_bridge, 1, "top face down, grooves up", S.FLIP, False),
] + [(name, lambda b=bulge, k=marks: make_pin(bulge=b, marks=k), 4,
      f"lying on its flat, solid, brim on; {marks} mark{'s' if marks > 1 else ''} on the head", None, True)
     for name, bulge, marks in PIN_SETS]
COL = dict(frame="#e08a2e", bridge="#e0b02e", pin="#d6312b", shaft="#1f6fd1", sprocket="#8a8f96", rear="#8a8f96", front="#8a8f96",
           link="#2e2e2e", motor="#c4c4c4", core="#5d6066", floor="#5d6066", tray="#6b6f76", traylid="#6b6f76",
           clamp="#6b6f76", battery="#1f6fd1", phone="#0f1720", breadboard="#f2f2f2", ESP32="#1e8f4e")


def stability(parts) -> str:
    """Centre of mass and tipping angles, from the balancer's mass list and the new parts."""
    dz = ZC - BL_.body_z0
    items = [(g, (p[0], p[1] + YC, p[2] + dz)) for n, g, p in BL.masses(BR)
             if n in ("phone", "phone clamp", "electronics", "tray + lid", "battery", "core body")]
    for n, p in parts.items():
        c = p.center()
        first = n.split()[0]
        if first == "motor":
            items.append((BR.parts.motor_mass, (c.X, c.Y, c.Z)))
        elif first in NEW:
            items.append((printed_g(p), (c.X, c.Y, c.Z)))
        elif first == "link":
            items.append((p.volume / 1000 * 1.24, (c.X, c.Y, c.Z)))
        elif first in ("sprocket", "rear", "front"):
            items.append((3.0, (c.X, c.Y, c.Z)))
    total = sum(g for g, _ in items)
    com = [sum(g * c[i] for g, c in items) / total for i in range(3)]
    side = S.TRACK_OUT - abs(com[0])
    fwd, back = FRONT[0] - com[1], com[1] - REAR[0]
    return (f"about {total:.0f} g with the phone; centre of mass {com[2]:.0f} mm up, {com[1]:+.0f} mm from the middle "
            f"of the tracks; tips at a {math.degrees(math.atan2(side, com[2])):.0f} deg side slope, "
            f"{math.degrees(math.atan2(fwd, com[2])):.0f} deg forward, {math.degrees(math.atan2(back, com[2])):.0f} "
            "deg backward")


def _save(fig, name):
    """Save a picture; if the file is open in a viewer (locked on Windows), save beside it under the next free name."""
    for k in range(20):
        target = OUT / (name if k == 0 else name.replace(".png", f"_{k}.png"))
        try:
            fig.savefig(target, dpi=70, facecolor=fig.get_facecolor())
            return target
        except OSError:
            continue
    raise OSError(f"cannot write {name}")


def pictures(parts):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    shots = []
    meshes = {n: C.tessellate(p) for n, p in parts.items()}
    drive = NEW + ("sprocket", "rear", "front", "link", "motor")
    base = {n: m for n, m in meshes.items() if n.split()[0] in drive}
    fig, axes = plt.subplots(2, 3, figsize=(24, 15), facecolor="#f4f1ea")
    for ax, (what, eye, title) in zip(axes.flat, (
            (meshes, (-0.9, 1.4, 0.5), "whole robot, front left (new prints in orange and yellow)"),
            (meshes, (0.0001, -1.0, 0.12), "from behind"),
            (meshes, (1.0, 0.0001, 0.03), "right side"),
            (base, (-0.8, 1.2, 0.75), "the new base alone, front left"),
            (base, (0.9, -1.2, 0.8), "the new base alone, back right"),
            (base, (0.0001, -0.12, 1.0), "the new base alone, from above (front at the top)"))):
        C.draw(ax, what, eye, COL)
        ax.set_title(title, fontsize=16)
    fig.tight_layout()
    shots.append(_save(fig, "rigid_robot.png"))
    # how the loads are carried: cuts through the right side
    right = {n: p for n, p in parts.items() if n.split()[0] in drive and "L" not in n.split()[1:]}

    def sliced(names, cut):
        out = {}
        for n in names:
            if not near(right[n].bounding_box(), cut.bounding_box()):
                continue
            if n.startswith("pin"):                                  # pins are drawn whole: they are what the cut shows
                out[n] = C.tessellate(right[n])
                continue
            q = right[n] & cut
            if q is not None and q.volume > 0.01:
                out[n] = C.tessellate(q)
        return out

    fig, axes = plt.subplots(2, 2, figsize=(22, 15), facecolor="#f4f1ea")
    axes = axes.flat
    cut = box(-300, 300, -300, 300, -50, FRONT[1])                   # everything below the idler pins
    C.draw(axes[0], sliced([n for n in right if n != "bridge" and n.split()[0] not in ("motor", "sprocket")], cut),
           (0.45, -0.3, 1.0), COL)
    axes[0].set_title("cut at the idler pins, from above:\neach red pin is held on both sides of its grey idler",
                      fontsize=14)
    cut = box(-300, CAP_SCREW[0], -300, 300, -50, 300)               # through the cap screws
    C.draw(axes[1], sliced([n for n in right if n.split()[0] not in ("link", "rear", "front", "sprocket", "pin")], cut),
           (1.0, -0.35, 0.3), COL)
    axes[1].set_title("cut through the motor holder, from outside:\nU cradle in the frame (orange), cap in the "
                      "bridge (yellow)", fontsize=14)
    C.draw(axes[2], {n: m for n, m in meshes.items() if n in ("frame R", "pin R 0", "pin R 1")}, (0.9, -1.0, 0.7), COL)
    axes[2].set_title("right track frame with its two pins, standing as it prints", fontsize=14)
    C.draw(axes[3], {"pin": C.tessellate(make_pin())}, (0.0001, -0.55, 1.0), COL)
    axes[3].set_title("idler pin, enlarged, seen from above as it lies on the bed:\nhead on the right, split end with "
                      "its two bulges on the left", fontsize=14)
    fig.tight_layout()
    shots.append(_save(fig, "rigid_how.png"))
    print("pictures:", *shots)


def shaft_picture(parts):
    """out/rigid/rigid_shaft.png: the right drive cut level with the motor's axis and seen from above, so the shaft,
    the sprocket's hole and the line of the idlers can be checked by eye."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    show = {n: p for n, p in parts.items() if n in ("frame R", "sprocket R", "rear idler R", "front idler R", "pin R 0",
                                                    "pin R 1") or n.startswith("link R ")}
    show.update({n: p for n, p in motors(split=True).items() if n.endswith(" R")})
    fig, axes = plt.subplots(1, 2, figsize=(22, 9), facecolor="#f4f1ea")
    for ax, cut, title in (
            (axes[0], box(0, 300, -300, 300, -50, DZ), "right track cut level with the motor's axis, seen from above"),
            (axes[1], box(MOTOR_FACE - 30, 300, DY - 26, DY + 26, -50, DZ), f"close-up: shaft (blue) {SHAFT['out']} mm out of the gearbox, its tip on the floor of the sprocket's hole;" + chr(10) + "the sprocket's teeth are on the same line as the idlers' teeth")):
        meshes = {}
        for n, p in show.items():
            if not near(p.bounding_box(), cut.bounding_box()):
                continue
            q = p & cut
            if q is not None and q.volume > 0.01:
                meshes[n] = C.tessellate(q)
        C.draw(ax, meshes, (-1.0, 0.0001, 14.0), COL)
        ax.set_title(title, fontsize=14)
    fig.tight_layout()
    print("picture:", _save(fig, "rigid_shaft.png"))


def page(parts):
    """out/rigid/rigid_3d.html: the assembly as a 3D page to spin, with a pull-apart slider (needs internet)."""
    import json

    import view3d as V
    groups = {}
    for name, p in parts.items():
        key = f"track links {name.split()[1]} ({S.RT.track.links}, reused)" if name.startswith("link") else name
        groups.setdefault(key, []).append(p)
    out = []
    for name, ps in groups.items():
        v, t = V.merge([V.mesh(p, 0.4 if name.startswith("track") else 0.25) for p in ps])
        xs, ys, zs = v[0::3], v[1::3], v[2::3]
        first = name.split()[0]
        grp = ("new prints" if first in NEW else "bought parts" if first in ("motor", "battery", "phone", "breadboard", "ESP32")
               else "printed already (reused)")
        out.append(dict(n=name, g=grp, c=COL.get(first, "#9aa0a8"),
                        s=f"{max(ys) - min(ys):.1f} x {max(xs) - min(xs):.1f} x {max(zs) - min(zs):.1f}", v=v, t=t))
    order = {"new prints": 0, "printed already (reused)": 1, "bought parts": 2}
    out.sort(key=lambda q: (order[q["g"]], q["n"]))
    keys = [("Motor holder", ""), ("bore (cradle and cap)", f"{2 * BORE_R:.1f} mm, {BLOCK['x1'] - BLOCK['x0']:.0f} mm long"),
            ("gearbox face to the sprocket's hub", f"{HUB_X - MOTOR_FACE:.1f} mm, for a {SHAFT['out']} mm shaft"),
            ("shaft lengths covered", f"{SHAFT['lo']} to {SHAFT['hi']} mm (the motor slides in the clamp)"),
            ("sprocket's shaft hole (printed)", f"{HOLE_END - HUB_X:.1f} mm deep, last {HOLE_END - D_START:.0f} mm D"),
            ("gap that the cap screws close", f"{CAP_GAP:.1f} mm"),
            ("Idler pins (no screw, no clip)", ""),
            ("shank / idler hole / frame hole", f"{PIN['shank_d']} / {S.RT.track.idler_bore} / {PIN['hole_d']} mm"),
            ("split end: slot / bulge each side", f"{PIN['slot']} / {PIN['bulge']} mm"),
            ("head / its recess", f"{PIN['head_d']} / {PIN['recess_d']} mm"),
            ("idler in its slot", f"{IDLER_X[0] - SLOT[0]:.1f} and {SLOT[1] - IDLER_X[1]:.1f} mm free"),
            ("Chain guide cheeks (at both idlers)", ""), ("gap to the chain, each side", f"{GUIDE['gap']:.1f} mm"),
            ("radius / thickness", f"{CHEEK_R:.1f} / {GUIDE['t']:.1f} mm (chain's outer face is at {CHAIN_OUT:.1f})"),
            ("Core", ""), ("underside above the ground", f"{ZC:.0f} mm"),
            ("hip screws above the ground", f"{HIP_Z[1]:.0f} and {HIP_Z[0]:.0f} mm, {HIP_Y:.0f} mm ahead of centre"),
            ("frames' underside above the ground", f"{Z0:.0f} mm")]
    path = OUT / "rigid_3d.html"
    path.write_text(V.HTML.replace("__DATA__", json.dumps(dict(parts=out, keys=keys), separators=(",", ":")))
                    .replace("Rover, 3D", "Rigid track base, 3D"), encoding="utf-8")
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB)")


PLATES = {  # plate: (settings, rows of part names)
    "R1_track_frames": ("3 walls, 10 % infill, no supports", [["track_frame_R", "track_frame_L"]]),
    "R2_motor_bridge": ("3 walls, 10 % infill, no supports", [["motor_bridge"]]),
    "R3_idler_pins": ("solid (6 walls), brim ON; 4 of each tightness, marked 1 (easy), 2 (normal), 3 (firm) on the "
                      "head: use the set that clicks best", [[name] * 4 for name, _b, _k in PIN_SETS]),
}


COMBO = dict(bed=180.0, gap=2.0,                   # frames-and-pins plate: bed size, gap between the two frames
             tab=(2.0, 7.5, 0.2),                  # tab under each pin: past each end, width, thickness (one layer)
             pitch=8.5, col_gap=3.0, clear=2.0)    # pins: row pitch, gap between the two columns, least gap to a frame


def make_pin_on_tab(bulge, marks):
    """A pin as it lies on the bed, on a one-layer tab that does a brim's job (the frames beside it are too long
    for the bed to take a brim, and a brim cannot be switched on for the pins alone here). Peel the tab off."""
    pin = S.flat(make_pin(bulge=bulge, marks=marks), None)
    bb = pin.bounding_box()
    ex, w, t = COMBO["tab"]
    return pin + box(bb.min.X - ex, bb.max.X + ex, -w / 2, w / 2, 0, t)


def combined_plate(out) -> str:
    """R1_frames_and_pins.3mf: both frames facing each other as on the robot, 2 mm apart, and the 12 pins in the
    open space between them (between the motor rests and the hip plates). Positions are bed positions: slice it
    without re-arranging. The motor bridge is 128 mm long and that space is about 100, so it stays on its own plate."""
    c = COMBO
    fr = Pos(0, 0, -Z0) * make_frame(1)
    bb = fr.bounding_box()
    fr = Pos(c["gap"] / 2 - bb.min.X, -bb.center().Y, 0) * fr                  # right frame: inner tip 1 mm from the middle
    fl = mirror(fr, Plane.YZ)
    placed = [("track_frame_R", fr), ("track_frame_L", fl)]
    # the open space: in front of the motor blocks, behind the hip plates
    y0 = (DY + BLOCK["half"]) + c["clear"] - bb.center().Y
    y1 = (HIP_Y + TOWER["y"][0]) - c["clear"] - bb.center().Y
    pins = [make_pin_on_tab(b, k) for _n, b, k in PIN_SETS for _ in range(2)]  # 6 rows of 2: easy, normal, firm
    pb = pins[0].bounding_box()
    rows_h = (len(pins) - 1) * c["pitch"] + pb.size.Y
    assert rows_h <= y1 - y0, f"pins need {rows_h:.1f} mm, the space is {y1 - y0:.1f}"
    ys = (y0 + y1) / 2 - rows_h / 2 + pb.size.Y / 2
    for i, pin in enumerate(pins):
        for sx in (-1, 1):
            q = Pos(sx * (c["col_gap"] / 2 + pb.size.X / 2), ys + i * c["pitch"], 0) * (pin if sx > 0 else mirror(pin, Plane.YZ))
            placed.append((PIN_SETS[i // 2][0], q))
    # checks: on the bed, every pin a sound single solid, and clear of both frames
    half = c["bed"] / 2
    worst = 99.0
    for name, q in placed:
        b = q.bounding_box()
        assert max(abs(b.min.X), abs(b.max.X), abs(b.min.Y), abs(b.max.Y)) <= half - 1.5 and b.min.Z > -0.01, name
        if name.startswith("idler_pin"):
            assert len(q.solids()) == 1 and q.is_valid, name
            worst = min(worst, q.distance_to(fr), q.distance_to(fl))
    assert worst >= c["clear"] - 0.01, f"a pin is only {worst:.2f} mm from a frame"
    m = Mesher()
    for _name, q in placed:
        m.add_shape(Pos(half, half, 0) * q)
    m.write(str(out / "R1_frames_and_pins.3mf"))
    w = max(q.bounding_box().max.X for _n, q in placed) - min(q.bounding_box().min.X for _n, q in placed)
    d = max(q.bounding_box().max.Y for _n, q in placed) - min(q.bounding_box().min.Y for _n, q in placed)
    print(f"plate R1_frames_and_pins: {w:.0f} x {d:.0f}; 12 pins between the frames, nearest {worst:.1f} mm from a frame")
    return (f"- **R1_frames_and_pins** ({w:.0f} x {d:.0f} mm): both track frames and the 12 pins (4 of each tightness) "
            "in the space between them. 3 walls, 10 % infill, no supports, NO brim: each pin lies on a one-layer tab "
            "instead, peel it off. Parts are already placed: slice without auto-arrange. Replaces R1_track_frames and "
            "R3_idler_pins.")


def plates():
    """One 3MF per plate for the A1 mini, each part its own object: out/rigid/plates."""
    out = OUT / "plates"
    out.mkdir(parents=True, exist_ok=True)
    build = {name: S.flat(builder(), orient) for name, builder, _q, _h, orient, _s in PRINTS}
    lines = ["# Plates (A1 mini), generated by cad/rigid_build.py --plates", "", "PLA, 0.2 mm layers.", ""]
    for plate, (note, rows) in PLATES.items():
        placed, y = [], 0.0
        for row in rows:
            x, h = 0.0, 0.0
            for name in row:
                bb = build[name].bounding_box()
                placed.append(Pos(x - bb.min.X, y - bb.min.Y, 0) * build[name])
                x += bb.size.X + 4.0
                h = max(h, bb.size.Y)
            y += h + 4.0
        w = max(q.bounding_box().max.X for q in placed)
        d = max(q.bounding_box().max.Y for q in placed)
        assert w <= 176 and d <= 176, f"{plate} is {w:.0f} x {d:.0f}: too big"
        m = Mesher()
        for q in placed:
            m.add_shape(Pos(-w / 2, -d / 2, 0) * q)
        m.write(str(out / f"{plate}.3mf"))
        lines.append(f"- **{plate}** ({w:.0f} x {d:.0f} mm): {', '.join(n for row in rows for n in row)}. {note}.")
        print(f"plate {plate}: {w:.0f} x {d:.0f}")
    lines.append(combined_plate(out))
    (out / "PLATES.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parts = place()
    bad = checks(parts)
    (OUT / "stl").mkdir(parents=True, exist_ok=True)
    rows = []
    for name, builder, qty, how, orient, solid in PRINTS:
        on = S.flat(builder(), orient)
        bb = on.bounding_box()
        if max(bb.size.X, bb.size.Y) > 176 or bb.size.Z > 180:
            bad.append(f"{name} is {bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f}: too big for the bed")
        export_stl(on, str(OUT / "stl" / f"{name}.stl"))
        g = on.volume / 1000 * 1.24 if solid else printed_g(on)
        rows.append(f"| {name} | {qty} | {how} | {g:.0f} | {bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f} |")
    import overhangs                                                 # 5. every part as it lies on the bed
    for name, *_ in PRINTS:
        over, bridges = overhangs.check(OUT / "stl" / f"{name}.stl")
        for area, w, z, bb in over:
            bad.append(f"{name} overhangs: {area:.0f} mm2, {w:.1f} wide, at z {z:.1f}, x {bb[0]:.0f}..{bb[1]:.0f} "
                       f"y {bb[2]:.0f}..{bb[3]:.0f}")
        print(f"5. {name}: {'OVERHANG' if over else 'no overhang'}, {len(bridges)} small bridges")
    stab = stability(parts)
    (OUT / "PRINT_LIST.md").write_text("\n".join([
        "# Print list: rigid track base (generated by cad/rigid_build.py)", "",
        "PLA, 0.2 mm layers, no supports. Frames and bridge: 3 walls, 10 % infill. Pins solid, brim on.", "",
        "| part | qty | on the bed | g each | size mm |", "|---|---|---|---|---|", *rows, "",
        "Screws: 8 x M3x20 (4 motor caps, 4 hip ears). Inserts: 4 new in the frames, 4 in the core's hip holes.", "",
        f"Motors: the printed sprocket's shaft hole is {HOLE_END - HUB_X:.1f} mm deep, so with a {SHAFT['out']} mm shaft the "
        f"gearbox face sits {HUB_X - MOTOR_FACE:.1f} mm inboard of the sprocket's hub. Put the chain and the sprocket on, "
        "push the motor outwards until its shaft stops in the sprocket, then tighten the cap. Shafts from "
        f"{SHAFT['lo']} to {SHAFT['hi']} mm fit.", "",
        stab + ".", ""]), encoding="utf-8")
    print("\n".join(rows))
    print(stab)
    if "--no-pictures" not in sys.argv:
        pictures(parts)
        shaft_picture(parts)
        page(parts)
    for b in bad:
        print("PROBLEM:", b)
    if "--plates" in sys.argv and not bad:                           # plates only once every check has passed
        plates()
    print("RIGID BASE: PASS" if not bad else f"RIGID BASE: FAIL ({len(bad)})")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
