"""The sample robot (archive/concepts/sample_bot_views.png), designed for printing. Facing +Y; X right; Z up; ground z = 0.

Pieces (all light: 1.2-1.6 mm skins, 2 walls, 10 % infill):
- base: the tub between the tracks. Both motors in side-wall collars (25.2 mm, the size that fitted). The battery in
  a walled bay the balancer core's inside size (60 x 80 x 27, lead pocket at the front), nothing else inside it. The
  charger (R175193) in its own closed bay with a screwed lid, vents and a port hole.
- deck + neck: the base's lid, with the short neck the head sits on. The phone cable's plug and the OTG pair live in
  the neck; every wire from the base goes up through it.
- head body: a chamfered box, open at the back, printed front face down. The phone stands upright behind the eye,
  display and camera windows. It drops in through a slot in the roof (finger notches either side to lift it out),
  under a magnetic hatch. No breadboard: the ESP32, 43846 and 1681309 are wired directly and zip-tied to the head
  floor behind the phone. Arm mounts on both sides.
- hump: the rounded back, from the head's top down to the base's back edge; hollow, two halves printed flat side
  down. Hooks under the head's roof, held by the base's two back corner screws. The rear camera looks out of it.
- tracks: 22 mm wide links (were 16), sprocket high and towards the back, two idlers at the bottom.
- encoder brackets (optional): a bracket screwed to the deck hooks over the track at the sprocket; the AS5600
  (R175153) screws to its inside face (2 x M3x6 through the board's corner holes), facing a magnet in the sprocket.
- one colour: no accent prints.

    uv run python cad/sample_build.py   # checks, writes out/sample/: stl/, PRINT_LIST.md, pictures

Only its tracks, sprockets, idlers and head front (the optional face plate) are on the robot as built; the files
that were printed are kept in final/. The rest of this design is in archive/sample_robot/. out/ is scratch (not in git).
"""
import functools
import itertools
import math
import sys
from dataclasses import dataclass
from pathlib import Path

from build123d import (Align, Box, CenterOf, Circle, Cone, Cylinder, Face, Plane, Polygon, Pos, RectangleRounded, Rot,
                       Part, Vector, Wire,
                       chamfer, export_stl, extrude, mirror)

import concepts as C
import design as D

OUT = Path(__file__).resolve().parent.parent / "out" / "sample"


@dataclass
class Phone:                                     # Redmi 4X
    w: float = 70.05
    h: float = 139.24
    t: float = 8.65
    mass: float = 150.0
    side: float = 0.5                            # clearance each side in the channel
    play: float = 0.4                            # front-back
    set_back: float = 7.0                        # screen this far behind the head's front face (window tunnels)
    top_gap: float = 0.8                         # phone top under the roof, so it is easy to grab through the slot
    cam: tuple = (13.0, 131.2)                   # selfie camera x, height above the phone's bottom
    eye: tuple = (16.5, 91.0, 14.0)              # eye windows: x, height above the phone's bottom, radius
    display: tuple = (58.0, 18.0, 71.0)          # display window: width, bottom, top above the phone's bottom
    # rear camera, seen from behind.  MEASURE: position and view angles
    rcam: tuple = (-22.0, 129.0, 10.0, 24.0, 31.0)   # x, height above the bottom, flash offset, half angles h, v


@dataclass
class Cable:
    plug: tuple = (11.0, 8.0, 18.0)              # MEASURE  micro-USB overmold: width, thickness, length
    drop: float = 60.0                           # straight room under the phone for the plug and its cable (user)
    pair: tuple = (16.0, 8.0, 45.0)              # MEASURE  OTG USB-A socket + USB-A plug, joined


@dataclass
class Base:
    w: float = 138.0                             # between the tracks; motor tails end 6 mm short of the middle
    y: tuple = (-80.0, 80.0)
    z0: float = 14.0
    z1: float = 60.0
    wall: float = 0.45                           # cover: one line of a 0.4 nozzle (2 layers on flat parts)
    floor: float = 0.45                          # the floor's skin; its bars stand on it
    bay_floor: float = 3.6                       # the battery lies on the floor's bars, this far above the skin
    corner: float = 6.0                          # 45 deg chamfer on the four upright corners
    nose: float = 12.0                           # 45 deg bevel, front bottom
    tail: float = 6.0                            # 45 deg bevel, back bottom
    collar_len: float = 12.0
    collar_wall: float = 2.4                   # 6 lines round the 25.2 mm gearbox
    battery: tuple = (58.0, 68.0, 20.0)          # MEASURE  x, y, z
    bat_bay: tuple = (60.0, 80.0, 27.0)          # the balancer core's inside: battery + 1 mm a side + 10 mm lead pocket
    bat_y0: float = -13.0                        # bay's back, just in front of the motor collars
    charger: tuple = (17.0, 28.0, 4.0)           # MEASURE  R175193: width, length (port end at the back), thickness
    port: tuple = (11.0, 6.0)                    # MEASURE  USB-C hole in the back wall


@dataclass
class Neck:
    h: float = 22.0                              # sets the plug's 60 mm drop: phone bottom to above the battery
    x_bot: float = 52.0
    x_top: float = 40.0
    y: tuple = (-34.0, 31.0)                     # the front is the 45 deg chest slope (continues the head's chamfer)
    wall: float = 0.45


@dataclass
class Head:
    w: float = 140.0
    d: float = 72.0
    h: float = 156.0                             # phone top under the roof, its plug drops into the base
    cham: float = 6.0
    wall: float = 0.45
    hump_back: float = -96.0                     # the rounded back: furthest point behind the robot's centre
    hump_mid: float = 0.42                       # and its height, as a fraction from the deck to the head top
    shoulder: tuple = (0.0, 34.0)                # arm mount (y, height above the head's bottom)
    arm_hole: float = 10.0
    arm_square: float = 30.0
    ties: tuple = ((-20.0, -14.0), (-20.0, 6.0), (30.0, -14.0), (30.0, 6.0))   # zip-tie slot pairs (x, y) in the floor


@dataclass
class Enc:
    """AS5600 board facing a magnet pair in the sprocket's outer end. Board: 4 corner holes, right-angle headers on
    the back (photos 2026-11-28)."""
    magnet: tuple = (3.5, 2.0)                   # MEASURE  disc d, t; two side by side, opposite poles up
    magnet_fit: float = 0.2                      # per side: loose, glue them in
    boss_out: float = 3.0                        # magnet face this far past the track's outer edge
    gap: float = 1.0                             # magnet to chip
    chip: float = 1.5                            # AS5600 (SOIC-8) height
    board: tuple = (23.0, 23.0, 1.6)             # MEASURE
    hole: tuple = (8.5, 3.0)                     # MEASURE  corner holes: offset from the centre, diameter
    header_room: float = 6.0                     # right-angle header + plugs behind the board
    plate: float = 1.5
    y: tuple = (-64.0, -17.0)                    # bracket width along the robot
    screws: tuple = (-58.0, -46.0)               # 2 x M3x6 down through the foot and the deck into the base


PH, CB, BA, NK, HD, EN = Phone(), Cable(), Base(), Neck(), Head(), Enc()
DRIVE_Y, REAR_Y, FRONT_Y, DRIVE_Z_WANT = -30.0, -70.0, 70.0, 42.0
# links print standing on their side: every feature is one outline grown straight up across the track's width, so
# the joint's bar and hook are upright circles (no bridge, no overhang anywhere). The hook clicks over the next
# link's bar from above; a thin web joins each bar to its own plate, through the hook's mouth.
SNAP = dict(bar_r=1.5, sock=1.75, wall=0.85, mouth=2.5, pin_h=3.3, web=0.9, web_off=0.55, tail=1.0, gap=0.9,
            thin=0.6, swing=3.0, cap=0.6, end_gap=0.2)   # hook's closed ends; bar's end play   # plate is `thin` under the next link's hook, `swing` mm back from the joint
SNAP_PIN_H = SNAP["pin_h"]
SNAP_TOP = SNAP_PIN_H + SNAP["sock"] + SNAP["wall"]        # top of the hook (the link's inner side)
RT = D.Rover(body=D.Body(w=BA.w), track=D.Track(width=22.0, gap=1.0, plate_t=1.2,
                                                knuckle_d=2 * (SNAP_TOP - SNAP_PIN_H) + 1.4))   # wheel rim clears hooks
D.pin_h = lambda R: SNAP_PIN_H
S, M = RT.screws, RT.motor
SO, SI = BA.w / 2, BA.w / 2 - BA.wall
FLOOR = BA.z0 + BA.floor


# ---------------------------------------------------------------- tracks
def _solve(links):
    rp, zi = D.r_pitch(RT), D.r_pitch(RT) + D.pin_h(RT)
    want = links * RT.track.pitch - RT.track.slack
    rear, front = (REAR_Y, zi), (FRONT_Y, zi)

    def length(zd):
        d = (DRIVE_Y, zd)
        return math.dist(rear, front) + math.dist(front, d) + math.dist(d, rear) + 2 * math.pi * rp

    lo, hi = zi + 1, 400.0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if length(mid) < want else (lo, mid)
    return [rear, front, (DRIVE_Y, lo)]


RT.track.links = min(range(30, 50), key=lambda n: abs(_solve(n)[2][1] - DRIVE_Z_WANT))
REAR, FRONT, DRIVE = _solve(RT.track.links)
D.centres = lambda _R: [REAR, FRONT, DRIVE]
TX, WO = D.track_x(RT), D.wheel_out(RT)            # track centre plane, wheel outer face
TRACK_OUT = TX + RT.track.width / 2
X_MAG = TRACK_OUT + EN.boss_out
IDLER_BOSS = 6.0                                   # idler spacer: a separate ring on the wall, holds the insert
TRIM = 3.5                                         # wheels start at the teeth's outer face, so the teeth sit on the bed
PAD = 2.2                                          # extra wall inside round the motor collar and the idlers
RIB_W, RIB_D = 1.6, 3.0                            # load-carrying ribs: width, depth off the cover
PHONE_T = 1.5                                      # phone rails, back stops, ledges

DECK_Z = BA.z1
DECK_T = 0.6
HZ0 = DECK_Z + DECK_T + NK.h                        # head bottom
HTOP = HZ0 + HD.h
HY0, HY1 = -HD.d / 2, HD.d / 2
SPLIT_Y = HY0 + HD.cham                             # head body / head back
PB = HTOP - HD.wall - PH.top_gap - PH.h             # phone bottom
PYF = HY1 - PH.set_back                             # phone front
PYB = PYF - PH.t
STOP_Y = PYB - PH.play                              # back stops' front face
RAIL_X = PH.w / 2 + PH.side
PLUG_Y = (PYF + PYB) / 2
SLOPE_C = HY1 - HD.cham + HZ0                     # chest: y + z <= SLOPE_C, from the head's front bottom edge
                                                  # down and forward at 45 deg to the deck
NECK_PILLARS = [(sx * 36.0, y) for sx in (-1, 1) for y in (NK.y[1] - NK.wall - 3.5, HY0 + HD.cham + 5.0)]
HATCH_MAG = [(sx * 52.0, (STOP_Y + PYF) / 2 - 4.0) for sx in (-1, 1)]   # clear of the head front's top lap


def box(*a):
    return D.box(*a)


def prism_yz(pts, x0, x1):
    """Polygon in (y, z), extruded along X from x0 to x1 (either winding)."""
    p = Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * extrude(Polygon(*pts, align=None), x1 - x0)
    return Pos(x0 - p.bounding_box().min.X, 0, 0) * p


def prism_xz(pts, y0, y1):
    """Polygon in (x, z), extruded along Y from y0 to y1 (either winding)."""
    p = Plane.XZ * extrude(Polygon(*pts, align=None), y1 - y0)
    return Pos(0, y0 - p.bounding_box().min.Y, 0) * p


def behind(c):
    """Everything with y + z <= c: behind a 45 deg slope that runs down and forward."""
    return prism_yz([(-800, -400), (c + 400, -400), (c - 400, 400), (-800, 400)], -200, 200)


def _kite(c, u, r):
    """Pointed roof for a round hole: centre c, 'up' unit vector u (2D), radius r."""
    k, q = r / math.sqrt(2), r * math.sqrt(2)
    p = (-u[1], u[0])
    return [(c[0] + u[0] * k + p[0] * k, c[1] + u[1] * k + p[1] * k), (c[0] + u[0] * q, c[1] + u[1] * q),
            (c[0] + u[0] * k - p[0] * k, c[1] + u[1] * k - p[1] * k), (c[0] - u[0] * k, c[1] - u[1] * k)]


def tear_z(r, z0, z1, x, y, up):
    """Hole along Z that will lie sideways on the bed: round, with a 45 deg point towards `up` (x, y)."""
    return D.rod_z(r, z0, z1, x, y) + Pos(0, 0, z0) * extrude(Polygon(*_kite((x, y), up, r), align=None), z1 - z0)


def tear_y(r, y0, y1, x, z, up):
    """Hole along Y, pointed towards `up` (x, z)."""
    return D.rod_y(r, y0, y1, x, z) + prism_xz(_kite((x, z), up, r), y0, y1)


def tear_x(r, x0, x1, y, z, up):
    """Hole along X, pointed towards `up` (y, z)."""
    return D.rod_x(r, x0, x1, y, z) + prism_yz(_kite((y, z), up, r), x0, x1)


def hs_front(c):
    """Everything with y - z >= c."""
    return prism_yz([(c - 400, -400), (1000, -400), (1000, 1000 - c)], -300, 300)


def hs_back(c):
    """Everything with -y - z >= c."""
    return prism_yz([(-2000, -400), (400 - c, -400), (-1000 - c, 1000), (-2000, 1000)], -300, 300)


def on_front(shape2d, y0, y1):
    """A sketch in (x, z) extruded along Y from y0 to y1."""
    return Pos(0, y1, 0) * Rot(90, 0, 0) * extrude(shape2d, y1 - y0)


# ---------------------------------------------------------------- base
def base_solid(i: float, top_extra: float = 0.0):
    """The base's outside, inset by i: chamfered upright corners, a nose bevel at the front bottom and a smaller one
    at the back bottom. Open at the top when top_extra > 0."""
    B = BA
    y0, y1 = B.y
    c = B.corner - (2 - math.sqrt(2)) * i
    w2, a, b = B.w / 2 - i, y0 + i, y1 - i
    plan = Polygon((-w2 + c, a), (w2 - c, a), (w2, a + c), (w2, b - c), (w2 - c, b), (-w2 + c, b), (-w2, b - c),
                   (-w2, a + c), align=None)
    s = Pos(0, 0, B.z0 + i) * extrude(plan, B.z1 + top_extra - B.z0 - i)
    k = i * math.sqrt(2)
    s -= hs_front(y1 - B.nose - B.z0 - k)
    s -= hs_back(-y0 - B.tail - B.z0 - k)
    return s


def _front_region(e=0.0):
    """The front tray's share of the base, grown by e: the upright corner chamfers and the front face, and the nose
    bevel along the bottom."""
    B, t = BA, BA.wall
    return box(-300, 300, B.y[1] - B.corner - e, 300, -50, 300) + hs_front(
        B.y[1] - B.nose - B.z0 - 2 * t - e * math.sqrt(2))


def _back_region(e=0.0):
    B, t = BA, BA.wall
    return box(-300, 300, -300, B.y[0] + B.corner + e, -50, 300) + hs_back(
        -B.y[0] - B.tail - B.z0 - 2 * t - e * math.sqrt(2))


def deck_screws():
    x, y = SI - 3.6, 64.0
    return [(sx * x, sy * y) for sx in (-1, 1) for sy in (-1, 1)]


def bat_bay():
    """Inside of the battery bay (x0, x1, y0, y1, z0, z1): against the right wall, clear of the plug drop."""
    bx, by, bz = BA.bat_bay
    z0 = FLOOR + BA.bay_floor
    return (SI - bx, SI, BA.bat_y0, BA.bat_y0 + by, z0, z0 + bz)


def battery_box():
    x0, x1, y0, y1, z0, _ = bat_bay()
    bx, by, bz = BA.battery
    return (x0 + 1, x0 + 1 + bx, y0 + 1, y0 + 1 + by, z0, z0 + bz)


def charger_box():
    w, ln, t = BA.charger
    y0 = BAY[2] + 0.8 + 0.5
    return (-w / 2, w / 2, y0, y0 + ln, FLOOR + 7.0, FLOOR + 7.0 + t)


# the base's floor and its front and back walls are flat plates with a grid of solid bars; nothing is sloped
BAR_W, BAR_H = 2.4, BA.bay_floor                   # every bar: 6 lines wide, 18 layers tall
BAR_X = (-42.0, -18.0, 7.35, 37.3)                 # the floor's 4 bars that run front to back (the third is the
#                                                    foot of the battery bay's left wall)
WALL_BARS = (-44.8, -22.4, 22.4, 44.8)             # upright bars on the end walls
END_Y, END_T = 74.0, 1.2                           # the side panels end at +-END_Y; the end walls stand just outside
BAR_XE = SI - 0.15                                 # bars stop just short of the side panels' skins
BAY_T = 1.2                                        # battery bay walls
NUT_X1 = SI - RIB_D - 0.2                          # idler nut plates on the floor: just inside the side panels' ribs
NUT_X0 = NUT_X1 - 2.45
NUT_AF, NUT_T = 5.5, 2.4                           # M3 nut: across flats, thickness
BAY = (-12.5, 12.5, -END_Y + 0.2, -43.0, FLOOR + BAR_H, FLOOR + 16.0)     # charger box (outside): stands on the bars


def bracket_screws(sx=1):
    return [(sx * (SI - 3.6), y) for y in EN.screws]


def wall_rib(x0, x1, a, b, w=None):
    """A rib in a side wall's plane from a = (y, z) to b, x0..x1 deep, rounded ends."""
    w = w or RIB_W
    ln = math.dist(a, b)
    ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    return (Pos((x0 + x1) / 2, *mid) * Rot(ang, 0, 0) * Box(abs(x1 - x0), ln, w)
            + D.rod_x(w / 2, x0, x1, *a) + D.rod_x(w / 2, x0, x1, *b))


def biggest(part):
    """The largest solid: drops slivers left when another panel takes their space."""
    sols = part.solids()
    return part if len(sols) <= 1 else Part() + max(sols, key=lambda q: q.volume)


VENT = dict(w=3.0, l=10.0, pitch=6.0, row=14.0, edge=3.0, keep=2.5)   # vent slots in the flat skins


def vented(part, orient):
    """Cut rows of vent slots through a panel's flat skin, as it lies on the bed (orient), only where the skin is
    plain: skin all round the slot (VENT edge mm: clear of edges, holes, windows) and nothing standing on it within
    VENT keep mm (ribs, posts, laps, bosses). The slots go straight down through the skin: no overhang."""
    v = VENT
    P = orient * part if orient is not None else part
    bb = P.bounding_box()
    z0 = bb.min.Z
    long_x = bb.size.X >= bb.size.Y                  # slots run across the panel, in rows along it
    sx, sy = (v["w"], v["l"]) if long_x else (v["l"], v["w"])
    px, py = (v["pitch"], v["row"]) if long_x else (v["row"], v["pitch"])
    cuts = None
    nx, ny = int(bb.size.X // px), int(bb.size.Y // py)
    ox = bb.min.X + (bb.size.X - (nx - 1) * px) / 2
    oy = bb.min.Y + (bb.size.Y - (ny - 1) * py) / 2
    e, k = v["edge"], v["keep"]

    def fits(cx, cy):
        skin = box(cx - sx / 2 - e, cx + sx / 2 + e, cy - sy / 2 - e, cy + sy / 2 + e, z0 + 0.1, z0 + 0.3)
        hit = P & skin
        if hit is None or hit.volume < skin.volume * 0.999:
            return False
        near = box(cx - sx / 2 - k, cx + sx / 2 + k, cy - sy / 2 - k, cy + sy / 2 + k, z0 + 0.75, bb.max.Z + 1)
        hit = P & near
        return hit is None or hit.volume <= 1e-6

    for i in range(nx):
        for j in range(ny):
            for n in (0.0, -3.0, 3.0):                   # slide a slot up to 3 mm along its length to find room
                cx, cy = ox + i * px + (0 if long_x else n), oy + j * py + (n if long_x else 0)
                if fits(cx, cy):
                    c = box(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, z0 - 1, z0 + 0.7)
                    cuts = c if cuts is None else cuts + c
                    break
    if cuts is None:
        return part
    return part - (orient.inverse() * cuts if orient is not None else cuts)


@functools.lru_cache(maxsize=None)
def base_panels() -> dict:
    """The base as flat panels, each printed lying on the bed:
    - two side panels (printed 2026-11-29, do not change): motor holder, ribs to the idlers, screw blocks;
    - floor: a flat skin with a grid of bars, the battery bay's walls (make_base_floor);
    - front and back walls: flat plates with bars (make_base_wall);
    - two bars across under the deck, under the neck's posts."""
    B = BA
    t = B.wall
    shell = base_solid(0.0) - (base_solid(t, top_extra=1.0) & box(-300, 300, -300, 300, FLOOR, 300))
    inside = base_solid(t - 0.1, top_extra=1.0)
    RF, RB = _front_region(), _back_region()
    sides = (shell & box(-300, 300, -300, 300, FLOOR + 0.01, 300)) - RF - RB
    dy, dz = DRIVE
    cr = D.collar_bore(RT) / 2 + B.collar_wall
    lug_bot = dz - cr - 7.5
    out = {}
    for sx, name in ((1, "R"), (-1, "L")):
        side = sides & box(0, sx * 300, -300, 300, -50, 300)
        cx0, cx1 = sx * (SO - B.collar_len), sx * SO
        feat = D.rod_x(cr, cx0, cx1, dy, dz) + box(cx0, cx1, dy - 8, dy + 8, lug_bot, dz)      # collar + clamp block
        for ry in (dy - 8, dy + 8 - RIB_W):                          # two ribs carry it down to the floor
            feat += box(cx0, cx1, ry, ry + RIB_W, FLOOR + 0.05, lug_bot + 0.1)
        for ry in (dy - 8, dy + 8 - RIB_W):                          # two ribs up to the deck
            feat += box(cx0, cx1, ry, ry + RIB_W, dz + cr - 1.0, B.z1)
        feat += box(cx0, cx1, dy - 8, dy + 8, B.z1 - 4.5, B.z1)       # pad on top: the beam butts on it
        xa, xb = sx * (SI + 0.1), sx * (SI - PAD)
        ribs = D.rod_x(7.0, xa, xb, *REAR) + D.rod_x(7.0, xa, xb, *FRONT)
        for idl in (REAR, FRONT):
            ribs += wall_rib(xa, sx * (SI - RIB_D), DRIVE, idl)
        ribs += wall_rib(xa, sx * (SI - RIB_D), REAR, FRONT)
        if sx > 0:                                                    # the battery bay runs along the right wall
            x0, x1, y0, y1, _, _ = bat_bay()
            ribs -= box(x0 - 1.0, 300, y0 - 1.0, y1 + 1.0, -50, 300)
        feat += ribs
        # the front neck posts: a cross-beam under each (the deck's front rib sits on it), and a chord along the
        # wall's top from it back to the motor holder's top pad, so the head's front load reaches the motors too
        yf = NECK_PILLARS[0][1]
        feat += box(sx * (SI - 6.0), sx * (SI + 0.1), yf - 4.0, yf + 4.0, B.z1 - 4.5, B.z1)   # pad for the front bar
        feat += box(sx * (SI - RIB_D), sx * (SI + 0.1), dy - 8, 68.0, B.z1 - 4.5, B.z1)   # to the front screw block
        for x, y in [q for q in deck_screws() if q[0] * sx > 0] + bracket_screws(sx):   # screw blocks at the top
            feat += box(sx * (SI - 7.0), sx * (SI + 0.1), y - 4, y + 4, B.z1 - 9.0, B.z1)
        side += feat & inside & box(-300, 300, -300, 300, FLOOR + 0.05, B.z1) - RF - RB
        up = (-sx, 0)                                                 # 'up' when the panel lies outer face down
        side -= D.rod_x(D.collar_bore(RT) / 2, cx0 - 1, cx1 + 1, dy, dz) if sx > 0 else \
            D.rod_x(D.collar_bore(RT) / 2, cx1 - 1, cx0 + 1, dy, dz)
        side -= box(min(cx0, cx1) - 1, max(cx0, cx1) + 1, dy - 1, dy + 1, lug_bot - 1, dz)    # clamp slit
        w, h = BEAM["w"] + 0.3, BEAM["h"]                             # notches the bars' ends drop into
        for yb, xin, xe in ((NECK_PILLARS[1][1], SO - B.collar_len, beam_x(False)),
                            (NECK_PILLARS[0][1], SI - 6.0, beam_x(True))):
            side -= box(sx * (xin - 1), sx * (xe + 0.2), yb - w / 2, yb + w / 2, B.z1 - h, B.z1 + 1)
        lx, lz = sx * (SO - B.collar_len / 2), lug_bot + 4
        side -= tear_y(S.insert_d / 2, dy - 9, dy - 8 + S.insert_depth, lx, lz, up)
        side -= tear_y(S.clear_d / 2, dy - 2.3, dy + 9, lx, lz, up)
        for y, z in (REAR, FRONT):                                    # idler screws pass through into the base
            side -= D.rod_x(S.clear_d / 2, sx * (SI - PAD - 1), sx * (SO + 1), y, z)
        for x, y in [q for q in deck_screws() if q[0] * sx > 0] + bracket_screws(sx):
            side -= tear_z(S.insert_d / 2, B.z1 - S.insert_depth, B.z1 + 1, x, y, up)
        out[f"base side {name}"] = vented(side, X_DOWN if sx > 0 else Rot(0, -90, 0))

    screws = None                                                     # idler screws: holes and nut seats
    for sx in (-1, 1):
        for y, z in (REAR, FRONT):
            c = D.rod_x(S.clear_d / 2, sx * (SI - PAD - 4.0), sx * (SO + 1), y, z)      # M3x20 through the wall
            c += D.rod_x(3.5, sx * (SI - PAD - 3.5), sx * (SI - PAD), y, z)              # its lock nut inside
            screws = c if screws is None else screws + c
    for k in ("base side R", "base side L"):
        out[k] = out[k] - screws
    out.update({"base floor": make_base_floor(), "base front": make_base_wall(True),
                "base back": make_base_wall(False), "base beam": make_beam(), "base beam front": make_front_beam()})
    return out


# ---------------------------------------------------------------- base floor and end walls: flat plates + bars
def floor_cross_bars():
    """The floor's side-to-side bars: (y centre, half length). A curb at each end (the end walls glue to them) and
    five between: one behind the motors, one under them, and three the battery lies on (back end, middle, front)."""
    _, _, y0, _, _, _ = bat_bay()
    first = y0 + BAR_W / 2                                            # under the battery's back end
    last = y0 + 1.0 + BA.battery[1] - 1.4 - BAR_W / 2                 # just inside its front end
    clamp = SO - BA.collar_len - 0.6                                  # under the motor clamps: stops short of them
    bars = [(-(END_Y - BAR_W / 2), 59.2), (-51.0, BAR_XE), (DRIVE[0], clamp)]
    bars += [(first + k * (last - first) / 2, BAR_XE) for k in range(3)]
    bars.append((END_Y - BAR_W / 2, 59.2))
    return bars


def _bay_walls():
    """Battery bay walls as (x0, x1, y0, y1): left, back (stops short: the motor clamp screw's driver passes), front
    (stops short of the front idler's nut plate, where that nut is loaded)."""
    x0, _, y0, y1, _, _ = bat_bay()
    t = BAY_T
    return [(x0 - t, x0, y0 - t, y1 + t), (x0 - t, SO - BA.collar_len - 1.0, y0 - t, y0), (x0 - t, 59.2, y1, y1 + t)]


def idler_nut(sx, y, z):
    """The M3 nut on an idler screw, against the side panel's node (two flats upright), for the checks."""
    a, c = NUT_AF / 2, NUT_AF / math.sqrt(3)
    pts = [(y - a, z - c / 2), (y, z - c), (y + a, z - c / 2), (y + a, z + c / 2), (y, z + c), (y - a, z + c / 2)]
    x1 = SI - PAD
    nut = prism_yz(pts, x1 - NUT_T, x1)
    return nut if sx > 0 else mirror(nut, Plane.YZ)


def nut_pocket(sx, y, z):
    """Window through a nut plate that holds an idler screw's nut: upright sides 0.2 mm clear of the nut's flats (it
    cannot turn or shift), a flat bottom, and a 45 deg pointed top so it prints without support."""
    h = NUT_AF / 2 + 0.2
    pts = [(y - h, z - 3.3), (y + h, z - 3.3), (y + h, z + 1.8), (y, z + 1.8 + h), (y - h, z + 1.8)]
    cut = prism_yz(pts, NUT_X0 - 0.01, SI - PAD)
    return cut if sx > 0 else mirror(cut, Plane.YZ)


# Idler pin and clip: the balancer's pivot stud and collar clip (balancer/cad/temp_pins.py, sizes tuned on printed
# parts). The clips are already printed, so the shank, the groove and the end land stay exactly as they were there.
PIN = dict(press_d=4.15, press_len=5.3, lead=0.5, guide_d=2.9, guide_len=3.0, shank_d=2.7, groove_d=2.0, groove_w=1.4,
           land=1.5, play=2.3)
CLIP = dict(t=1.2, od=6.5, bore=2.05, mouth=1.6, neck=1.6, lead_w=3.2, collar=2.0, collar_bore=3.3, collar_mouth=3.0)
PIN_X = SO + IDLER_BOSS                            # the spacer's outer face: the pin's fat end is flush with it
PIN_XS = WO - TRIM + PIN["play"]                   # where the groove starts: idler's outer face + collar + 0.3 play


def make_idler_pin(sx=1, y=None, z=None, press_d=None):
    """Idler pin (right rear by default): a printed shaft in place of the idler's M3x20. Its fat end is pressed hard
    into the empty insert pocket of the idler's spacer, until it is flush with the spacer's face; a thinner end goes
    on into the screw hole through the wall. The idler turns freely on the 2.7 mm shank (its hole is 3.6 mm) and a
    collar clip in the groove keeps it on. Prints lying on its flat, so the layers run along the pin."""
    if y is None:
        y, z = REAR
    q, xf = PIN, PIN_X
    r = (press_d or q["press_d"]) / 2
    x0, xg = xf - q["press_len"], PIN_XS + q["groove_w"]
    pin = D.rod_x(q["guide_d"] / 2, x0 - q["guide_len"], x0 + 0.01, y, z)
    pin += Pos(x0, y, z) * Rot(0, 90, 0) * Cone(r - 0.3, r, q["lead"], align=(Align.CENTER, Align.CENTER, Align.MIN))
    pin += D.rod_x(r, x0 + q["lead"] - 0.01, xf, y, z)
    pin += D.rod_x(q["shank_d"] / 2, xf - 0.01, PIN_XS, y, z)
    pin += D.rod_x(q["groove_d"] / 2, PIN_XS - 0.01, xg + 0.01, y, z)
    pin += D.rod_x(q["shank_d"] / 2, xg, xg + q["land"], y, z)
    pin -= box(x0 - q["guide_len"] - 1, xg + q["land"] + 1, y - 5, y + 5, z - 5, z - (q["shank_d"] / 2 - 0.1))
    return pin if sx > 0 else mirror(pin, Plane.YZ)


def make_idler_clip(sx=1, y=None, z=None):
    """The balancer's collar clip, on an idler pin: its 1.2 mm snap layer in the pin's groove, its 2 mm collar
    reaching back to 0.3 mm from the idler. ALREADY PRINTED (left over from the balancer): only for the checks and
    the pictures, never change it."""
    if y is None:
        y, z = REAR
    c = CLIP
    m, neck_end, out = c["mouth"] / 2, -c["bore"] / 2 - c["neck"], -c["od"] / 2 - 1
    mouth = Polygon((-m, 0), (m, 0), (m, neck_end), (c["lead_w"] / 2, out), (-c["lead_w"] / 2, out), (-m, neck_end),
                    align=None)
    k = c["collar_mouth"] / 2
    slot = Polygon((-k, 0), (k, 0), (k, -c["od"]), (-k, -c["od"]), align=None)
    clip = extrude(Circle(c["od"] / 2) - Circle(c["bore"] / 2) - mouth, c["t"])
    clip += Pos(0, 0, -c["collar"]) * extrude(Circle(c["od"] / 2) - Circle(c["collar_bore"] / 2) - slot - mouth,
                                              c["collar"])
    clip = Pos(PIN_XS, y, z) * Rot(0, 90, 0) * clip
    return clip if sx > 0 else mirror(clip, Plane.YZ)


REST = dict(t=8.0, wall=2.4, gap=0.2, foot=9.0, col=3.2, floor=2.4, win=6.8)


def make_motor_rest(sx=1):
    """Motor rest: a half-circle cradle under the motor's can, 0.2 mm clear of it and open at the top, on a base that
    stands on the floor where the bar under the motors crosses a front-to-back bar; it is glued to both bars. So the
    motor does not hang from the side wall alone. The base has a middle column, a floor and two side walls, with a
    window each side of the column. Prints lying on its face: the cradle and the windows are just its outline."""
    dy, dz = DRIVE
    r = M.d / 2 + REST["gap"]
    ro, zs, t = r + REST["wall"], FLOOR + BAR_H, REST["t"]
    xc = BAR_X[-1] if sx > 0 else BAR_X[0]
    x0, x1 = xc - t / 2, xc + t / 2
    n, k, wf = 36, ro / math.sqrt(2), REST["foot"]
    half = [(dy + ro * math.cos(a), dz + ro * math.sin(a)) for a in (math.pi + math.pi * q / n for q in range(n + 1))]
    base = [(dy - wf, zs), (dy + wf, zs), (dy + wf, zs + 2.0), (dy + k, dz - k), (dy, dz - 4.0), (dy - k, dz - k),
            (dy - wf, zs + 2.0)]
    rest = prism_yz(half, x0, x1) + prism_yz(base, x0, x1) - D.rod_x(r, x0 - 1, x1 + 1, dy, dz)
    under = lambda u: dz - math.sqrt(ro * ro - u * u)                      # underside of the cradle's wall
    c, w, m = REST["col"], REST["win"], (REST["col"] + REST["win"]) / 2
    for sy in (-1, 1):
        rest -= prism_yz([(dy + sy * c, zs + REST["floor"]), (dy + sy * w, zs + REST["floor"]), (dy + sy * w, under(w)),
                          (dy + sy * m, under(m)), (dy + sy * c, under(c))], x0 - 1, x1 + 1)
    return rest


@functools.lru_cache(maxsize=None)
def make_base_floor():
    """Base floor: an open grid of solid bars, see-through between them. 5 bars from side to side (3 of them carry
    the battery), 4 from front to back, a curb along each side panel and each end wall (glue faces), and the battery
    bay's three walls (the right side panel is the fourth). The only skin is a narrow rim round the edge, which the
    side panels and the end walls stand on, and a patch under each motor clamp, where the clamp's ribs come down.
    Prints rim down; nothing hangs."""
    x0, x1, y0, y1, z0, z1 = bat_bay()
    zs, zt = BA.z0, FLOOR + BAR_H                                     # the bars stand on the bed
    ye = END_Y + END_T
    xin, yin = BAR_XE - BAR_W, END_Y - BAR_W                          # the rim is as wide as the curbs
    part = box(-BA.w / 2, BA.w / 2, -ye, ye, BA.z0, FLOOR) - box(-xin, xin, -yin, yin, BA.z0 - 1, FLOOR + 1)
    for sx in (-1, 1):                                                # patches under the motor clamps
        part += box(sx * (SO - BA.collar_len - 1.0), sx * BA.w / 2, DRIVE[0] - 8.4, DRIVE[0] + 8.4, BA.z0, FLOOR)
    for y, xh in floor_cross_bars():
        part += box(-xh, xh, y - BAR_W / 2, y + BAR_W / 2, zs, zt)
    for x in BAR_X:
        part += box(x - BAR_W / 2, x + BAR_W / 2, -END_Y, END_Y, zs, zt)
    c0, c1 = DRIVE[0] - 8.4, DRIVE[0] + 8.4                           # the motor clamps come down to the floor here
    for sx in (-1, 1):                                                # curbs along the side panels
        for ya, yb in ((-62.5, c0), (c1, 62.5)):
            part += box(sx * (BAR_XE - BAR_W), sx * BAR_XE, ya, yb, zs, zt)
    for wx0, wx1, wy0, wy1 in _bay_walls():
        part += box(wx0, wx1, wy0, wy1, zs, z1)
    # every idler is locked to the floor. Beside each idler's node stands an upright plate with a pocket for the
    # idler screw's M3 nut: the nut cannot turn or shift in it, so the chain's pull goes from the screw into the floor
    # as well as into the side panel's ribs. A buttress stands behind each plate, tied to the side curb. The nut is
    # dropped in beside the plate and slid into the pocket.
    zc = FRONT[1] + 6.5
    for sx in (-1, 1):
        for y, z in (REAR, FRONT):
            sy = 1 if y > 0 else -1
            part += box(sx * NUT_X0, sx * NUT_X1, sy * 62.5, sy * (END_Y - 0.2), zs, zc)       # nut plate
            part += box(sx * 59.2, sx * NUT_X1, sy * 60.0, sy * 64.9, zs, zc)                  # buttress
            part += box(sx * NUT_X1, sx * BAR_XE, sy * 60.0, sy * 62.5, zs, zt)                # tie to the side curb
    # right front: the battery bay leaves the side panel no ribs and only part of its node here, so the floor fills in
    # (a block and a column behind the idler's spacer), and the bay's front wall turns back into the buttress
    part += box(NUT_X1, BAR_XE, 62.5, 66.2, zs, zc)
    part += box(SI - PAD, BAR_XE, 62.5, 67.8, zs, zc)
    part += box(58.0, 59.2, 60.0, y1 + BAY_T, zs, zc)
    for sx in (-1, 1):
        for y, z in (REAR, FRONT):
            part -= nut_pocket(sx, y, z)
    return part


@functools.lru_cache(maxsize=None)
def make_base_wall(front=True):
    """Front or back wall of the base: a flat upright plate just outside the side panels' ends, standing on the floor
    in front of the floor's curb. Bars on its inside: one along the top, four uprights, and
    a tab at each end that lies against the side panel (glue faces). Upright air slots between the bars; the back
    wall has the window for the charger's port. Prints outer face down."""
    xe = BAR_XE
    ya, yb, yi = END_Y, END_Y + END_T, END_Y - BAR_W
    part = box(-BA.w / 2, BA.w / 2, ya, yb, FLOOR, BA.z1)
    part += box(-xe, xe, yi, ya + 0.05, BA.z1 - BAR_H, BA.z1)                     # along the top
    for x in WALL_BARS:                                                           # uprights, from above the curb
        part += box(x - BAR_W / 2, x + BAR_W / 2, yi, ya + 0.05, FLOOR + BAR_H + 0.3, BA.z1 - BAR_H + 0.05)
    for sx in (-1, 1):                                                            # end tabs, above the idlers' nodes
        part += box(sx * (xe - BAR_W), sx * xe, yi, ya + 0.05, 28.0, BA.z1 - BAR_H + 0.05)
    slots = [m + d for m in (-56.0, -33.6, 33.6, 56.0) for d in (-6.0, 0.0, 6.0)]
    slots += [-18.0, -12.0, -6.0, 0.0, 6.0, 12.0, 18.0] if front else [-18.0, -12.0, 12.0, 18.0]
    cuts = None
    for x in slots:
        c = box(x - 1.2, x + 1.2, ya - 1, yb + 1, 26.0, 50.0)
        cuts = c if cuts is None else cuts + c
    if not front:
        cuts += box(-8.0, 8.0, ya - 1, yb + 1, 19.0, 31.0)                        # the charger's USB-C port
    part -= cuts
    return part if front else mirror(part, Plane.XZ)


def make_charger_box():
    """Charger (R175193) box: a small closed, vented box of its own. It stands on the floor's bars against the back
    wall, port end at the wall's window, and is glued down. Printed once the board is measured, so the base does
    not wait for it. The lid (make_bay_lid) screws on with 2 x M3x6."""
    bx0, bx1, by0, by1, bz0, bz1 = BAY
    cx0, cx1, cy0, cy1, cz0, cz1 = charger_box()
    t = 0.8
    part = box(bx0, bx1, by0, by1, bz0, bz1) - box(bx0 + t, bx1 - t, by0 + t, by1 - t, bz0 + t, bz1 + 1)
    for sx in (-1, 1):
        part += box(sx * (bx1 - t + 0.05), sx * (cx1 - 2.0), cy0 + 4, by1 - t + 0.05, bz0 + t - 0.05, cz0)   # ledges
        part += D.rod_z(3.6, bz0, bz1, sx * bx1, -60.0)                           # lid screw bosses
    for sx in (-1, 1):
        part -= D.rod_z(S.insert_d / 2, bz1 - S.insert_depth, bz1 + 1, sx * bx1, -60.0)
    pw, ph = BA.port
    part -= box(-pw / 2, pw / 2, by0 - 1, by0 + t + 0.05, cz1 - 1.2 - ph / 2, bz1 + 1)   # port notch, open at the top
    for k in range(5):                                                            # vents under the board
        part -= box(-6, 6, cy0 + 4 + k * 5, cy0 + 6 + k * 5, bz0 - 1, bz0 + t + 0.5)
    return part


BEAM = dict(w=3.0, h=3.0, seat=3.5)   # bars under the neck posts: width, height, how far each end sits in its notch


def beam_x(front):
    """The x where a bar's ends stop, in their notches."""
    return (SI - 6.0 + BEAM["seat"]) if front else (SO - BA.collar_len + BEAM["seat"])


def make_beam():
    """Back bar under the neck's back posts: across the two motor holders' top pads, its ends in notches."""
    yb, w, h = NECK_PILLARS[1][1], BEAM["w"], BEAM["h"]
    xe = beam_x(False)
    return box(-xe, xe, yb - w / 2, yb + w / 2, BA.z1 - h, BA.z1)


def make_front_beam():
    """Front bar under the neck's front posts, its ends in notches in pads on the side walls. It jogs forward round
    the plug's drop in the middle. Prints flat."""
    yf, w, h = NECK_PILLARS[0][1], BEAM["w"], BEAM["h"]
    xe = beam_x(True)
    pw, pt = CB.plug[0], CB.plug[1]
    xj, yj0 = pw / 2 + 3.0, PLUG_Y + pt / 2 + 1.0                  # jog: clear of the drop by 1 mm
    bar = (box(-xe, -xj, yf - w / 2, yf + w / 2, BA.z1 - h, BA.z1) + box(xj, xe, yf - w / 2, yf + w / 2, BA.z1 - h, BA.z1)
           + box(-xj - w, xj + w, yj0, yj0 + w, BA.z1 - h, BA.z1))
    for sx in (-1, 1):
        bar += box(sx * xj, sx * (xj + w), yf - w / 2, yj0 + w, BA.z1 - h, BA.z1)
    return bar


STRUT = dict(t=3.0, h=6.0, ring=3.0)     # idler strut: thickness off the wall, bar height, collar wall round the spacer


def make_idler_strut():
    """Right front idler strut, glued on the base side's OUTSIDE face (the battery bay is behind the wall inside):
    a flat bar from the motor holder's ring to a collar that hugs the idler spacer, so the track's pull on the idler
    goes straight back to the motor holder. Prints flat."""
    (yc, zc), (yi, zi) = DRIVE, FRONT
    dy_, dz_ = yi - yc, zi - zc
    L = math.hypot(dy_, dz_)
    uy, uz = dy_ / L, dz_ / L                                          # along the bar
    ny, nz = -uz, uy                                                   # across it
    rc = D.collar_bore(RT) / 2 + BA.collar_wall                        # motor holder ring's outside radius
    a = (yc + uy * (rc - 2.0), zc + uz * (rc - 2.0))                   # starts on the ring
    b = (yi - uy * 8.0, zi - uz * 8.0)                                 # ends in the collar
    h = STRUT["h"] / 2
    pts = [(a[0] + ny * h, a[1] + nz * h), (b[0] + ny * h, b[1] + nz * h), (b[0] - ny * h, b[1] - nz * h),
           (a[0] - ny * h, a[1] - nz * h)]
    x0, x1 = SO, SO + STRUT["t"]
    bar = prism_yz(pts, x0, x1)
    rs = 7.0 + 0.2                                                     # spacer radius + clearance
    collar = D.rod_x(rs + STRUT["ring"], x0, x1, yi, zi)
    strut = (bar + collar) - D.rod_x(rs, x0 - 1, x1 + 1, yi, zi)
    return strut - D.rod_x(D.collar_bore(RT) / 2, x0 - 1, x1 + 1, yc, zc)   # clear of the motor's face


def make_spacer():
    """Idler spacer (right rear): a ring glued to the wall's outside. The idler's pin is pressed into its insert
    pocket (no insert in it) and goes on into the wall's hole."""
    y, z = REAR
    x0 = SO
    sp = D.rod_x(7.0, x0, x0 + IDLER_BOSS, y, z) - D.rod_x(S.clear_d / 2, x0 - 1, x0 + IDLER_BOSS + 1, y, z)
    return sp - D.rod_x(S.insert_d / 2, x0 + IDLER_BOSS - S.insert_depth, x0 + IDLER_BOSS + 1, y, z)


def make_bay_lid():
    """Closes the charger bay: 2 x M3x6, vent slots, a rib that holds the board down on its ledges."""
    bx0, bx1, by0, by1, bz0, bz1 = BAY
    lid = box(bx0 - 3.6, bx1 + 3.6, by0 + 0.1, by1, bz1, bz1 + 1.6)
    for sx in (-1, 1):
        lid -= D.rod_z(S.clear_d / 2, bz1 - 1, bz1 + 3, sx * bx1, -60.0)
    for k in range(4):
        for sx in (-1, 1):
            lid -= box(sx * 2.0, sx * 8.0, by0 + 5 + k * 6, by0 + 7.5 + k * 6, bz1 - 1, bz1 + 3)
    cz1 = charger_box()[5]
    lid += box(-1, 1, by0 + 3, by1 - 3, cz1 + 0.3, bz1 + 0.1)
    return lid


# ---------------------------------------------------------------- deck + neck
def neck_x(z, inset=0.0):
    zb, zt = DECK_Z + DECK_T, HZ0
    f = (z - zb) / (zt - zb)
    k = math.hypot(1, (NK.x_bot - NK.x_top) / NK.h)
    return NK.x_bot + f * (NK.x_top - NK.x_bot) - inset * k


@functools.lru_cache(maxsize=None)
def make_deck():
    zb, zt = DECK_Z, HZ0
    part = base_solid(0.0, top_extra=10) & box(-300, 300, -300, 300, zb, zb + DECK_T)
    z0 = zb + DECK_T - 0.01
    out = [(-neck_x(z0), z0), (neck_x(z0), z0), (neck_x(zt), zt), (-neck_x(zt), zt)]
    t = NK.wall
    inn = [(-neck_x(zb - 1, t), zb - 1), (neck_x(zb - 1, t), zb - 1), (neck_x(zt + 1, t), zt + 1),
           (-neck_x(zt + 1, t), zt + 1)]
    inner = prism_xz(inn, NK.y[0] + t, 90) & behind(SLOPE_C - t * math.sqrt(2))
    part += (prism_xz(out, NK.y[0], 90) & behind(SLOPE_C)) - inner
    part -= inner & box(-200, 200, -200, 200, zb - 1, zb + DECK_T + 0.01)
    for x, y in NECK_PILLARS:
        sx = 1 if x > 0 else -1                                       # post on the bed, with a full-height fin out
        fin = prism_xz([(x - sx * 2.0, zb), (sx * (neck_x(zb, t) + 0.2), zb), (sx * (neck_x(zt, t) + 0.2), zt),
                        (x - sx * 2.0, zt)], y - 1.0, y + 1.0)        # to the sloping neck wall
        part += (D.rod_z(4.0, zb, zt, x, y) + fin) & behind(SLOPE_C)
        part -= D.rod_z(S.insert_d / 2, zt - S.insert_depth, zt + 1, x, y)
    yf = NECK_PILLARS[0][1]                                           # front screws: ribs out to the side walls
    for sx in (-1, 1):
        part += box(sx * 36.0, sx * (BA.w / 2 - 0.5), yf - RIB_W / 2, yf + RIB_W / 2, zb + DECK_T - 0.1,
                    zb + DECK_T + RIB_D)
    for x, y in deck_screws() + bracket_screws(1) + bracket_screws(-1):
        part -= D.rod_z(S.clear_d / 2, zb - 1, zb + DECK_T + 1, x, y)
    for sx in (-1, 1):                                                # AS5600 wires, behind each bracket
        part -= D.rod_z(3.5, zb - 1, zb + DECK_T + 1, sx * (SI - 8.0), EN.y[0] - 5.0)
    return vented(part, None)


# ---------------------------------------------------------------- head
def head_solid(i: float):
    H = HD
    return Pos(0, 0, HZ0 + H.h / 2) * chamfer(Box(H.w - 2 * i, H.d - 2 * i, H.h - 2 * i).edges(),
                                               H.cham - (2 - math.sqrt(2)) * i)


def windows(grow: float = 0.0):
    """Eye, display and camera-strip windows, in (x, z); grown by `grow` for the tunnel walls."""
    ex, ez, er = PH.eye
    dw, d0, d1 = PH.display
    s = (Pos(-ex, PB + ez) * Circle(er + grow) + Pos(ex, PB + ez) * Circle(er + grow)
         + Pos(0, PB + (d0 + d1) / 2) * RectangleRounded(dw + 2 * grow, d1 - d0 + 2 * grow, 2.5 + grow)
         + Pos(0, PB + PH.cam[1]) * RectangleRounded(48 + 2 * grow, 8 + 2 * grow, 3.5 + grow))
    return s


def funnel():
    """Rear camera's view: from the phone's back out through the head's back, as wide as the camera sees."""
    cx, cz_, fl, hh, hv = PH.rcam
    cz = PB + cz_
    y1 = HD.hump_back - 5
    L = PYB - y1
    th, tv = math.tan(math.radians(hh)), math.tan(math.radians(hv))
    x0, x1 = cx - 6, cx + fl + 6
    plan = Pos(0, 0, HZ0) * extrude(Polygon((x0 - L * th, y1), (x1 + L * th, y1), (x1, PYB), (x0, PYB), align=None),
                                    HD.h + 30)
    side = prism_yz([(PYB, cz - 6), (PYB, cz + 6), (y1, cz + 6 + L * tv), (y1, cz - 6 - L * tv)], -200, 200)
    return plan & side


def _shell():
    return head_solid(0.0) - head_solid(HD.wall)


LAP = 5.0                                          # glue lap: a flange this long inside each joint


@functools.lru_cache(maxsize=None)
def head_panels() -> dict:
    """The head as flat panels, each printed lying on the bed. The front, roof and floor each own their rounded
    (chamfered) edges whole, so no joint lands on a corner; each ends in a LAP flange just inside, which the next
    panel overlaps and is glued to. The sides are plain flat plates. The back stays open (the hump comes later)."""
    H = HD
    t = H.wall
    yfi = HY1 - t
    zf, zr = HZ0 + t, HTOP - t
    yj = HY1 - H.cham                                              # front / rest joint
    zrj, zfj = HTOP - H.cham, HZ0 + H.cham                         # roof / sides, floor / sides joints
    shell = _shell() & box(-200, 200, SPLIT_Y, 200, -10, 500)
    ring = head_solid(t) - head_solid(2 * t)                       # the laps sit just inside the shell
    big = 300
    front = (shell & box(-big, big, yj, big, -10, 500)) + (ring & box(-big, big, yj - LAP, yj + 1.0, -10, 500))
    roof = shell & box(-big, big, SPLIT_Y, yj, zrj, 500)
    roof += ring & box(-big, big, SPLIT_Y, yj - LAP - 0.3, zrj - LAP, zrj + 1.0)
    floor = shell & box(-big, big, SPLIT_Y, yj, -10, zfj)
    floor += ring & box(-big, big, SPLIT_Y, yj - LAP - 0.3, zfj - 1.0, zfj + LAP)
    sides = shell & box(-big, big, SPLIT_Y, yj, zfj, zrj)

    # front: window tunnels (their back ends are the phone's front stop), rails, ledges under the phone
    front += on_front(windows(t) - windows(), PYF, yfi + 0.2)
    front -= on_front(windows(), PYF - 1, HY1 + 1)
    for sx in (-1, 1):
        front += box(sx * RAIL_X, sx * (RAIL_X + PHONE_T), STOP_Y - PHONE_T, yfi + 0.1, zf + 0.3, zr - 0.3)
        front += box(sx * 12.0, sx * (RAIL_X + 0.1), STOP_Y - PHONE_T, yfi + 0.1, PB - PHONE_T, PB)
        front += box(sx * 12.0, sx * (12.0 + PHONE_T), STOP_Y - PHONE_T, yfi + 0.1, zf + 0.3, PB)   # ledge leg
        front -= box(sx * RAIL_X, sx * (RAIL_X + 10.0), STOP_Y - PHONE_T - 1, PYF - 0.5, zr - 12, HTOP + 1)
    for x, y in NECK_PILLARS:                                     # notch in each rail's foot over the front neck
        if y > 0:                                                 # screw's head (cut by hand on the first print)
            front -= box(x - 3.0, x + 3.0, y - 4.5, y + 4.5, zf - 1, zf + 5.5)
    # roof: phone slot with finger notches either side, magnet bosses for the hatch, the rear camera's opening
    roof -= box(-RAIL_X - 0.1, RAIL_X + 0.1, STOP_Y, PYF + 0.2, zr - 1, HTOP + 1)
    for sx in (-1, 1):
        roof -= box(sx * RAIL_X, sx * (RAIL_X + 10.0), STOP_Y + 0.5, PYF - 0.5, zr - 12, HTOP + 1)
    for x, y in HATCH_MAG:                                         # magnets go in from inside, under a 0.45 skin
        roof += D.rod_z(4.0, zr - 3.0, zr + 0.1, x, y)
        roof -= D.rod_z(2.6, zr - 4.0, HTOP - t, x, y)
    roof -= funnel()
    # floor: zip-tie slots, opening for the plug and the wires, ribs from the sides in to the neck screws
    for x, y in H.ties:
        for dx in (-9.0, 9.0):
            floor -= box(x + dx - 1.0, x + dx + 1.0, y - 2.5, y + 2.5, HZ0 - 1, zf + 1)
    floor -= box(-30, 30, STOP_Y - 2.0, yj, HZ0 - 1, zf + 1)
    front -= box(-30, 30, STOP_Y - 2.0, yj + 0.01, HZ0 - 1, zf + t + 0.1)             # same opening in its lap
    xi = H.w / 2 - t
    for x, y in NECK_PILLARS:
        sx = 1 if x > 0 else -1
        front_post = y > 0                                        # the front's glue lap lies on the floor from
        yr = y - 3.55 if front_post else y                        # yj - LAP to yj: keep the rib behind it and the
        br = 2.9 if front_post else 4.0                           # boss inside the rail notch
        x0r = x if front_post else x + sx * 3.3                    # back posts: the rib starts past the screw head
        floor += box(x0r, sx * xi, yr - RIB_W / 2, yr + RIB_W / 2, zf - 0.1, zf + RIB_D) & head_solid(t - 0.05) & box(
            -big, big, SPLIT_Y, yj, -10, 500)
        floor += D.rod_z(br, zf - 0.1, zf + 1.5, x, y)
    for x, y in NECK_PILLARS:
        floor -= D.rod_z(S.clear_d / 2, HZ0 - 1, zf + RIB_D + 1, x, y)
    # a grid of solid bars on the floor, all behind the head front's feet (its rails and ledge legs start at
    # STOP_Y - PHONE_T): four from side to side, three from front to back, one along each side. The boards sit on
    # them. Gussets at the ends of the neck-screw ribs rise to the lap's top, right under the side panels' ribs.
    yb_end = STOP_Y - PHONE_T - 0.55
    clip = head_solid(t - 0.05) & box(-big, big, SPLIT_Y, yj, -10, 500)
    zb0, zb1 = zf - 0.1, zf + BAR_H
    hb = box(-big, big, SPLIT_Y, SPLIT_Y + 2.0, zb0, zb1)                       # along the open back edge
    for yc in (-20.7, 0.0, yb_end - BAR_W / 2):                                 # side to side
        hb += box(-big, big, yc - BAR_W / 2, yc + BAR_W / 2, zb0, zb1)
    for xc in (-36.0, 0.0, 36.0):                                               # front to back
        hb += box(xc - BAR_W / 2, xc + BAR_W / 2, -21.9, yb_end, zb0, zb1)
    for sx in (-1, 1):
        hb += box(sx * 61.5, sx * 63.9, SPLIT_Y, yb_end, zb0, zb1)              # along each side
        for yg, wg in ((NECK_PILLARS[1][1], BAR_W), (NECK_PILLARS[0][1] - 3.55, RIB_W)):
            hb += box(sx * 60.0, sx * xi, yg - wg / 2, yg + wg / 2, zb0, zfj + LAP)
    floor += hb & clip
    # the phone's rails stand on the floor: a pad under each rail's back end (the phone's weight goes ledges -> rails
    # -> floor -> neck screws, in compression, not through the glue) and a guide either side that locates the front
    yr0, yr1 = STOP_Y - PHONE_T + 0.15, NECK_PILLARS[0][1] - 4.5 - 0.5
    for sx in (-1, 1):
        floor += box(sx * RAIL_X, sx * (RAIL_X + PHONE_T), yr0, yr1, zf - 0.1, zf + 0.3)
        for a, b in ((RAIL_X - 1.3, RAIL_X - 0.1), (RAIL_X + PHONE_T + 0.1, RAIL_X + PHONE_T + 1.3)):
            floor += box(sx * a, sx * b, yr0, yr1, zf - 0.1, zf + 3.0)
    # sides: the arm mount (4 plain holes on a 30 mm square in rib nodes), a rib frame with a diagonal, ribs down
    # to the floor lap and up to the roof lap. Bolt the arm on later with M3 screws and nuts.
    ay, az = H.shoulder
    a = H.arm_square / 2
    zc = HZ0 + az
    z_lo, z_hi = zfj + LAP + 0.3, zrj - LAP - 0.3
    nodes = [(ay - a, zc - a), (ay + a, zc - a), (ay + a, zc + a), (ay - a, zc + a)]
    bars = [(nodes[k], nodes[(k + 1) % 4]) for k in range(4)] + [(nodes[0], nodes[2])]
    bars += [(nodes[0], (NECK_PILLARS[1][1], z_lo)), (nodes[1], (NECK_PILLARS[0][1], z_lo)),
             (nodes[3], (nodes[3][0], z_hi)), (nodes[2], (nodes[2][0], z_hi))]
    out = {}
    for sx, name in ((1, "R"), (-1, "L")):
        side = sides & box(0, sx * big, -big, big, -10, 500)
        x0, x1 = sx * (xi + 0.1), sx * (xi - RIB_D)
        ribs = None
        for (y0, z0), (y1, z1) in bars:
            r = wall_rib(x0, x1, (y0, z0), (y1, z1))
            ribs = r if ribs is None else ribs + r
        for y, z in nodes:
            ribs += D.rod_x(4.0, x0, x1, y, z)
        side += ribs & box(-big, big, SPLIT_Y + 1, yj - LAP - 0.3, z_lo, z_hi)
        for y, z in nodes:
            side -= D.rod_x(S.clear_d / 2, sx * (xi - RIB_D - 1), sx * (H.w / 2 + 1), y, z)
        side -= D.rod_x(H.arm_hole / 2, sx * (xi - RIB_D - 1), sx * (H.w / 2 + 1), ay, zc)
        out[f"head side {name}"] = vented(side, X_DOWN if sx > 0 else Rot(0, -90, 0))
    out.update({"head front": front, "head roof": vented(roof - front, FLIP), "head floor": vented(floor, None),
                "head frame": make_phone_frame() - front})          # the frame fits between the rails, on the ledges
    return out


def make_phone_frame():
    """Back stop for the phone: a flat U (open at the top, where the phone slides in), glued onto the backs of the
    two rails. Its middle stays open for the rear camera. (The plug is in front of it.)"""
    y0, y1 = STOP_Y - PHONE_T, STOP_Y
    xo = RAIL_X + PHONE_T
    zt = HTOP - HD.wall - 0.3
    return box(-xo, xo, y0, y1, PB - PHONE_T, zt) - box(-26.0, 26.0, y0 - 1, y1 + 1, PB + 8.0, zt + 1)


def hump_curve(i: float) -> list:
    """Outline of the rounded back in (y, z), inset by i: a quarter ellipse from the head's top back edge out to the
    bulge, then another down and in to the deck's back edge."""
    zb, zt = DECK_Z + DECK_T, HTOP
    hm = zb + HD.hump_mid * (zt - zb)
    yb = HD.hump_back
    a1, b1 = (SPLIT_Y - yb) - i, (zt - hm) - i
    a2, b2 = (BA.y[0] - yb) - i, (hm - zb) - i
    pts = [(SPLIT_Y - a1 * math.sin(k / 24 * math.pi / 2), hm + b1 * math.cos(k / 24 * math.pi / 2)) for k in range(25)]
    pts += [(BA.y[0] - a2 * math.cos(k / 12 * math.pi / 2), hm - b2 * math.sin(k / 12 * math.pi / 2))
            for k in range(1, 13)]
    return pts


def make_hump():
    """The rounded back, hollow and open at the front and the bottom. A lip at the top tucks under the head's roof;
    a flange at the bottom takes the base's two back corner screws. Notches in the sides clear the encoder
    brackets. Split down the middle into two halves that print flat side down."""
    t, w = HD.wall, HD.w / 2 - 0.2
    zb = DECK_Z + DECK_T
    outer = hump_curve(0.0) + [(SPLIT_Y, zb)]
    inner = hump_curve(t) + [(BA.y[0], zb - 2), (SPLIT_Y + 3, zb - 2), (SPLIT_Y + 3, HTOP - t)]
    part = prism_yz(outer, -w, w) - prism_yz(inner, -(w - t), w - t)
    part += box(-w, w, BA.y[0], -70.0, zb, zb + t)                                       # flange on the deck
    for x, y in deck_screws():
        if y < 0:
            part -= D.rod_z(S.clear_d / 2, zb - 1, zb + 2, x, y)
    zr = HTOP - HD.wall
    part += box(-w + 1.5, w - 1.5, SPLIT_Y - 2.0, SPLIT_Y + 6, zr - 1.2, zr)                 # lip under the roof
    ztop = _enc_ztop()
    for sx in (-1, 1):
        part -= box(sx * (w - 3), sx * (w + 1), EN.y[0] - 1, SPLIT_Y + 1, zb - 1, ztop + 12)
    return part - funnel()


def make_hatch():
    """Roof hatch over the phone slot: a plate, a lip that drops into the slot, two magnets underneath, a notch at
    the back edge to lift it by. Prints top face down."""
    yc = (STOP_Y + PYF) / 2
    d = PYF - STOP_Y + 10
    plate = box(-61, 61, yc - d / 2, yc + d / 2, HTOP, HTOP + 3.0)
    plate += box(-RAIL_X + 0.4, RAIL_X - 0.4, STOP_Y + 0.4, PYF - 0.2, HTOP - HD.wall + 0.2, HTOP + 0.1)
    plate -= box(-12, 12, yc - d / 2 - 1, yc - d / 2 + 3, HTOP - 1, HTOP + 4)                     # finger notch
    for x, y in HATCH_MAG:
        plate -= D.rod_z(2.6, HTOP - 0.1, HTOP + 2.2, x, y)
    return plate


WHEEL_HUB = 3.0                                  # wall round the bore
WHEEL_RIM = 1.5                                  # rim under the teeth
WHEEL_SPOKE = 1.5                                # 3 spokes this wide


def light_wheel(bore_r, bore, counterbore=0.0, rim_len=None):
    """Outer face at z = 0, hub towards +z. A hub WHEEL_HUB thick round the bore, 3 spokes, a thin rim with the 10
    teeth that sit in the link windows. rim_len: how far the rim and spokes run along the hub (default the rim)."""
    T = RT.track
    rp = D.r_pitch(RT)
    rim_r = rp - T.knuckle_d / 2 - 0.3
    tip_r = rp * math.cos(math.pi / T.teeth) + D.pin_h(RT) - T.tooth_short
    across, base, tip = T.tooth
    hub_len = WO - D.hub_in(RT)
    hub_r = bore_r + WHEEL_HUB
    rl = rim_len or T.rim_w
    part = D.rod_z(rim_r, 0, rl) - D.rod_z(rim_r - WHEEL_RIM, -1, rl + 1)
    part += D.rod_z(hub_r, 0, hub_len)
    for k in range(3):
        part += Rot(0, 0, 90 + k * 120) * box(hub_r - 0.5, rim_r - WHEEL_RIM + 0.5, -WHEEL_SPOKE / 2, WHEEL_SPOKE / 2,
                                              0, rl)
    tooth = extrude(Face(Wire.make_polygon([Vector(-base / 2, rim_r - 0.3), Vector(base / 2, rim_r - 0.3),
                                            Vector(tip / 2, tip_r), Vector(-tip / 2, tip_r)], close=True)), across)
    tooth = Pos(0, 0, T.rim_w / 2 - across / 2) * tooth
    for k in range(T.teeth):
        part += Rot(0, 0, k * 360 / T.teeth) * tooth
    part &= box(-50, 50, -50, 50, TRIM, 100)                     # teeth start on the bed: nothing hangs
    part -= bore
    if counterbore:
        part -= D.rod_z(M.boss_d / 2 + 0.8, hub_len - counterbore, hub_len + 1)
    return part


def make_sprocket_enc():
    """Track sprocket: a light wheel (rim and spokes only under the teeth, the hub runs on to the motor), the D-hole
    only where the shaft is, a socket in its outer face for the magnet post. Prints outer face down: the teeth sit on
    the bed."""
    hub_len = WO - D.hub_in(RT)
    cb = (SO + M.boss_h + 0.5) - D.hub_in(RT)
    shaft_from = hub_len - (M.shaft_len - 0.5) - 1.0
    bore_r = M.shaft_d / 2 + RT.fit.shaft
    part = light_wheel(bore_r, D.d_hole(RT, RT.fit.shaft, shaft_from, hub_len + 1), cb)
    return part - D.rod_z(POST_SPIGOT / 2 + 0.2, TRIM - 1, TRIM + POST_SOCKET)


POST_SPIGOT, POST_SOCKET = 3.6, 4.0


def make_magnet_post():
    """Magnet post: glued into the sprocket's socket, carries the two 3.5x2 magnets (side by side, opposite poles up)
    out past the track's edge to the AS5600. Lying as printed: magnet end down."""
    r = M.shaft_d / 2 + RT.fit.shaft + WHEEL_HUB
    ln = (X_MAG - WO) + TRIM                                     # sprocket's outer face to the magnet face
    post = D.rod_z(r, 0, ln) + D.rod_z(POST_SPIGOT / 2, ln - 0.1, ln + POST_SOCKET - 0.4)
    d, t = EN.magnet
    rr = d / 2 + EN.magnet_fit
    return post - (D.rod_z(rr, -1, t + 0.2, -rr, 0) + D.rod_z(rr, -1, t + 0.2, rr, 0) + box(-rr, rr, -rr, rr, -1, t + 0.2))


def _board_x():
    xf = X_MAG + EN.gap + EN.chip                                   # board's chip side
    return xf, xf + EN.board[2]


def _enc_ztop():
    return DRIVE[1] + D.r_pitch(RT) + D.pin_h(RT) + 2.6             # bracket arm, 2.6 over the track


ENC_SLIDE = [(86.0, -36.0), (86.0, -24.0)]                           # slider screws (x, y): inserts in the bracket's pad
PAD_H = 6.5


def make_enc_bracket():
    """Right encoder bracket (fixed): a foot on the deck (2 x M3x6 into the base), up and over the track, a pad with
    two inserts for the slider. One profile extruded along the robot: prints on its side, no supports."""
    zd, ztop = DECK_Z + DECK_T, _enc_ztop()
    t = 1.5
    y0, y1 = EN.y
    part = (box(SI - 10.4, SO + 1.6, y0, y1, zd, zd + t)            # foot
            + box(SO - 0.4, SO + 1.6, y0, y1, zd, ztop + t)          # riser, clear of the screw heads beside it
            + box(SO - 0.4, 96.0, y0, y1, ztop, ztop + t)            # over the track
            + box(78.0, 94.0, y0, y1, ztop, ztop + PAD_H))           # pad for the slider's inserts
    for x, y in bracket_screws(1):
        part -= tear_z(S.clear_d / 2, zd - 1, zd + t + 1, x, y, (0, 1))
    for x, y in deck_screws():                                        # the deck screw's head beside the foot
        if x > 0 and y < 0:
            part -= tear_z(S.head_d / 2 + 0.4, zd - 1, zd + t + 1, x, y, (0, 1))
    for x, y in ENC_SLIDE:
        part -= tear_z(S.insert_d / 2, ztop + PAD_H - S.insert_depth, ztop + PAD_H + 1, x, y, (0, 1))
    return part


def make_enc_slider():
    """Right encoder slider: sits on the bracket's pad, 2 x M3x6 through 10 mm slots. Loosen, slide the AS5600 in or
    out until it reads the magnet well (about 1 mm gap), tighten. The board screws to two ribs on the inside face
    (2 x M3x6 through diagonal corner holes, heads on the chip side, clear of the magnet)."""
    dy, dz = DRIVE
    xf, xb = _board_x()
    xi = xb + EN.header_room
    xo = xi + EN.plate
    zp = _enc_ztop() + PAD_H
    y0, y1 = EN.y
    o, hd = EN.hole
    rib, t = 3.0, 1.5
    part = (box(76.0, xo, y0, y1, zp, zp + t)                         # tab on the pad
            + box(xi, xo, y0, y1, dz - 16.0, zp + t)                  # plate outside the sprocket
            + box(xb, xi + 0.1, y0, y1, dz + o - rib, dz + o + rib)   # ribs the board screws to
            + box(xb, xi + 0.1, y0, y1, dz - o - rib, dz - o + rib))
    for x, y in ENC_SLIDE:                                            # slots: +-5 mm, with a 45 deg roof
        r = S.clear_d / 2 + 0.1
        gable = Polygon((x - 5 - r, y), (x + 5 + r, y), (x, y + 5 + r), align=None)
        part -= (D.rod_z(r, zp - 1, zp + t + 1, x - 5, y) + D.rod_z(r, zp - 1, zp + t + 1, x + 5, y)
                 + box(x - 5, x + 5, y - r, y + r, zp - 1, zp + t + 1) + Pos(0, 0, zp - 1) * extrude(gable, t + 2))
    for sy, sz in ((-1, -1), (1, 1)):
        part -= tear_x(S.insert_d / 2, xb - 1, xb + S.insert_depth, dy + sy * o, dz + sz * o, (1, 0))
    return part


def as5600(sx=1):
    """Board with its chip towards the magnet and the right-angle header strips (and plugs) on the back."""
    xf, xb = _board_x()
    dy, dz = DRIVE
    bw, bh, bt = EN.board
    b = box(xf, xb, dy - bw / 2, dy + bw / 2, dz - bh / 2, dz + bh / 2)
    o, hd = EN.hole
    for sy in (-1, 1):
        for sz in (-1, 1):
            b -= D.rod_x(hd / 2, xf - 1, xb + 1, dy + sy * o, dz + sz * o)
    b += box(xf - EN.chip, xf, dy - 2.5, dy + 2.5, dz - 2.5, dz + 2.5)
    for y0 in (-9.5, 6.5):
        b += box(xb, xb + 5.0, dy + y0, dy + y0 + 3.0, dz - 5.1, dz + 5.1)
    return b if sx > 0 else mirror(b, Plane.YZ)


def capsule_x(r, x0, x1, y, z):
    """Round rod along X from x0 to x1, with 45 deg cone ends running out to points r beyond each end."""
    cone = Cone(r, 0, r, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return (D.rod_x(r, x0, x1, y, z) + Pos(x1, y, z) * Rot(0, 90, 0) * cone
            + Pos(x0, y, z) * Rot(0, -90, 0) * cone)


def make_link_side(R=None):
    """Track link in robot terms: ground face at z = 0, joints along X at y = +-pitch/2, SNAP_PIN_H up. One outline
    (in y, z) grown across the whole width, plus the tooth window.
    +y end: a round bar on a thin web down to the plate (the web leans a little forward so the next link can wrap
    40 deg round a wheel). -y end: a hook, a ring round the last link's bar with a throat 0.5 mm narrower than the
    bar, chamfered to lead it in: press it down over the bar until it clicks. Prints standing on its side."""
    T = RT.track
    hp, hw, pt = T.pitch / 2, T.width / 2, T.plate_t
    sn = SNAP
    ph, rb, rs = sn["pin_h"], sn["bar_r"], sn["sock"]
    ro = rs + sn["wall"]                                          # hook's outside radius
    low = ph - 1.8                                                # hook's lowest point: clears the last link's plate
    y0 = -hp + sn["tail"] + sn["gap"] + 0.15                      # plate starts past the last link's plate end
    y1 = hp + sn["tail"]                                          # and reaches under its own bar's web
    pl = prism_yz([(y0, 0), (y1, 0), (y1, pt), (y0, pt)], -hw, hw)
    pl -= box(-hw - 1, hw + 1, hp - sn["swing"], hp + sn["web_off"] - sn["web"] / 2, sn["thin"], pt + 1)   # the next
    # link's hook dips here as the track wraps a wheel
    web_a = prism_yz([(hp + sn["web_off"] - sn["web"] / 2, 0), (hp + sn["web_off"] + sn["web"] / 2, 0),
                      (hp + sn["web_off"] + sn["web"] / 2, ph - 0.7), (hp + sn["web_off"] - sn["web"] / 2, ph - 0.7)],
                     -hw, hw)
    # end stops: the hook's hole is closed at both ends by 45 deg cones, and the bar is shorter with cone tips to
    # match, so the bar cannot slide out sideways (45 deg prints without support, as the link stands on its side)
    xe = hw - sn["cap"] - rs                                      # hook's hole is round from -xe to xe
    bar = capsule_x(rb, -(xe - sn["end_gap"]), xe - sn["end_gap"], hp, ph)
    ring = D.rod_x(ro, -hw, hw, -hp, ph) - capsule_x(rs, -xe, xe, -hp, ph)
    m = sn["mouth"] / 2
    zt = low + 0.25                                               # throat (mouth wide) from the socket down to here,
    ring -= prism_yz([(-hp - m, ph), (-hp + m, ph), (-hp + m, zt), (-hp + m + 0.35, low - 0.1),   # then a 45 deg
                      (-hp - m - 0.35, low - 0.1), (-hp - m, zt)], -hw - 1, hw + 1)               # lead-in
    ring -= box(-hw - 1, hw + 1, -hp - ro - 1, -hp + ro + 1, -1, low)
    web_b = box(-hw, hw, y0, y0 + sn["web"], 0, ph) + box(-hw, hw, -hp + rs + 0.3, y0 + sn["web"], ph - 0.5, ph + 0.5)
    part = pl + web_a + bar + ring + web_b
    wx, wy = T.window                                             # tooth window, pointed towards +x (up as printed)
    part -= Pos(0, 0, -1) * extrude(Polygon((-wx / 2, -wy / 2), (wx / 2, -wy / 2), (wx / 2 + wy / 2, 0),
                                            (wx / 2, wy / 2), (-wx / 2, wy / 2), align=None), 20)
    return part


SIDE_UP = Rot(0, -90, 0)                                          # link's x (across the track) points up as printed


def make_link_plate_side(n=8, cols=10, space=3.0):
    """n links standing on their sides, in rows."""
    link = SIDE_UP * make_link_side()
    bb = link.bounding_box()
    dx, dy = bb.size.X + space, bb.size.Y + space
    out = None
    for i in range(n):
        q = Pos((i % cols) * dx - bb.min.X, (i // cols) * dy - bb.min.Y, -bb.min.Z) * link
        out = q if out is None else out + q
    return out


D.make_link = make_link_side


def make_short_idler():
    """Light idler (turns on its 2.7 mm pin), its hub cut back to clear the spacer on the wall."""
    keep = WO - (SO + IDLER_BOSS + 0.5)
    hub_len = WO - D.hub_in(RT)
    r = RT.track.idler_bore / 2
    return light_wheel(r, D.rod_z(r, -1, hub_len + 1)) & box(-50, 50, -50, 50, -1, keep)


def make_test_kit():
    return (Pos(-26, 0, 0) * flat(make_sprocket_enc()) + Pos(26, 0, 0) * flat(make_short_idler())
            + Pos(0, -28, 0) * flat(make_magnet_post())
            + Pos(-40, 24, 0) * make_link_plate_side(n=8, cols=8))


# ---------------------------------------------------------------- bought parts
def phone_box():
    return (-PH.w / 2, PH.w / 2, PYB, PYF, PB, PB + PH.h)


def bought() -> dict:
    out = {"phone": box(*phone_box())}
    pw, pt, pl = CB.plug
    out["usb plug"] = box(-pw / 2, pw / 2, PLUG_Y - pt / 2, PLUG_Y + pt / 2, PB - pl, PB)
    # the rest of the straight drop the plug and its cable need, down through the neck and the deck into the base
    out["usb drop"] = box(-pw / 2, pw / 2, PLUG_Y - pt / 2, PLUG_Y + pt / 2, PB - CB.drop, PB - pl)
    # then the cable turns and the OTG pair lies on the floor, beside the battery bay
    w, h, ln = CB.pair
    out["usb pair"] = box(-34 - w / 2, -34 + w / 2, 7.0, 7.0 + ln, FLOOR + BAR_H + 0.2, FLOOR + BAR_H + 0.2 + h)
    zf = HZ0 + HD.wall
    zb = zf + BAR_H                                                   # the boards sit on the head floor's bars
    out["ESP32"] = box(-52, 12, -20.5, 7.5, zb, zb + 16)               # MEASURE  ESP32-S3 board on its headers
    out["TB6612"] = box(20, 41, -20.5, 0.5, zb, zb + 12)              # 43846
    out["buck"] = box(20, 42, 1.0, 17.5, zb, zb + 6)                  # 1681309
    out["battery"] = box(*battery_box())
    out["charger"] = box(*charger_box())
    for sx, side in ((1, "R"), (-1, "L")):
        a, b = sx * SO, sx * (SO - M.length)
        out[f"motor {side}"] = (D.rod_x(M.d / 2, a, b, *DRIVE) + D.rod_x(5, b, b - sx * M.tail, *DRIVE)
                                + D.rod_x(M.boss_d / 2, a, a + sx * M.boss_h, *DRIVE))
        out[f"AS5600 {side}"] = as5600(sx)
    return out


# ---------------------------------------------------------------- assembly, checks, export, pictures
PHASES = {"R": (13.5, 3.0, 33.75), "L": (22.5, 33.0, 2.25)}   # teeth in the link windows (sprocket, front, rear; middle of the clear range, found by scanning)


def tracks() -> dict:
    out = {}
    pins = D.path_points(RT, RT.track.links)
    link, idler, sprocket = D.make_link(RT), make_short_idler(), make_sprocket_enc()
    for sx, side in ((1, "R"), (-1, "L")):
        ph_s, ph_f, ph_r = PHASES[side]
        for n, c, w in (("sprocket", DRIVE, Rot(0, 0, ph_s) * sprocket), ("rear idler", REAR, Rot(0, 0, ph_r) * idler),
                        ("front idler", FRONT, Rot(0, 0, ph_f) * idler)):
            out[f"{n} {side}"] = Pos(sx * WO, *c) * Rot(0, -90 * sx, 0) * w
        for k in range(RT.track.links):
            out[f"link {side} {k}"] = D.link_frame(RT, pins[k], pins[(k + 1) % len(pins)], sx) * link
    return out


def place() -> dict:
    parts = {"lid bay": make_bay_lid(), "lid box": make_charger_box(), "deck": make_deck(), "hatch": make_hatch()}
    parts.update(base_panels())
    parts.update(head_panels())
    sp = make_spacer()
    post = Pos(X_MAG, *DRIVE) * Rot(0, -90, 0) * make_magnet_post()
    for sx, side in ((1, "R"), (-1, "L")):
        for k, c in enumerate((REAR, FRONT)):
            q = Pos(0, c[0] - REAR[0], c[1] - REAR[1]) * sp
            parts[f"spacer {side} {k}"] = q if sx > 0 else mirror(q, Plane.YZ)
        parts[f"magnet post {side}"] = post if sx > 0 else mirror(post, Plane.YZ)
        st = make_idler_strut()
        parts[f"strut {side}"] = st if sx > 0 else mirror(st, Plane.YZ)
        for k, c in enumerate((REAR, FRONT)):
            parts[f"pin {side} {k}"] = make_idler_pin(sx, *c, press_d=S.insert_d - 0.02)   # as pressed in: no overlap
            parts[f"clip {side} {k}"] = make_idler_clip(sx, *c)
        parts[f"rest {side}"] = make_motor_rest(sx)
    for name, f in (("bracket", make_enc_bracket), ("slider", make_enc_slider)):
        p = f()
        parts[f"{name} R"], parts[f"{name} L"] = p, mirror(p, Plane.YZ)
    parts.update(bought())
    parts.update(tracks())
    return parts


WHEELS = ("sprocket", "rear idler", "front idler")
# pairs that are meant to share space (a shaft in its hole, a board on its screws). Printed parts are NOT here:
# they may touch, never overlap
ALLOWED = [("usb plug", "phone"), ("usb plug", "usb drop"), ("motor", "base side"), ("sprocket", "motor"),
           ("magnet post", "sprocket"), ("AS5600", "slider"), ("hatch", "phone")]


def _allowed(a, b):
    for p, q in ALLOWED:
        if (a.startswith(p) and b.startswith(q)) or (a.startswith(q) and b.startswith(p)):
            if p in ("bracket", "slider", "AS5600", "sprocket", "rear idler", "front idler", "magnet post") or \
                    q in ("bracket", "slider", "AS5600", "motor", "sprocket"):
                sa, sb = a.split()[-1], b.split()[-1]
                if sa in "RL" and sb in "RL" and sa != sb:
                    continue
            return True
    return False


def collisions(parts: dict, tol: float = 0.5) -> list:
    boxes = {n: p.bounding_box() for n, p in parts.items()}
    hits = []
    for na, nb in itertools.combinations(parts, 2):
        if _allowed(na, nb):
            continue
        links = [n for n in (na, nb) if n.startswith("link")]
        other = [n for n in (na, nb) if not n.startswith("link")]
        if links and not other:                                       # links against each other: they share pins
            continue
        a, b = boxes[na], boxes[nb]
        if a.min.X > b.max.X or b.min.X > a.max.X or a.min.Y > b.max.Y or b.min.Y > a.max.Y \
                or a.min.Z > b.max.Z or b.min.Z > a.max.Z:
            continue
        v = (parts[na] & parts[nb]).volume
        if v > tol:
            hits.append(f"{na} hits {nb}: {v:.1f} mm3")
    return hits


def printed_g(part, solid=False):
    """Roughly what the slicer will use: 2 walls (and 4 top/bottom layers), about 0.82 mm deep from every face,
    and 10 % infill inside that. Thin covers come out solid; chunky parts mostly infill."""
    v = part.volume
    if solid:
        return v / 1000 * RT.pla
    shell = min(v, part.area * 0.82)
    return (shell + 0.10 * (v - shell)) / 1000 * RT.pla


def flat(part, orient=None):
    on = orient * part if orient is not None else part
    bb = on.bounding_box()
    return Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * on


FRONT_DOWN, BACK_DOWN, X_DOWN, FLIP = Rot(-90, 0, 0), Rot(90, 0, 0), Rot(0, 90, 0), Rot(180, 0, 0)
SHELL, WHEEL, SOLID = 0.9, 0.5, 1.0               # printed mass / solid mass: thin skins are nearly all wall
PRINTS = [  # name, builder, qty, on the bed, orientation, fill, accent
    ("test_kit", make_test_kit, 1, "print first: sprocket, idler, 8 links", None, WHEEL, False),
    ("link_test_x2", lambda: make_link_plate_side(n=2, cols=2), 1, "2 links to test the click (brim on), solid",
     None, SOLID, False),
    ("base_floor", make_base_floor, 1, "rim down, bars up", None, SHELL, False),
    ("base_front", lambda: make_base_wall(True), 1, "outer face down, bars up", FRONT_DOWN, SHELL, False),
    ("base_back", lambda: make_base_wall(False), 1, "outer face down, bars up", BACK_DOWN, SHELL, False),
    ("base_side_R", lambda: base_panels()["base side R"], 1, "outer face down", X_DOWN, SHELL, False),
    ("base_side_L", lambda: base_panels()["base side L"], 1, "outer face down", Rot(0, -90, 0), SHELL, False),
    ("base_beam", make_beam, 1, "flat", None, SHELL, False),
    ("base_beam_front", make_front_beam, 1, "flat", None, SHELL, False),
    ("idler_spacer", make_spacer, 4, "flat", X_DOWN, WHEEL, False),
    ("idler_strut", make_idler_strut, 2, "flat (one is flipped for the left side)", X_DOWN, SHELL, False),
    ("idler_pin", make_idler_pin, 4, "lying on its flat, solid, brim on (print 2 spare)", None, SOLID, False),
    ("motor_rest", make_motor_rest, 2, "lying on its face, solid", X_DOWN, SOLID, False),
    ("magnet_post", make_magnet_post, 2, "magnet end down", None, WHEEL, False),
    ("charger_box", make_charger_box, 1, "floor down (measure the charger board first)", None, SHELL, False),
    ("charger_bay_lid", make_bay_lid, 1, "rib up (measure the charger board first)", FLIP, SHELL, False),
    ("deck_neck", make_deck, 1, "deck down", None, SHELL, False),
    ("head_front", lambda: head_panels()["head front"], 1, "face down", FRONT_DOWN, SHELL, False),
    ("head_roof", lambda: head_panels()["head roof"], 1, "top face down", FLIP, SHELL, False),
    ("head_floor", lambda: head_panels()["head floor"], 1, "bottom face down", None, SHELL, False),
    ("head_side_R", lambda: head_panels()["head side R"], 1, "outer face down", X_DOWN, SHELL, False),
    ("head_side_L", lambda: head_panels()["head side L"], 1, "outer face down", Rot(0, -90, 0), SHELL, False),
    ("phone_frame", lambda: head_panels()["head frame"], 1, "flat", BACK_DOWN, SHELL, False),
    ("sprocket_enc", make_sprocket_enc, 2, "outer face down: teeth on the bed", None, WHEEL, False),
    ("idler", make_short_idler, 4, "outer face down, hub up", None, WHEEL, False),
    (f"track_links_x{RT.track.links + 1}", lambda: make_link_plate_side(n=RT.track.links + 1, cols=10), 2,
     "standing on their sides (brim on), solid", None, SOLID, False),
    ("encoder_bracket_R", make_enc_bracket, 1, "on its side", BACK_DOWN, SHELL, False),
    ("encoder_bracket_L", lambda: mirror(make_enc_bracket(), Plane.YZ), 1, "on its side", BACK_DOWN, SHELL, False),
    ("encoder_slider_R", make_enc_slider, 1, "on its side", BACK_DOWN, SHELL, False),
    ("encoder_slider_L", lambda: mirror(make_enc_slider(), Plane.YZ), 1, "on its side", BACK_DOWN, SHELL, False),
    ("roof_hatch", make_hatch, 1, "top face down", FLIP, SHELL, False),
]
COL = dict(base="#5d6066", deck="#5d6066", head="#5d6066", back="#5d6066", lid="#5d6066", hatch="#5d6066",
           bracket="#5d6066", slider="#5d6066", hump="#5d6066", phone="#0f1720", usb="#222222", TB6612="#c0392b", buck="#1e8f4e", ESP32="#1e8f4e", battery="#1f6fd1",
           charger="#2e8b57", motor="#b0b0b0", AS5600="#f4f4f4", sprocket="#6b6b6b", rear="#6b6b6b",
           front="#6b6b6b", link="#2e2e2e", screen="#0f1720", eye="#bfe9ff", pupil="#0b1118")


def screen_art() -> dict:
    """Eyes and text on the phone screen, for the pictures."""
    y = PYF + 0.05
    ex, ez, er = PH.eye
    out = {}
    for sx in (-1, 1):
        out[f"eye {sx}"] = on_front(Pos(sx * ex, PB + ez) * Circle(er - 2.2), y, y + 0.6)
        out[f"pupil {sx}"] = on_front(Pos(sx * ex - 1.5, PB + ez - 1.5) * Circle(6.5), y + 0.6, y + 1.2)
    dw, d0, d1 = PH.display
    for k, ln in enumerate((40, 46, 30)):
        out[f"eye text {k}"] = on_front(Pos(-(46 - ln) / 2, PB + (d0 + d1) / 2 + 11 - k * 11)
                                        * RectangleRounded(ln, 3.4, 1.5), y, y + 0.6)
    return out


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    parts = place()
    problems = collisions(parts)
    (OUT / "stl").mkdir(parents=True, exist_ok=True)
    for old in (OUT / "stl").glob("*.stl"):
        old.unlink()
    rows, pla = [], 0.0
    for name, builder, qty, how, orient, fill, accent in PRINTS:
        part = builder()
        on = flat(part, orient)
        bb = on.bounding_box()
        if max(bb.size.X, bb.size.Y) > RT.bed or bb.size.Z > 180:
            problems.append(f"{name} is {bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f}: too big for the bed")
        if name in ("base", "deck_neck", "head_front", "head_roof", "head_floor", "head_side_R", "encoder_bracket_R", "encoder_slider_R",
                    "base_floor", "base_front", "base_back", "base_side_R") and len(part.solids()) != 1:
            problems.append(f"{name} is {len(part.solids())} loose pieces")
        export_stl(on, str(OUT / "stl" / f"{name}.stl"))
        g = printed_g(part, solid=fill == SOLID)
        if name != "test_kit":
            pla += g * qty
        rows.append(f"| {name} | {qty} | {how} | {g:.0f} | "
                    f"{bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f} |")

    masses = {"phone": PH.mass, "battery": 130.0, "ESP32": 25.0, "TB6612": 5.0, "buck": 5.0, "motor R": 90.0,
              "motor L": 90.0, "charger": 8.0}
    fills = {"link": SOLID, "sprocket": WHEEL, "rear": WHEEL, "front": WHEEL, "bracket": SHELL, "slider": SHELL, "hump": SHELL, "strut": SHELL,
             "spacer": WHEEL, "magnet": WHEEL}
    items = []
    for n, p in parts.items():
        c = p.center(CenterOf.MASS)
        if n in masses:
            items.append((masses[n], c))
        elif n.split()[0] in ("base", "deck", "head", "lid", "hatch") or n.split()[0] in fills:
            items.append((printed_g(p, solid=fills.get(n.split()[0]) == SOLID), c))
    total = sum(g for g, _ in items)
    com = Vector(sum((c * g for g, c in items), Vector()) / total)
    half_w = TX + RT.track.width / 2
    side, fwd, back = half_w - abs(com.X), FRONT[0] - com.Y, com.Y - REAR[0]
    stab = (f"centre of mass {com.Z:.0f} mm up; tips at a {math.degrees(math.atan2(side, com.Z)):.0f} deg side slope, "
            f"{math.degrees(math.atan2(fwd, com.Z)):.0f} deg forward, {math.degrees(math.atan2(back, com.Z)):.0f} deg "
            "backward")
    if not REAR[0] + 15 < com.Y < FRONT[0] - 15:
        problems.append(f"centre of mass y {com.Y:.0f} is near the end of the track")
    width = 2 * max(p.bounding_box().max.X for p in parts.values())
    length = max(p.bounding_box().max.Y for p in parts.values()) - min(p.bounding_box().min.Y for p in parts.values())

    (OUT / "PRINT_LIST.md").write_text("\n".join([
        "# Print list: the sample robot (generated by cad/sample_build.py)", "",
        "PLA, 0.2 mm layers, no supports. Light: 2 walls, 10 % infill (links solid).", "",
        "| part | qty | on the bed | g each | size mm |", "|---|---|---|---|---|", *rows, "",
        f"About {pla:.0f} g of PLA. Robot about {total:.0f} g with the phone.",
        f"{width:.0f} wide over the encoder sliders, {length:.0f} long, {HTOP:.0f} tall. {stab}.", ""]), encoding="utf-8")

    meshes = {n: C.tessellate(p) for n, p in parts.items()}
    meshes.update({n: C.tessellate(p) for n, p in screen_art().items()})
    views = (((-0.75, 1.5, 0.42), "front left"), ((-1.0, 0.12, 0.1), "left side"),
             ((-0.75, -1.5, 0.6), "back left"), ((0.0001, 1.0, 0.06), "front"))
    fig, axes = plt.subplots(2, 2, figsize=(15, 15), facecolor="#f4f1ea")
    for ax, (eye, title) in zip(axes.flat, views):
        C.draw(ax, meshes, eye, COL)
        ax.set_title(title, fontsize=16)
    fig.tight_layout()
    save(fig, "sample_robot.png")
    # inside: left half cut away
    keep = box(0, 300, -300, 300, -10, 400)
    shells = ("base floor", "base side R", "base front", "base back", "base beam", "deck", "head front", "head roof",
              "head floor", "head side R", "head frame", "lid bay")
    cut = {n: (C.tessellate(p & keep) if n in shells else meshes[n]) for n, p in parts.items()
           if not n.endswith(" L") and not n.startswith("link L")}
    cut2 = {n: m for n, m in meshes.items() if n not in ("hatch", "head roof")}
    fig, axes = plt.subplots(1, 2, figsize=(18, 9), facecolor="#f4f1ea")
    C.draw(axes[0], cut, (-1, 0.0, 0.0001), COL)
    axes[0].set_title("inside, seen from the left (left half cut away)", fontsize=14)
    C.draw(axes[1], cut2, (0.9, -1.3, 0.8), COL)
    axes[1].set_title("from behind, the roof and the hatch off", fontsize=14)
    fig.tight_layout()
    save(fig, "sample_robot_inside.png")
    print(f"links per side {RT.track.links}; sprocket y {DRIVE[0]:.0f} z {DRIVE[1]:.1f}; idlers y {REAR[0]:.0f}/"
          f"{FRONT[0]:.0f}")
    print(f"robot {total:.0f} g, PLA {pla:.0f} g; {width:.0f} wide, {length:.0f} long, {HTOP:.0f} tall; {stab}")
    for p in problems:
        print("PROBLEM:", p)
    return 1 if problems else 0


def save(fig, name):
    for k in range(10):
        target = OUT / (name if k == 0 else name.replace(".png", f"_{k}.png"))
        try:
            fig.savefig(target, dpi=90, facecolor=fig.get_facecolor())
            print("picture:", target)
            return target
        except OSError:
            continue


if __name__ == "__main__":
    sys.exit(main())
