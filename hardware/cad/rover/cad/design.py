"""WALL-E style rover, all new prints.

A cube body sits between two triangular tank tracks. Each motor slides into a collar in a side wall (the collar
size that fitted on the balancer feet) and turns the top sprocket; two idlers at the bottom turn on M3x20 screws.
The phone lies sideways in a two-eye head on a neck: the screen shows through the two eye windows, and the selfie
camera looks out of a slot at the left end. Each side wall has an empty shoulder pad (4 insert holes on a 30 mm
square and a 10 mm cable hole) for arms later.

Axes: X = right, Y = forward, Z = up, ground at z = 0. Sided parts are built for the right and mirrored.
"""
import math
from dataclasses import dataclass, field

from build123d import (Align, Box, Cone, Cylinder, Rectangle, Face, Part, Plane, Pos, RectangleRounded, Rot, Circle, Text, Vector,
                       Wire, extrude)


# ---------------------------------------------------------------- sizes
@dataclass
class Motor:                                     # TGA25-370
    d: float = 25.0
    length: float = 57.0                         # MEASURE  gearbox face to the back of the can
    tail: float = 6.0
    boss_d: float = 7.0                          # MEASURE  round bushing around the shaft
    boss_h: float = 2.5                          # MEASURE
    shaft_d: float = 4.0                         # printed caliper read 3.5 (about 0.5 low); the 4.1 hole was too tight
    shaft_flat: float = 3.5                      # across the D; printed caliper read 3.0
    shaft_len: float = 8.0                       # MEASURE  from the gearbox face
    mass: float = 90.0


@dataclass
class Fit:
    """Tested on the A1 Mini (2026-11-28): the balancer foot's motor collar (25.2 for the 25 mm can) fitted
    perfectly; its wheel bore (4.1 round, 3.6 across the flat) was just too tight and needed 0.2 mm more."""
    shaft: float = 0.15                          # per side: 4.3 round, 3.8 across the flat
    collar: float = 0.1                          # per side on the motor can
    slide: float = 0.3                           # per side, the phone in the head
    gauge: tuple = (0.05, 0.10, 0.15, 0.20, 0.25, 0.30)


@dataclass
class Screws:
    clear_d: float = 3.4
    head_d: float = 7.0
    head_h: float = 3.2
    cbore_d: float = 7.6
    insert_d: float = 4.1
    insert_depth: float = 5.5


@dataclass
class Track:
    pitch: float = 10.0                          # pin to pin
    teeth: int = 10                              # sprocket and idlers are the same wheel
    links: int = 36                              # per side; print 37 for a spare
    slack: float = 1.0                           # the path is this much shorter than the chain
    drive_z: float = 58.0                        # sprocket (motor) axis height; sets the triangle
    width: float = 16.0
    plate_t: float = 2.5                         # link plate, ground side
    knuckle_d: float = 5.0
    lift: float = 0.3                            # knuckle bottom above the plate, clear of the next link
    end_gap: float = 0.25
    centre_knuckle: float = 8.4
    knuckle_gap: float = 0.4
    pin_tight: float = 2.0                       # outer knuckles grip the 1.75 filament pin (prints ~1.85)
    pin_free: float = 2.4                        # middle knuckle turns on it
    window: tuple = (6.0, 4.0)                   # across, along: the sprocket tooth goes in here
    tooth: tuple = (5.0, 3.0, 2.0)               # across, base, tip
    tooth_short: float = 0.9
    rim_w: float = 12.0
    hub_r: float = 7.0
    idler_bore: float = 3.6                      # turns on an M3x20 screw
    gap: float = 1.0                             # side wall to the track


@dataclass
class Body:
    w: float = 172.0                             # outside; the breadboard (165) lies across inside
    d: float = 130.0
    z0: float = 16.0                             # ground clearance between the tracks
    h: float = 168.0                             # tall enough for the phone standing inside (130 with it in the head)
    wall: float = 1.8
    floor: float = 2.0
    collar_len: float = 12.0
    collar_wall: float = 4.0
    ledge: float = 4.0
    bb_z: float = 78.0                           # breadboard bottom, above the motor collars
    bb_y: float = -27.5                          # breadboard back edge: centred, where the side walls are straight
    boss_r: float = 4.0
    boss_len: float = 10.0
    rear_hole: tuple = (36.0, 14.0)
    lid_t: float = 2.4
    arm_z: float = 130.0                         # shoulder pad centre, for arms later
    arm_y: float = 0.0
    arm_square: float = 30.0
    arm_hole: float = 10.0


@dataclass
class Head:
    eye_w: float = 78.0                          # each eye; the two overlap 4 mm in the middle
    eye_h: float = 92.0
    eye_cx: float = 37.0
    corner: float = 14.0
    wall: float = 2.4
    bezel: float = 2.0
    window_d: float = 56.0
    window_cx: float = 33.0
    back_depth: float = 12.0                     # the back cup makes the eyes look deep
    back_t: float = 2.0
    neck_h: float = 40.0
    neck_w: float = 24.0
    neck_t: float = 14.0
    pad_w: float = 50.0
    front_inset: float = 5.0                     # head front behind the body front
    screw_x: float = 14.0                        # neck screws
    boss_x: float = 45.0                         # back-cup screws


@dataclass
class Bought:
    battery: tuple = (58.0, 68.0, 20.0)          # MEASURE
    battery_mass: float = 130.0
    breadboard: tuple = (165.0, 55.0, 8.5)
    breadboard_mass: float = 90.0
    above_board: float = 15.0
    phone: tuple = (139.2, 8.7, 70.0)            # Redmi 4 lying sideways: length, thickness, width
    phone_mass: float = 150.0
    usb_plug: tuple = (8.0, 11.0, 18.0)          # MEASURE  micro-USB overmold: thickness, width, length
    plug_room: float = 25.0                      # under the standing phone: the plug and its cable bend


@dataclass
class Character:
    """Soft shapes that still print without supports: round corners seen from above, 45 deg bevels."""
    corner: float = 40.0                         # plan-view corner radius of the body
    bevel: float = 6.0                           # round the bottom edge
    cap_t: float = 3.0                           # lid: a plate, then a 45 deg puffy top
    cap_rise: float = 8.0
    bezel_w: float = 4.0                         # raised frame round the face (the phone screen)
    bezel_h: float = 1.6
    shoulder_r: float = 22.0                     # round shoulder discs: the arm pads
    shoulder_h: float = 3.0
    antenna: tuple = (3.0, 14.0, 6.0)            # stem radius, stem height, tip radius
    fin_t: float = 6.0                           # idler fins below the round corners


@dataclass
class Rover:
    motor: Motor = field(default_factory=Motor)
    fit: Fit = field(default_factory=Fit)
    screws: Screws = field(default_factory=Screws)
    track: Track = field(default_factory=Track)
    body: Body = field(default_factory=Body)
    head: Head = field(default_factory=Head)
    bought: Bought = field(default_factory=Bought)
    character: Character = field(default_factory=Character)
    style: str = "character"                     # "character" or "box"
    phone_in: str = "chest"                      # "chest": upright behind a front window; "head": sideways in the eyes
    eyes: bool = False                           # printed eyes on a neck; not needed when the phone's camera sees

    @property
    def has_head(self) -> bool:
        return self.eyes or self.phone_in == "head"
    pla: float = 1.24
    fill: float = 0.5
    bed: float = 179.0


DEFAULT = Rover()


# ---------------------------------------------------------------- shapes
def box(x0, x1, y0, y1, z0, z1) -> Part:
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def rod_x(r, x0, x1, y=0.0, z=0.0) -> Part:
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, abs(x1 - x0))


def rod_y(r, y0, y1, x=0.0, z=0.0) -> Part:
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(r, abs(y1 - y0))


def rod_z(r, z0, z1, x=0.0, y=0.0) -> Part:
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, abs(z1 - z0))


def d_hole(R: Rover, fit: float, z0: float, z1: float) -> Part:
    """D-shaft hole along Z, flat facing -Y."""
    M = R.motor
    r = M.shaft_d / 2 + fit
    flat = M.shaft_flat - M.shaft_d / 2 + fit
    return rod_z(r, z0, z1) & box(-r - 1, r + 1, -flat, r + 1, z0 - 1, z1 + 1)


def teardrop_x(r, x0, x1, y, z) -> Part:
    """Round hole along X with a 45 deg point on top, so a hole in a wall prints without sagging."""
    k = r / math.sqrt(2)
    pts = [Vector(x0, y - k, z + k), Vector(x0, y, z + r * math.sqrt(2)), Vector(x0, y + k, z + k), Vector(x0, y, z)]
    return rod_x(r, x0, x1, y, z) + extrude(Face(Wire.make_polygon(pts, close=True)), x1 - x0, dir=(1, 0, 0))


# ---------------------------------------------------------------- derived
def side_out(R: Rover) -> float:
    return R.body.w / 2


def side_in(R: Rover) -> float:
    return R.body.w / 2 - R.body.wall


def front_out(R: Rover) -> float:
    return R.body.d / 2


def top(R: Rover) -> float:
    return R.body.z0 + R.body.h


def floor_top(R: Rover) -> float:
    return R.body.z0 + R.body.floor


def r_pitch(R: Rover) -> float:
    T = R.track
    return T.pitch / (2 * math.sin(math.pi / T.teeth))


def pin_h(R: Rover) -> float:
    T = R.track
    return T.plate_t + T.knuckle_d / 2 + T.lift


def track_x(R: Rover) -> float:
    return side_out(R) + R.track.gap + R.track.width / 2


def wheel_out(R: Rover) -> float:
    return track_x(R) + R.track.rim_w / 2


def hub_in(R: Rover) -> float:
    return side_out(R) + 0.5


def collar_bore(R: Rover) -> float:
    return R.motor.d + 2 * R.fit.collar


def _path_len(R: Rover, y: float) -> float:
    zi = r_pitch(R) + pin_h(R)
    return 2 * y + 2 * math.hypot(y, R.track.drive_z - zi) + 2 * math.pi * r_pitch(R)


def centres(R: Rover) -> list:
    """Rear idler, front idler, sprocket (y, z): counter-clockwise seen from the right."""
    T = R.track
    want = T.links * T.pitch - T.slack
    lo, hi = 5.0, 300.0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if _path_len(R, mid) < want else (lo, mid)
    zi = r_pitch(R) + pin_h(R)
    return [(-lo, zi), (lo, zi), (0.0, T.drive_z)]


def _unit(b, a):
    dy, dz = b[0] - a[0], b[1] - a[1]
    ln = math.hypot(dy, dz)
    return dy / ln, dz / ln


def path_points(R: Rover, n: int) -> list:
    """n points evenly along the pitch line (y, z), starting under the rear idler."""
    C = centres(R)
    rp = r_pitch(R)
    segs = []
    for i in range(3):
        a, b, c = C[i], C[(i + 1) % 3], C[(i + 2) % 3]
        d = _unit(b, a)
        nrm = (d[1], -d[0])
        segs.append(("line", (a[0] + rp * nrm[0], a[1] + rp * nrm[1]), (b[0] + rp * nrm[0], b[1] + rp * nrm[1])))
        d2 = _unit(c, b)
        t0, t1 = math.atan2(nrm[1], nrm[0]), math.atan2(-d2[0], d2[1])
        segs.append(("arc", b, t0, (t1 - t0) % (2 * math.pi)))
    lens = [math.dist(s[1], s[2]) if s[0] == "line" else rp * s[3] for s in segs]
    total = sum(lens)
    out = []
    for k in range(n):
        s = k * total / n
        for seg, ln in zip(segs, lens):
            if s <= ln:
                break
            s -= ln
        if seg[0] == "line":
            f = s / ln
            out.append((seg[1][0] + f * (seg[2][0] - seg[1][0]), seg[1][1] + f * (seg[2][1] - seg[1][1])))
        else:
            t = seg[2] + s / rp
            out.append((seg[1][0] + rp * math.cos(t), seg[1][1] + rp * math.sin(t)))
    return out


def link_frame(R: Rover, p0, p1, sx: int) -> Plane:
    d = _unit(p1, p0)
    n = (d[1], -d[0])
    mid = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2)
    h = pin_h(R)
    return Plane(origin=(sx * track_x(R), mid[0] + n[0] * h, mid[1] + n[1] * h), x_dir=(1, 0, 0),
                 z_dir=(0, -n[0], -n[1]))


def lid_screws(R: Rover) -> list:
    if R.style == "character":                   # in the round corners, 1 mm into the wall
        C, B = R.character, R.body
        cx, cy = B.w / 2 - C.corner, B.d / 2 - C.corner
        dist = (C.corner - B.wall) - (B.boss_r - 1.0)
        k = dist / math.sqrt(2)
        return [(sx * (cx + k), sy * (cy + k)) for sx in (-1, 1) for sy in (-1, 1)]
    k = R.body.boss_r - 1.0
    x, y = side_in(R) - k, front_out(R) - R.body.wall - k
    return [(sx * x, sy * y) for sx in (-1, 1) for sy in (-1, 1)]


def battery_box(R: Rover) -> tuple:
    bx, by, bz = R.bought.battery
    return (-bx / 2, bx / 2, -by / 2, by / 2, floor_top(R), floor_top(R) + bz)


def breadboard_box(R: Rover) -> tuple:
    bw, bd, bh = R.bought.breadboard
    B = R.body
    return (-bw / 2, bw / 2, B.bb_y, B.bb_y + bd, B.bb_z, B.bb_z + bh)


def head_y(R: Rover) -> tuple:
    """Front face, back of the shell, back of the cup."""
    H = R.head
    yf = front_out(R) - H.front_inset
    ys = yf - H.bezel - R.bought.phone[1] - 2 * R.fit.slide
    return yf, ys, ys - H.back_depth


def neck_y(R: Rover) -> float:
    yf, ys, _ = head_y(R)
    return (yf - R.head.bezel + ys) / 2


def neck_top(R: Rover) -> float:
    return top(R) + R.body.lid_t + R.head.neck_h


def head_zc(R: Rover) -> float:
    return neck_top(R) + R.head.eye_h / 2


def phone_box(R: Rover) -> tuple:
    L, t, w = R.bought.phone
    s = R.fit.slide
    if R.phone_in == "chest":
        yf = front_out(R) - R.body.wall - s
        zb = floor_top(R) + R.bought.plug_room
        return (-w / 2, w / 2, yf - t, yf, zb, zb + L)
    yf, ys, _ = head_y(R)
    x1 = R.head.eye_cx + R.head.eye_w / 2 - R.head.wall - 4.3          # pushed to the USB end by the ribs
    zc = head_zc(R)
    return (x1 - L, x1, ys + s, ys + s + t, zc - w / 2, zc + w / 2)


# ---------------------------------------------------------------- body
def _plan(R: Rover, inset: float = 0.0):
    C, B = R.character, R.body
    return RectangleRounded(B.w - 2 * inset, B.d - 2 * inset, max(C.corner - inset, 0.5))


def _character_shell(R: Rover) -> Part:
    """Round-cornered tub with a 45 deg bevel round the bottom edge."""
    C, B = R.character, R.body
    z0, zt, cb = B.z0, top(R), C.bevel
    outer = (Pos(0, 0, z0) * extrude(_plan(R, cb), cb, taper=-45)
             + Pos(0, 0, z0 + cb - 0.01) * extrude(_plan(R), zt - z0 - cb + 0.01))
    lo = floor_top(R)
    inner = (Pos(0, 0, lo) * extrude(_plan(R, B.wall + cb - B.floor), cb - B.floor, taper=-45)
             + Pos(0, 0, z0 + cb - 0.01) * extrude(_plan(R, B.wall), zt - z0 - cb + 1))
    return outer - inner


def make_body(R: Rover = DEFAULT) -> Part:
    B, S, T = R.body, R.screws, R.track
    so, si, fo = side_out(R), side_in(R), front_out(R)
    fi = fo - B.wall
    z0, zt = B.z0, top(R)
    char = R.style == "character"
    if char:
        part = _character_shell(R)
    else:
        part = box(-so, so, -fo, fo, z0, zt) - box(-si, si, -fi, fi, floor_top(R), zt + 1)

    rear, front, drive = centres(R)
    dy, dz = drive
    cr = collar_bore(R) / 2 + B.collar_wall
    lug_bot = dz - cr - 7.5
    for sx in (-1, 1):
        cx0, cx1 = sx * (so - B.collar_len), sx * so
        part += rod_x(cr, cx0, cx1, dy, dz) + box(cx0, cx1, dy - 8, dy + 8, lug_bot, dz)
        # breadboard ledge, 45 deg underside
        _, _, by0, by1, bz0, _ = breadboard_box(R)
        xi, xw = sx * (si - B.ledge), sx * (si + 0.1)
        tri = Face(Wire.make_polygon([Vector(xw, by0, bz0), Vector(xi, by0, bz0), Vector(xw, by0, bz0 - B.ledge - 0.1)],
                                     close=True))
        part += extrude(tri, by1 - by0, dir=(0, 1, 0))
        # idlers: bosses inside the wall, or fins in the wall's plane where the round corners curve away
        for y, z in (rear, front):
            if char:
                ft = R.character.fin_t
                y_in = math.copysign(B.d / 2 - R.character.corner - 6, y)
                part += box(sx * (so - ft), sx * so, y_in, y, B.z0, z + 6) + rod_x(8.0, sx * (so - ft), sx * so, y, z)
            else:
                part += rod_x(4.5, sx * (si + 0.1), sx * (si - 4.0), y, z)
        if char:                                                # shoulder disc on the outside
            part += rod_x(R.character.shoulder_r, sx * (so - 0.5), sx * (so + R.character.shoulder_h), B.arm_y,
                          B.arm_z)
        # shoulder pad for arms later: 4 insert bosses inside
        for py in (-B.arm_square / 2, B.arm_square / 2):
            for pz in (-B.arm_square / 2, B.arm_square / 2):
                part += rod_x(4.0, sx * (si + 0.1), sx * (si - 4.0), B.arm_y + py, B.arm_z + pz)
    for x, y in lid_screws(R):
        zb = zt - B.boss_len
        part += rod_z(B.boss_r, zb, zt, x, y)
        part += Pos(x, y, zb) * Cone(0.01, B.boss_r, B.boss_r, align=(Align.CENTER, Align.CENTER, Align.MAX))
        part -= rod_z(S.insert_d / 2, zt - S.insert_depth, zt + 1, x, y)
    # front decoration, raised 1.2 mm: a door frame (round the phone window when the phone is in the chest)
    # and a three-bar meter at the top left
    fy = fo
    chest = R.phone_in == "chest"
    if chest:
        px0, px1, py0, py1, pz0, pz1 = phone_box(R)
        door = (px0 - 1, px1 + 1, pz0 - 1, pz1 + 1, 4.0)
        meter = (44, 78, zt - 26, zt - 6)
    else:
        door = (-55, 55, 32, 112, 3.0)
        meter = (30, 70, 120, 141)
    frames = [door, meter + (2.0,)]
    if char and chest:                                          # just a soft bezel round the face
        cw, ch = R.character.bezel_w, R.character.bezel_h
        bez = (RectangleRounded(px1 - px0 - 6 + 2 * cw, pz1 - pz0 - 6 + 2 * cw, 8.0)
               - RectangleRounded(px1 - px0 - 6, pz1 - pz0 - 6, 5.0))
        part += Pos(0, fy - 0.1, (pz0 + pz1) / 2) * Rot(-90, 0, 0) * extrude(bez, ch + 0.1)
        frames = []
    for x0, x1, z0_, z1_, wdt in frames:
        part += box(x0, x1, fy - 0.1, fy + 1.2, z0_, z1_) - box(x0 + wdt, x1 - wdt, fy - 1, fy + 2, z0_ + wdt, z1_ - wdt)
    for k in range(3 if frames else 0):
        part += box(meter[0] + 5, meter[1] - 5, fy - 0.1, fy + 1.2, meter[2] + 4 + k * 5.5, meter[2] + 7 + k * 5.5)
    if chest:
        s = R.fit.slide
        yb = py0 - s - 4.0                                      # back ribs this far behind the phone
        for sx in (-1, 1):
            xa, xb = sx * (px1 + s), sx * (px1 + s + 3.0)
            part += box(xa, xb, yb, fi + 0.1, pz0, zt)                          # side rail
            part += box(sx * (px1 - 5.0), xa, yb, py0 - s, pz0, zt)            # back rib
            xl0, xl1 = sx * 20.0, sx * (px1 + s + 3.0)
            drop = abs(xl1 - xl0)                                              # ledge, 45 deg underside
            part += extrude(Face(Wire.make_polygon([Vector(xl0, yb, pz0), Vector(xl1, yb, pz0),
                                                    Vector(xl1, yb, pz0 - drop)], close=True)), fi + 0.1 - yb,
                            dir=(0, 1, 0))

    for sx in (-1, 1):
        x_in, x_out = sx * (so - B.collar_len - 1), sx * (so + 1)
        part -= teardrop_x(collar_bore(R) / 2, min(x_in, x_out), max(x_in, x_out), dy, dz)
        part -= box(x_in, x_out, dy - 1, dy + 1, lug_bot - 1, dz)
        lx, lz = sx * (so - B.collar_len / 2), lug_bot + 4
        part -= rod_y(S.insert_d / 2, dy - 9, dy - 8 + S.insert_depth, lx, lz)
        part -= rod_y(S.clear_d / 2, dy - 2.3, dy + 9, lx, lz)
        for y, z in (rear, front):
            part -= rod_x(S.insert_d / 2, sx * (so - S.insert_depth), sx * (so + 1), y, z)
            part -= rod_x(S.clear_d / 2, sx * (so - 7.0), sx * (so - S.insert_depth + 0.1), y, z)
        for py in (-B.arm_square / 2, B.arm_square / 2):
            for pz in (-B.arm_square / 2, B.arm_square / 2):
                face = so + (R.character.shoulder_h if char else 0.0)
                part -= rod_x(S.insert_d / 2, sx * (face - S.insert_depth), sx * (face + 1), B.arm_y + py,
                              B.arm_z + pz)
        part -= rod_x(B.arm_hole / 2, sx * (si - 1), sx * (so + R.character.shoulder_h + 1), B.arm_y, B.arm_z)
    w, h = B.rear_hole
    part -= box(-w / 2, w / 2, -fo - 1, -fi + 1, floor_top(R) + 3, floor_top(R) + 3 + h)
    if chest:                                                   # phone window, 3 mm lip all round
        win = RectangleRounded(px1 - px0 - 6, pz1 - pz0 - 6, 5.0)
        part -= Pos(0, fo + 2, (pz0 + pz1) / 2) * Rot(90, 0, 0) * extrude(win, B.wall + 4)
    return part


def make_lid(R: Rover = DEFAULT) -> Part:
    """Flat lid; with a head, it carries the neck, which flares out at 45 deg to the head pad (no supports)."""
    B, H, S = R.body, R.head, R.screws
    so, fo = side_out(R), front_out(R)
    z0, z1 = top(R), top(R) + B.lid_t
    part = box(-so, so, -fo, fo, z0, z1)
    if R.style == "character" and not R.has_head:              # puffy cap with a little antenna
        C = R.character
        z1 = z0 + C.cap_t
        part = Pos(0, 0, z0) * extrude(_plan(R), C.cap_t) + Pos(0, 0, z1 - 0.01) * extrude(_plan(R), C.cap_rise,
                                                                                            taper=45)
        zt = z1 + C.cap_rise
        sr, sh, tr = C.antenna
        ay = -15.0
        part += rod_z(sr, zt - 0.1, zt + sh, 0, ay)
        part += Pos(0, ay, zt + sh - 0.1) * Cone(sr, tr, tr - sr, align=(Align.CENTER, Align.CENTER, Align.MIN))
        part += rod_z(tr, zt + sh + tr - sr - 0.2, zt + sh + tr - sr + 3, 0, ay)
        for x, y in lid_screws(R):
            part -= rod_z(S.clear_d / 2, z0 - 1, zt + 1, x, y)
            part -= rod_z(S.cbore_d / 2, z0 + 2.4, zt + 1, x, y)
        return part
    if not R.has_head:
        for x, y in lid_screws(R):
            part -= rod_z(S.clear_d / 2, z0 - 1, z1 + 1, x, y)
        return part
    ny, nt = neck_y(R), neck_top(R)
    c, p = H.neck_w / 2, H.pad_w / 2
    flare = p - c
    prof = [Vector(-c, ny - H.neck_t / 2, z1 - 0.1), Vector(c, ny - H.neck_t / 2, z1 - 0.1),
            Vector(c, ny - H.neck_t / 2, nt - flare), Vector(p, ny - H.neck_t / 2, nt),
            Vector(-p, ny - H.neck_t / 2, nt), Vector(-c, ny - H.neck_t / 2, nt - flare)]
    part += extrude(Face(Wire.make_polygon(prof, close=True)), H.neck_t, dir=(0, 1, 0))
    for sx in (-1, 1):
        part -= rod_z(S.insert_d / 2, nt - S.insert_depth, nt + 1, sx * H.screw_x, ny)
    for x, y in lid_screws(R):
        part -= rod_z(S.clear_d / 2, z0 - 1, z1 + 1, x, y)
    if R.phone_in == "head":
        part -= box(52, 70, ny - 12, ny - 2, z0 - 1, z1 + 1)    # phone cable
    return part


# ---------------------------------------------------------------- head
def _eyes(R: Rover, inset: float = 0.0):
    H = R.head
    w, h, r = H.eye_w - 2 * inset, H.eye_h - 2 * inset, H.corner - inset
    eyes = Pos(-H.eye_cx, 0) * RectangleRounded(w, h, r) + Pos(H.eye_cx, 0) * RectangleRounded(w, h, r)
    if inset:                                    # join the two cavities so the phone fits across the middle
        eyes += Rectangle(40, R.bought.phone[2] + 2 * R.fit.slide + 1.0)
    return eyes


def _place_head(R: Rover, part: Part, y_front: float) -> Part:
    """A sketch extruded along +Z (local), turned so local Z points backwards (-Y) from y_front."""
    return Pos(0, y_front, head_zc(R)) * Rot(90, 0, 0) * part


def boss_points(R: Rover) -> list:
    H = R.head
    vz = H.eye_h / 2 - H.wall - 4.0
    return [(sx * H.boss_x, sz * vz) for sx in (-1, 1) for sz in (-1, 1)]


def make_head(R: Rover = DEFAULT) -> Part:
    """Eye shell: front bezel with two round windows, open at the back. Prints front face down."""
    H, S = R.head, R.screws
    yf, ys, _ = head_y(R)
    depth = yf - ys
    shell = extrude(_eyes(R), depth) - Pos(0, 0, H.bezel) * extrude(_eyes(R, H.wall), depth)
    zc = head_zc(R)
    phone = R.phone_in == "head"
    for sx in (-1, 1):
        if phone:
            shell -= Pos(sx * H.window_cx, 0, -1) * extrude(Circle(H.window_d / 2), H.bezel + 2)
        else:                                                   # lens: a shallow ring and a pupil hole
            shell -= Pos(sx * H.window_cx, 0, -1) * extrude(Circle(H.window_d / 2), 1.0 + 1)
            shell -= Pos(sx * H.window_cx, 0, -1) * extrude(Circle(11.0), H.bezel + 2)
    if phone:
        shell -= Pos(-63, 0, -1) * extrude(RectangleRounded(10, 44, 4), H.bezel + 2)    # selfie camera
        px0, px1, _, _, pz0, pz1 = phone_box(R)
        shell += box(-H.eye_cx - H.eye_w / 2 + H.wall - 0.1, px0 - R.fit.slide, -10, 10, H.bezel - 0.1, depth)  # ribs
    for x, v in boss_points(R):
        shell += Pos(x, v, H.bezel - 0.1) * Cylinder(4.0, depth - H.bezel + 0.1, align=(Align.CENTER, Align.CENTER,
                                                                                          Align.MIN))
        shell -= Pos(x, v, depth - S.insert_depth - 3.0) * Cylinder(S.insert_d / 2, S.insert_depth + 4,
                                                                    align=(Align.CENTER, Align.CENTER, Align.MIN))
    part = _place_head(R, shell, yf)
    xe = H.eye_cx + H.eye_w / 2
    if phone:
        part -= box(xe - H.wall - 1, xe + 1, ys - 1, yf - H.bezel + 0.01, zc - 7, zc + 7)  # USB plug out of the end
    zb = zc - H.eye_h / 2
    for sx in (-1, 1):
        part -= rod_z(S.clear_d / 2, zb - 1, zb + H.wall + 1, sx * H.screw_x, neck_y(R))
    return part


def make_head_back(R: Rover = DEFAULT) -> Part:
    """Back cup of the eyes. Prints back face down. 4 x M3x20 through its posts into the shell."""
    H, S = R.head, R.screws
    _, ys, yb = head_y(R)
    cup = extrude(_eyes(R), H.back_depth) - Pos(0, 0, -1) * extrude(_eyes(R, H.wall), H.back_depth - H.back_t + 1)
    for x, v in boss_points(R):
        cup += Pos(x, v, 0) * Cylinder(4.0, H.back_depth, align=(Align.CENTER, Align.CENTER, Align.MIN))
        cup -= Pos(x, v, -1) * Cylinder(S.clear_d / 2, H.back_depth + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return _place_head(R, cup, ys)


# ---------------------------------------------------------------- track parts
def _wheel(R: Rover, bore: Part, counterbore: float = 0.0) -> Part:
    """Lying on the bed: outer face at z = 0, hub up. 10 teeth that sit in the link windows."""
    T = R.track
    rp = r_pitch(R)
    rim_r = rp - T.knuckle_d / 2 - 0.3
    tip_r = rp * math.cos(math.pi / T.teeth) + pin_h(R) - T.tooth_short
    across, base, tip = T.tooth
    hub_len = wheel_out(R) - hub_in(R)
    part = rod_z(rim_r, 0, T.rim_w) + rod_z(T.hub_r, 0, hub_len)
    tooth = extrude(Face(Wire.make_polygon([Vector(-base / 2, rim_r - 0.3), Vector(base / 2, rim_r - 0.3),
                                            Vector(tip / 2, tip_r), Vector(-tip / 2, tip_r)], close=True)), across)
    tooth = Pos(0, 0, T.rim_w / 2 - across / 2) * tooth
    for k in range(T.teeth):
        part += Rot(0, 0, k * 360 / T.teeth) * tooth
    part -= bore
    if counterbore:
        part -= rod_z(R.motor.boss_d / 2 + 0.8, hub_len - counterbore, hub_len + 1)
    for k in range(5):
        part -= Rot(0, 0, 36 + k * 72) * rod_z(2.0, -1, T.rim_w + 1, 10.2, 0)
    return part


def make_sprocket(R: Rover = DEFAULT) -> Part:
    hub_len = wheel_out(R) - hub_in(R)
    cb = (side_out(R) + R.motor.boss_h + 0.5) - hub_in(R)
    return _wheel(R, d_hole(R, R.fit.shaft, -1, hub_len + 1), cb)


def make_idler(R: Rover = DEFAULT) -> Part:
    hub_len = wheel_out(R) - hub_in(R)
    return _wheel(R, rod_z(R.track.idler_bore / 2, -1, hub_len + 1))


def make_link(R: Rover = DEFAULT) -> Part:
    """Lying on the bed: ground face at z = 0, knuckles up, pins along X at y = +-pitch/2."""
    T = R.track
    hp, hw = T.pitch / 2, T.width / 2
    ph = pin_h(R)
    kr = T.knuckle_d / 2
    c = T.centre_knuckle / 2
    a = c + T.knuckle_gap
    part = box(-hw, hw, -hp + T.end_gap, hp - T.end_gap, 0, T.plate_t)
    for x0, x1 in ((-hw, -a), (a, hw)):
        part += rod_x(kr, x0, x1, hp, ph) + box(x0, x1, hp - kr, hp - T.end_gap, T.plate_t - 0.01, ph)
    part += rod_x(kr, -c, c, -hp, ph) + box(-c, c, -hp + T.end_gap, -hp + kr, T.plate_t - 0.01, ph)
    wx, wy = T.window
    part -= box(-wx / 2, wx / 2, -wy / 2, wy / 2, -1, ph)
    part -= rod_x(T.pin_tight / 2, -hw - 1, hw + 1, hp, ph)
    part -= rod_x(T.pin_free / 2, -c - 1, c + 1, -hp, ph)
    return part


def make_link_plate(R: Rover = DEFAULT, n: int = 37, cols: int = 8) -> Part:
    link = make_link(R)
    T = R.track
    sx, sy = T.width + 4, T.pitch + T.knuckle_d / 2 + 4
    out = None
    for i in range(n):
        p = Pos((i % cols) * sx, (i // cols) * sy, 0) * link
        out = p if out is None else out + p
    return out


def make_test_kit(R: Rover = DEFAULT) -> Part:
    """About 25 minutes: one sprocket, one idler, 8 links. Check them before printing the rest."""
    return (Pos(-24, 0, 0) * make_sprocket(R) + Pos(24, 0, 0) * make_idler(R)
            + Pos(-30, 30, 0) * make_link_plate(R, n=8, cols=4))


def make_gauge(R: Rover = DEFAULT) -> Part:
    pitch, t = 11.0, 8.0
    fits = R.fit.gauge
    part = box(0, len(fits) * pitch, -7, 9, 0, t)
    for i, f in enumerate(fits):
        x = (i + 0.5) * pitch
        part -= Pos(x, 3, 0) * d_hole(R, f, -1, t + 1)
        part -= Pos(x, -3.5, t - 0.6) * extrude(Text(f"{round(f * 100):02d}", font_size=4.5,
                                                    align=(Align.CENTER, Align.CENTER)), 1.0)
    return part
