"""Core: battery box carrying the hip ears, stop pegs, band posts, strut studs and the tray screw inserts.
Its vented floor is a separate plate (make_floor): tabs hook into the back wall, two screws hold the front."""
from build123d import Part, Vector

from layout import derived, stops
from params import Robot
from parts.features import F, boss, clearance_hole, insert_hole, pivot_reach
from parts.shapes import box_between, peg

EAR_Y = (30.0, 75.0)
EAR_Z0 = 64.0
SPARE_BAND_POSTS = ((64.0, 76.0), (58.0, 70.0), (70.0, 70.0))
VENT_W, VENT_PITCH, VENT_RIM = 4.0, 8.0, 6.0
WIRE_HOLE_X, WIRE_HOLE_Y = 20.0, -30.0
TAB_X, TAB_W, TAB_T, TAB_IN = 15.0, 10.0, 1.5, 1.5   # floor tabs into pockets in the back wall
FRONT_SLACK = 2.0                                     # the floor slides back this far to hook its tabs


def lid_bosses(R: Robot):
    L = R.layout
    x, y = L.body_w / 2 - L.wall - 4, L.body_d / 2 - L.wall - 4
    return ((x, y), (-x, y), (x, -y), (-x, -y))


def floor_screws(R: Robot):
    """Front corners, just behind the tray screws so the shortened floor keeps 1.8 mm round each hole."""
    x, y = lid_bosses(R)[0]
    return ((x, y - 1.5), (-x, y - 1.5))
FASTENERS = {"insert": 12, "insert_optional": 2, "m3x20": 6, "m3x20_optional": 2, "m3x6": 2}


def make_core(R: Robot, registry: list = None) -> Part:
    reg = [] if registry is None else registry
    L = R.layout
    d = derived(R)
    z0, z1, w, dp, t = L.body_z0, d["core_top"], L.body_w, L.body_d, L.wall
    hips = ((L.hip_y, L.hip_z), (L.hip_y, L.hip_z - L.pivot_gap))
    ear_face = w / 2 + L.ear_t
    hip_face = ear_face + 1.5

    part = box_between(-w / 2, w / 2, -dp / 2, dp / 2, z0, z1)
    part -= box_between(-w / 2 + t, w / 2 - t, -dp / 2 + t, dp / 2 - t, z0 - 1, z1 + 1)
    for s in (1, -1):
        part += box_between(s * (w / 2 - 0.5), s * ear_face, *EAR_Y, EAR_Z0, z1)
        for y, z in hips:
            part += boss(Vector(s * hip_face, y, z), Vector(s, 0, 0), 2.0)
        for y, z in stops(R).values():
            part += peg(Vector(s * (ear_face - 0.5), y, z), Vector(s, 0, 0), L.stop_peg_d, L.stop_peg_len + 0.5)
        part += boss(Vector(s * (w / 2 + 3), *L.strut_top), Vector(s, 0, 0), 3.5)
    for x, y in lid_bosses(R):
        part += boss(Vector(x, y, z1), Vector(0, 0, 1), L.tray_boss_len)
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        part += box_between(x, sx * (w / 2 - t + 0.5), y, sy * (dp / 2 - t + 0.5), z1 - L.tray_boss_len, z1)
    for x, y in floor_screws(R):
        part += boss(Vector(x, y, z1), Vector(0, 0, 1), z1 - z0 - t)
        part += box_between(x, (1 if x > 0 else -1) * (w / 2 - t + 0.5), y, dp / 2 - t + 0.5, z0 + t, z1)

    for s in (1, -1):
        for y, z in hips:
            part = insert_hole(part, Vector(s * hip_face, y, z), Vector(s, 0, 0), reg, "hip pivot", pivot_reach(R))
        part = insert_hole(part, Vector(s * ear_face, *L.band_post), Vector(s, 0, 0), reg, "band post")
        for y, z in SPARE_BAND_POSTS:
            part = insert_hole(part, Vector(s * ear_face, y, z), Vector(s, 0, 0), reg, "spare band post")
        part = insert_hole(part, Vector(s * (w / 2 + 3), *L.strut_top), Vector(s, 0, 0), reg, "strut stud")
        part -= box_between(s * (w / 2 - t - 1), s * (w / 2 + 1), -5, 5, z1 - 10, z1 - 4)
        part -= box_between(s * TAB_X - TAB_W / 2 - F.fit, s * TAB_X + TAB_W / 2 + F.fit, -dp / 2 + t - TAB_IN - F.fit,
                            -dp / 2 + t + 1, z0 + t - TAB_T - F.fit, z0 + t + F.fit)
    for x, y in lid_bosses(R):
        part = insert_hole(part, Vector(x, y, z1), Vector(0, 0, 1), reg, "tray screw")
    for x, y in floor_screws(R):
        part = insert_hole(part, Vector(x, y, z0 + t), Vector(0, 0, -1), reg, "floor screw")
    part -= box_between(-6, 6, -dp / 2 - 1, -dp / 2 + t + 1, z1 - 8, z1 + 1)
    return part


def make_floor(R: Robot, registry: list = None) -> Part:
    """Vented floor under the battery. Hook its back tabs into the back wall's windows, swing the front up and
    put two M3x6 up into the front corner posts."""
    L = R.layout
    z0, w, dp, t = L.body_z0, L.body_w, L.body_d, L.wall
    x0, y0, y1 = w / 2 - t - F.fit, -dp / 2 + t + F.fit, dp / 2 - t - FRONT_SLACK
    part = box_between(-x0, x0, y0, y1, z0, z0 + t)
    for s in (1, -1):
        part += box_between(s * TAB_X - TAB_W / 2, s * TAB_X + TAB_W / 2, -dp / 2 + t - TAB_IN, y0 + 0.5, z0 + t - TAB_T, z0 + t)
        part -= peg(Vector(s * WIRE_HOLE_X, WIRE_HOLE_Y, z0 - 1), Vector(0, 0, 1), 8, t + 2)
    for x, y in floor_screws(R):
        part = clearance_hole(part, Vector(x, y, z0 + t), Vector(0, 0, 1), t + 1)
    vx = w / 2 - t - VENT_RIM
    y = -dp / 2 + t + VENT_RIM
    while y + VENT_W <= dp / 2 - t - VENT_RIM + 1e-6:
        near_hole = y < WIRE_HOLE_Y + 6 and y + VENT_W > WIRE_HOLE_Y - 6
        near_screw = y + VENT_W > floor_screws(R)[0][1] - 5
        x = WIRE_HOLE_X - 8 if near_hole or near_screw else vx
        part -= box_between(-x, x, y, y + VENT_W, z0 - 1, z0 + t + 1)
        y += VENT_PITCH
    return part
