"""Electronics tray (breadboard pocket) and its lid (phone clamp mount, USB cable cradle)."""
from build123d import Axis, Part, Vector, fillet

from layout import derived
from params import Robot
from parts.core import lid_bosses
from parts.features import boss, clearance_hole, insert_hole
from parts.shapes import box_between

LEAD_SLOT_W = 20.0
SHELL_MOUNTS = (60.0, -60.0)
CLAMP_SCREWS = ((40.0, 0.0), (-40.0, 0.0))
CABLE_SLOTS = ((14.0, -18.0), (-14.0, -18.0))
USB_C_SLOT = (-60.0, -20.0)
CRADLE_X = (15.0, -15.0)
FASTENERS = {"insert": 8, "m3x6": 8}


def corner_r(R: Robot) -> float:
    """Outer corner radius that follows the cover's inner rounding."""
    L = R.layout
    return L.shell_r - L.shell_t - L.shell_gap


def _round(part, r):
    return fillet(part.edges().filter_by(Axis.Z), r)


def lid_screws(R: Robot):
    y = R.layout.tray_d / 2 - 4.5
    return ((40.0, y), (-40.0, y), (40.0, -y), (-40.0, -y))


def shell_mount_z(R: Robot) -> float:
    d = derived(R)
    return (d["core_top"] + R.layout.tray_floor + d["deck"] - R.layout.lid_t) / 2


def make_tray(R: Robot, registry: list = None) -> Part:
    reg = [] if registry is None else registry
    L, P = R.layout, R.parts
    d = derived(R)
    z0, top = d["core_top"], d["deck"] - L.lid_t
    w, dp, t, fl = L.tray_w, L.tray_d, L.wall, L.tray_floor
    part = _round(box_between(-w / 2, w / 2, -dp / 2, dp / 2, z0, top), corner_r(R))
    part -= _round(box_between(-w / 2 + t, w / 2 - t, -dp / 2 + t, dp / 2 - t, z0 + fl, top + 1), corner_r(R) - t)
    for x, y in lid_screws(R):
        part += boss(Vector(x, y, top), Vector(0, 0, 1), 8.0)
    bw, bd, _ = P.breadboard
    for sx in (1, -1):
        for sy in (1, -1):
            cx, cy = sx * (bw / 2 + 0.25), sy * (bd / 2 + 0.25)
            part += box_between(cx, cx + sx * 1.5, cy - sy * 8, cy + sy * 1.5, z0 + fl, z0 + fl + 1.5)
            part += box_between(cx - sx * 8, cx + sx * 1.5, cy, cy + sy * 1.5, z0 + fl, z0 + fl + 1.5)
    for x, y in lid_screws(R):
        part = insert_hole(part, Vector(x, y, top), Vector(0, 0, 1), reg, "lid screw")
    for x, y in lid_bosses(R):
        part = clearance_hole(part, Vector(x, y, z0 + fl), Vector(0, 0, 1), fl + 1)
    for x, y in CABLE_SLOTS:
        part -= box_between(x - 10, x + 10, y - 4, y + 4, z0 - 1, z0 + fl + 1)
    part -= box_between(-6, 6, -dp / 2 - 1, -dp / 2 + t + 1, z0 + fl, z0 + fl + 8)
    bat_front = L.battery_y + P.battery[1] / 2
    part -= box_between(-LEAD_SLOT_W / 2, LEAD_SLOT_W / 2, bat_front + 1, dp / 2 - t - 0.5, z0 - 1, z0 + fl + 1)
    zm, wall_out = shell_mount_z(R), dp / 2 + L.shell_gap
    for sy in (1, -1):
        for x in SHELL_MOUNTS:
            part += boss(Vector(x, sy * wall_out, zm), Vector(0, sy, 0), L.shell_gap + 1)
            part = insert_hole(part, Vector(x, sy * wall_out, zm), Vector(0, sy, 0), reg, "shell mount")
    return part


def make_lid(R: Robot, registry: list = None) -> Part:
    L = R.layout
    d = derived(R)
    z0, z1 = d["deck"] - L.lid_t, d["deck"]
    w, dp = L.tray_w, L.tray_d
    part = _round(box_between(-w / 2, w / 2, -dp / 2, dp / 2, z0, z1), corner_r(R))
    uw, ut, ul = L.usb_pair
    y0, y1 = -dp / 2 + 6, -dp / 2 + 6 + uw
    for x in CRADLE_X:
        part += box_between(x - 2, x + 2, y0 - 2, y1 + 2, z1, z1 + ut + 2)
        part -= box_between(x - 3, x + 3, y0 - 0.25, y1 + 0.25, z1 + 1 - 0.01, z1 + 1 + ut + 0.25)
    for x, y in lid_screws(R) + CLAMP_SCREWS:
        part = clearance_hole(part, Vector(x, y, z1), Vector(0, 0, 1), L.lid_t + 1)
    sx, sy = USB_C_SLOT
    part -= box_between(sx - 6, sx + 6, sy - 3, sy + 3, z0 - 1, z1 + 1)
    return part
