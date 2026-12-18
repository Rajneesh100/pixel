"""Cover: a rounded two-piece shell over the tray, open for the phone, with vents and a rear access opening."""
from build123d import Axis, Part, Vector, fillet

from layout import derived
from params import Robot
from parts.clamp import BASE_HALF_W
from parts.features import F, clearance_hole
from parts.shapes import box_between
from parts.tray import SHELL_MOUNTS, shell_mount_z

TOP_ABOVE_DECK = 26.0
TOP_RADIUS = 14.0
OPENING_Y = 14.0
VENTS = tuple((x, y) for x in (30.0, 42.0, 54.0, 66.0) for y in (24.0, -24.0))
VENT_SIZE = (4.0, 12.0)
REAR_HATCH_CENTRE = (30.0, 150.0)
REAR_HATCH = (30.0, 16.0)
FASTENERS = {"m3x6": 4}


def _rounded(x, y, z0, z1, r_side, r_top):
    b = box_between(-x, x, -y, y, z0, z1)
    b = fillet(b.edges().filter_by(Axis.Z), r_side)
    return fillet(b.edges().group_by(Axis.Z)[-1], r_top)


def make_shell(R: Robot, registry: list = None) -> Part:
    """Right half (x >= 0); the left half is its mirror image."""
    L = R.layout
    d = derived(R)
    g, t = L.shell_gap, L.shell_t
    x_in, y_in = L.tray_w / 2 + g, L.tray_d / 2 + g
    z0, top = d["core_top"] + 0.5, d["deck"] + TOP_ABOVE_DECK
    outer = _rounded(x_in + t, y_in + t, z0, top, L.shell_r, TOP_RADIUS)
    inner = _rounded(x_in, y_in, z0 - 5, top - t, L.shell_r - t, TOP_RADIUS - t)
    part = (outer - inner) & box_between(0, x_in + t + 1, -y_in - t - 1, y_in + t + 1, z0 - 1, top + 1)
    part -= box_between(-1, BASE_HALF_W + 2, -OPENING_Y, OPENING_Y, top - t - 1, top + 1)
    vw, vl = VENT_SIZE
    for x, y in VENTS:
        part -= box_between(x - vw / 2, x + vw / 2, y - vl / 2, y + vl / 2, top - t - 1, top + 1)
    hx, hz = REAR_HATCH_CENTRE
    hw, hh = REAR_HATCH
    part -= box_between(hx - hw / 2, hx + hw / 2, -y_in - t - 1, -y_in + 1, hz - hh / 2, hz + hh / 2)
    zm = shell_mount_z(R)
    for x in SHELL_MOUNTS:
        if x > 0:
            for sy in (1, -1):
                part = clearance_hole(part, Vector(x, sy * (y_in + t), zm), Vector(0, sy, 0), t + 1)
    return part
