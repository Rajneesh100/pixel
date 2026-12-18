"""Phone clamp: base with the OTG plug pocket, two sliding jaws that keep any phone centred, thickness pads."""
from build123d import Part, Vector

from layout import derived
from params import Robot
from parts.features import F, insert_hole
from parts.shapes import box_between, peg
from parts.tray import CLAMP_SCREWS

PHONE_W_RANGE = (64.0, 82.0)
CHANNEL_W = 12.4
CHANNEL_DEPTH = 4.0
PAD_BACK = 0.8
BACK_WALL = 4.0
JAW_D = 20.0
FOOT_T = 3.0
FOOT_LEN = 20.0
C_MIN = PHONE_W_RANGE[0] / 2 + PAD_BACK + F.fit
C_MAX = PHONE_W_RANGE[1] / 2 + PAD_BACK + F.fit
JAW_INSERT_X = C_MAX + 7.0
BASE_HALF_W = C_MAX + FOOT_LEN + 1.0
CHANNEL_D = 7.0
FASTENERS = {"insert": 4, "m3x6": 4}


def channel_x(R: Robot) -> float:
    return R.phone.w / 2 + PAD_BACK + F.fit


def pad_thickness(phone_t: float) -> float:
    return (CHANNEL_W - phone_t - 0.4) / 2


def _plug_bottom(R: Robot) -> float:
    return derived(R)["phone_z0"] - R.layout.otg_plug[2]


def channel_z(R: Robot) -> float:
    return _plug_bottom(R) + CHANNEL_D / 2


def make_base(R: Robot, registry: list = None) -> Part:
    reg = [] if registry is None else registry
    L = R.layout
    d = derived(R)
    z0, z1, hd = d["deck"], d["phone_z0"], L.clamp_d / 2
    pw, pt, _ = L.otg_plug
    plug_bottom = _plug_bottom(R)
    part = box_between(-BASE_HALF_W, BASE_HALF_W, -hd, hd, z0, z1)
    part -= box_between(-pw / 2 - F.fit, pw / 2 + F.fit, -pt / 2 - F.fit, pt / 2 + F.fit, plug_bottom - F.fit, z1 + 1)
    part -= peg(Vector(0, 0.5, channel_z(R)), Vector(0, -1, 0), CHANNEL_D, hd + 1.5)
    for x, y in CLAMP_SCREWS:
        part = insert_hole(part, Vector(x, y, z0), Vector(0, 0, -1), reg, "clamp to lid")
    for s in (1, -1):
        part = insert_hole(part, Vector(s * JAW_INSERT_X, 0, z1), Vector(0, 0, 1), reg, "jaw")
    return part


def make_jaw(R: Robot, registry: list = None) -> Part:
    """Right jaw, placed for R.phone.w. The left one is its mirror."""
    z0 = derived(R)["phone_z0"]
    c = channel_x(R)
    h = R.phone.grip_height
    part = box_between(c - CHANNEL_DEPTH, c + BACK_WALL, -JAW_D / 2, JAW_D / 2, z0, z0 + h)
    part -= box_between(c - CHANNEL_DEPTH - 1, c, -CHANNEL_W / 2, CHANNEL_W / 2, z0 - 1, z0 + h + 1)
    part += box_between(c, c + FOOT_LEN, -JAW_D / 2, JAW_D / 2, z0, z0 + FOOT_T)
    u0, u1 = JAW_INSERT_X - C_MAX - F.clear_d / 2, JAW_INSERT_X - C_MIN + F.clear_d / 2
    part -= box_between(c + u0, c + u1, -F.clear_d / 2, F.clear_d / 2, z0 - 1, z0 + FOOT_T + 1)
    return part


def make_pads(R: Robot, registry: list = None) -> Part:
    """U-shim for the right jaw's channel, sized for R.phone.t."""
    z0 = derived(R)["phone_z0"]
    c = channel_x(R)
    h = R.phone.grip_height
    s = pad_thickness(R.phone.t)
    y_in = CHANNEL_W / 2 - 0.1
    part = box_between(c - PAD_BACK, c - 0.05, -y_in, y_in, z0 + 1, z0 + h - 1)
    if s > 0.05:
        for sy in (1, -1):
            part += box_between(c - CHANNEL_DEPTH, c - 0.05, sy * y_in, sy * (y_in - s), z0 + 1, z0 + h - 1)
    return part
