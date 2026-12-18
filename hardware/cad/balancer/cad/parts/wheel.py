"""Wheel: D-shaft hub with a radial grub screw, spoked web, grooved rim for rubber-band tyres, magnet boss.
The boss holds two 5x2 mm discs side by side, opposite poles up: a diametric field the AS5600 can read.
The boss steps in for its top 1.1 mm to clear the AS5600 board pegs.
Triangular gussets brace the rim's open side and the web's root at the hub against side knocks; they print without supports."""
from build123d import Cylinder, Face, Part, Pos, Rot, Vector, Wire, extrude

from layout import derived
from params import Robot
from parts.features import F, insert_hole
from parts.foot import MAGNET_BOSS
from parts.shapes import box_between

BAND_T = 2.0
ROOT_D = 86.0
LIP = 1.0
GROOVE_W = 14.0
RIM_T = 4.0
WEB_T = 3.0
HUB_R = 9.0
BORE_D = 4.1
FLAT_R = 1.55
BORE_DEPTH = 8.0
GRUB_X = 4.0
GRUB_SEAT_R = 7.5
MAGNET_POCKET = (5.2, 2.2)
MAGNET_PITCH = 5.0
BOSS_R = 6.5
BOSS_TOP = (5.6, 1.1)
GUSSETS = 6
GUSSET_T = 2.5
GUSSET_DEPTH = 14.0
HUB_GUSSET = 8.0
FASTENERS = {"insert": 2, "m3x6": 2}


def _gusset(x_web, x_top, r_rim):
    pts = [Vector(x_web - 0.5, 0, r_rim + 0.5), Vector(x_top, 0, r_rim + 0.5), Vector(x_web - 0.5, 0, r_rim - GUSSET_DEPTH)]
    return extrude(Face(Wire.make_polygon(pts, close=True)), GUSSET_T / 2, both=True)


def _hub_gusset(x_web):
    pts = [Vector(x_web - 0.5, 0, HUB_R - 0.5), Vector(x_web + HUB_GUSSET, 0, HUB_R - 0.5),
           Vector(x_web - 0.5, 0, HUB_R + HUB_GUSSET)]
    return extrude(Face(Wire.make_polygon(pts, close=True)), GUSSET_T / 2, both=True)


def _disc(r, x0, x1, wz):
    return Pos((x0 + x1) / 2, 0, wz) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def make_wheel(R: Robot, registry: list = None) -> Part:
    reg = [] if registry is None else registry
    P = R.parts
    d = derived(R)
    wz = P.wheel_d / 2
    x0, x1 = d["wheel_x"] - P.wheel_w / 2, d["wheel_x"] + P.wheel_w / 2
    r_root = ROOT_D / 2
    r_in = r_root + LIP - RIM_T

    part = _disc(r_root + LIP, x0, x1, wz) - _disc(r_in, x0 - 1, x1 + 1, wz)
    gx = (x0 + x1) / 2
    part -= _disc(r_root + LIP + 1, gx - GROOVE_W / 2, gx + GROOVE_W / 2, wz) - _disc(r_root, x0, x1, wz)
    web = _disc(r_in + 0.5, x0, x0 + WEB_T, 0)
    for i in range(6):
        web -= Rot(i * 60, 0, 0) * Pos(x0 + WEB_T / 2, 0, 25) * Rot(0, 90, 0) * Cylinder(9, WEB_T + 2)
    for i in range(GUSSETS):
        web += Rot(30 + i * 60, 0, 0) * (_gusset(x0 + WEB_T, x1 - 1, r_in) + _hub_gusset(x0 + WEB_T))
    part += Pos(0, 0, wz) * web
    part += _disc(HUB_R, x0, x1, wz)
    face = x1 + MAGNET_BOSS
    part += _disc(BOSS_R, x1 - 0.5, face - BOSS_TOP[1], wz) + _disc(BOSS_TOP[0], face - BOSS_TOP[1] - 0.1, face, wz)

    bore = _disc(BORE_D / 2, x0 - 1, x0 + BORE_DEPTH, wz) & box_between(x0 - 2, x0 + BORE_DEPTH + 1, -3, 3,
                                                                       wz - 3, wz + FLAT_R)
    part -= bore
    px0, px1 = x1 + MAGNET_BOSS - MAGNET_POCKET[1], x1 + MAGNET_BOSS + 1
    r = MAGNET_POCKET[0] / 2
    part -= (_disc(r, px0, px1, wz - MAGNET_PITCH / 2) + _disc(r, px0, px1, wz + MAGNET_PITCH / 2)
             + box_between(px0, px1, -r, r, wz - MAGNET_PITCH / 2, wz + MAGNET_PITCH / 2))
    gx_ = x0 + GRUB_X
    top = r_root + LIP + 1
    part -= Pos(gx_, 0, wz + (GRUB_SEAT_R + top) / 2) * Cylinder(3.5, top - GRUB_SEAT_R)
    part = insert_hole(part, Vector(gx_, 0, wz + GRUB_SEAT_R), Vector(0, 0, 1), reg, "wheel grub")
    return part
