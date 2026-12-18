"""Foot block (motor collar, plate, bridge to the links) and the separate encoder arm."""
from build123d import Part, Pos, Rot, Cylinder, Vector

from layout import derived
from params import Robot
from parts.features import F, boss, clearance_hole, insert_hole, pivot_reach
from parts.shapes import box_between, peg

MAGNET_BOSS = 3.0
FASTENERS = {"insert": 8, "m3x20": 4}
SOCKET_X = (59.0, 67.0)
ARM_SCREW = (63.0, 10.0)


def _frame(R: Robot):
    L, P = R.layout, R.parts
    d = derived(R)
    wz = P.wheel_d / 2
    plate_in, plate_out = L.plate_x - L.plate_t / 2, d["plate_out"]
    top = L.foot_z + 6
    return L, P, d, wz, plate_in, plate_out, top


def make_foot(R: Robot, registry: list = None) -> Part:
    reg = [] if registry is None else registry
    L, P, d, wz, plate_in, plate_out, top = _frame(R)
    bore = P.motor_d + 0.2
    collar_r = bore / 2 + 4
    collar_x0 = plate_out - L.motor_collar_len
    bottom = wz - collar_r - 7.5
    bridge_in = L.link_x + L.link_t / 2 + 1.5

    part = box_between(plate_in, plate_out, -16, 16, bottom, top)
    part += Pos((collar_x0 + plate_out) / 2, 0, wz) * Rot(0, 90, 0) * Cylinder(collar_r, L.motor_collar_len)
    part += box_between(collar_x0, plate_out, -8, 8, bottom, wz)
    part += box_between(bridge_in, plate_in + 0.5, -7, 7, L.foot_z - L.pivot_gap - 5, top)
    part += box_between(*SOCKET_X, -6, 16, top - 10, top)
    for z in (L.foot_z, L.foot_z - L.pivot_gap):
        part += boss(Vector(bridge_in - 1.0, 0, z), Vector(-1, 0, 0), 1.5)

    part -= Pos((collar_x0 + plate_out) / 2, 0, wz) * Rot(0, 90, 0) * Cylinder(bore / 2, L.motor_collar_len + 2)
    part -= box_between(collar_x0 - 1, plate_out + 1, -1, 1, bottom - 1, wz)
    lug_x, lug_z = (collar_x0 + plate_out) / 2, bottom + 4
    part = insert_hole(part, Vector(lug_x, -8, lug_z), Vector(0, -1, 0), reg, "motor collar")
    part = clearance_hole(part, Vector(lug_x, 8, lug_z), Vector(0, 1, 0), 8 + 2.5 - 0.2)
    for z in (L.foot_z, L.foot_z - L.pivot_gap):
        part = insert_hole(part, Vector(bridge_in - 1.0, 0, z), Vector(-1, 0, 0), reg, "foot pivot", pivot_reach(R))
    part -= box_between(61, 65, -4, 4, top - 4, top + 1)
    part = insert_hole(part, Vector(*ARM_SCREW, top), Vector(0, 0, 1), reg, "encoder arm")
    part = clearance_hole(part, Vector(ARM_SCREW[0], ARM_SCREW[1], top - F.insert_depth), Vector(0, 0, 1), 12.5)
    return part


def make_encoder_arm(R: Robot, registry: list = None) -> Part:
    L, P, d, wz, plate_in, plate_out, top = _frame(R)
    w_out = d["wheel_x"] + P.wheel_w / 2
    sensor_in = w_out + MAGNET_BOSS + 1 + P.as5600[2]
    plate_outer = sensor_in + 3
    bar_top = top + 6
    part = box_between(SOCKET_X[0], plate_outer, -4, 4, top, bar_top)
    part += box_between(*SOCKET_X, -4, 14, top, top + 3)
    part += box_between(61 + F.fit, 65 - F.fit, -4 + F.fit, 4 - F.fit, top - 3.8, top)
    part += box_between(sensor_in, plate_outer, -4, 4, wz - 14, bar_top)
    part += box_between(sensor_in, plate_outer, -14, 14, wz - 14, wz + 14)
    for y in (-L.as5600_hole_pitch / 2, L.as5600_hole_pitch / 2):
        part += peg(Vector(sensor_in + 0.5, y, wz), Vector(-1, 0, 0), 2.8, P.as5600[2] + 1.5)
    part = clearance_hole(part, Vector(*ARM_SCREW, top + 3), Vector(0, 0, 1), 4)
    return part
