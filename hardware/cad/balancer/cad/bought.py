"""Simple solids for the bought parts, at rest pose. Sided ones are the right-hand copy."""
import math

from build123d import Align, Box, Cone, Cylinder, Part, Plane, Pos, Rot, Vector

from layout import derived
from params import Robot

FOOT_PARTS = ("motor", "motor tail", "motor shaft", "AS5600", "magnets")


def _along_x(d, length, x0, x1, y=0.0, z=0.0) -> Part:
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, length)


def _box(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def sensor_x(R: Robot) -> float:
    d = derived(R)
    return d["wheel_x"] + R.parts.wheel_w / 2 + 3 + 1 + R.parts.as5600[2] / 2


def blocks(R: Robot) -> dict[str, Part]:
    L, P, Ph = R.layout, R.parts, R.phone
    d = derived(R)
    wz = P.wheel_d / 2
    bx, by, bz = P.battery
    bat_z0 = L.body_z0 + L.wall
    out = {
        "battery": _box(-bx / 2, bx / 2, L.battery_y - by / 2, L.battery_y + by / 2, bat_z0, bat_z0 + bz),
        "phone": _box(-Ph.w / 2, Ph.w / 2, -Ph.t / 2, Ph.t / 2, d["phone_z0"], d["phone_z0"] + Ph.h),
        "motor": _along_x(P.motor_d, P.motor_len, d["motor_inner"], d["plate_out"], 0, wz),
        "motor tail": _along_x(10, P.motor_tail, d["motor_inner"] - P.motor_tail, d["motor_inner"], 0, wz),
        "motor shaft": _along_x(4, P.shaft_len, d["plate_out"], d["plate_out"] + P.shaft_len, 0, wz)
        & _box(d["plate_out"] - 1, d["plate_out"] + P.shaft_len + 1, -3, 3, wz - 3, wz + 1.5),
    }
    sx = sensor_x(R)
    a = P.as5600
    board = _box(sx - a[2] / 2, sx + a[2] / 2, -a[0] / 2, a[0] / 2, wz - a[1] / 2, wz + a[1] / 2)
    for y in (-L.as5600_hole_pitch / 2, L.as5600_hole_pitch / 2):
        board -= _along_x(3.0, a[2] + 1, sx - a[2] / 2 - 0.5, sx + a[2] / 2 + 0.5, y, wz)
    out["AS5600"] = board
    w_out = d["wheel_x"] + P.wheel_w / 2
    out["magnets"] = (_along_x(5, 2, w_out + 1, w_out + 3, 0, wz - 2.5)
                      + _along_x(5, 2, w_out + 1, w_out + 3, 0, wz + 2.5))
    front = L.battery_y + by / 2
    out["battery lead"] = _box(-4, 4, front + 1.5, front + L.battery_lead_gap - 1.5, bat_z0 + 4,
                               d["core_top"] + L.tray_floor + 6)
    pw, pt, pl = L.otg_plug
    out["otg plug"] = _box(-pw / 2, pw / 2, -pt / 2, pt / 2, d["phone_z0"] - pl, d["phone_z0"])
    uw, ut, ul = L.usb_pair
    out["usb pair"] = _box(-ul / 2, ul / 2, -L.tray_d / 2 + 6, -L.tray_d / 2 + 6 + uw, d["deck"] + 1,
                           d["deck"] + 1 + ut)
    if P.breadboard[2]:
        z0 = d["bb_z0"]
        bw, bd, bh = P.breadboard
        out["breadboard"] = _box(-bw / 2, bw / 2, -bd / 2, bd / 2, z0, z0 + bh)
        out["ESP32"] = _box(-45 - 25.5, -45 + 25.5, -14.5, 14.5, z0 + bh, z0 + bh + P.parts_above_board)
    return out


def camera_cones(R: Robot, half_angle: float = 35.0, length: float = 200.0) -> dict[str, Part]:
    Ph = R.phone
    cam_z = derived(R)["cam_z"]
    r = length * math.tan(math.radians(half_angle))
    out = {}
    for name, at, direction in (("selfie camera", Vector(0, -Ph.t / 2 - 0.5, cam_z + 4), Vector(0, -1, 0)),
                                ("main camera", Vector(Ph.w / 2 - 12, Ph.t / 2 + 0.5, cam_z), Vector(0, 1, 0))):
        out[name] = Plane(origin=at, z_dir=direction) * Cone(0.01, r, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return out
