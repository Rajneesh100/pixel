"""Derived geometry, leg motion, mass budget, performance and fit checks. Run it to print the report."""
import math
from dataclasses import dataclass

from params import DEFAULT, Robot, wired


@dataclass
class LegPose:
    hip_u: tuple
    hip_l: tuple
    foot_u: tuple
    foot_l: tuple
    wheel: tuple
    band: tuple
    strut: tuple


def link_point(hip, angle, r):
    return (hip[0] - r * math.cos(angle), hip[1] + r * math.sin(angle))


def link_length(R: Robot = DEFAULT):
    L = R.layout
    return math.hypot(L.hip_y, L.hip_z - L.foot_z)


def leg_pose(c: float, R: Robot = DEFAULT) -> LegPose:
    """c = how far the wheel has moved up relative to the body (bump > 0, dip < 0)."""
    L, P = R.layout, R.parts
    hip_u = (L.hip_y, L.hip_z)
    hip_l = (L.hip_y, L.hip_z - L.pivot_gap)
    angle = math.asin((L.foot_z + c - L.hip_z) / link_length(R))
    foot_u = link_point(hip_u, angle, link_length(R))
    foot_l = (foot_u[0], foot_u[1] - L.pivot_gap)
    wheel = (foot_u[0], foot_u[1] - (L.foot_z - P.wheel_d / 2))
    return LegPose(hip_u, hip_l, foot_u, foot_l, wheel,
                   (L.band_post, link_point(hip_l, angle, L.band_r)),
                   (L.strut_top, link_point(hip_l, angle, L.strut_r)))


def link_angle(c: float, R: Robot = DEFAULT):
    L = R.layout
    return math.asin((L.foot_z + c - L.hip_z) / link_length(R))


def stops(R: Robot = DEFAULT):
    """Stop pins on the hip ear. Droop stop sits under the lower link and catches it when the robot is lifted;
    bump stop sits over the upper link and catches it at full bump. Both rubber-sleeved."""
    L = R.layout
    off = L.link_w / 2 + L.stop_peg_d / 2

    def beside(hip, c, sign):
        a = link_angle(c, R)
        y, z = link_point(hip, a, L.stop_r)
        n = (math.sin(a), math.cos(a))
        return (y + sign * off * n[0], z + sign * off * n[1])

    return dict(droop=beside((L.hip_y, L.hip_z - L.pivot_gap), -L.travel_down, -1),
                bump=beside((L.hip_y, L.hip_z), L.travel_up, 1))


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def derived(R: Robot = DEFAULT):
    L, P, Ph = R.layout, R.parts, R.phone
    core_top = L.body_z0 + L.body_h
    deck = core_top + L.tray_h
    phone_z0 = deck + L.clamp_base
    plate_out = L.plate_x + L.plate_t / 2
    wheel_x = plate_out + 1 + P.wheel_w / 2
    return dict(core_top=core_top, deck=deck, phone_z0=phone_z0, plate_out=plate_out,
                motor_inner=plate_out - P.motor_len, wheel_x=wheel_x,
                bb_z0=core_top + L.tray_floor,
                cam_z=phone_z0 + Ph.h - Ph.cam_from_top,
                arm_top_bump=P.wheel_d + L.travel_up + L.tyre_clearance + 6,
                width=2 * (wheel_x + P.wheel_w / 2 + 3 + 1 + P.as5600[2] + 3))


def masses(R: Robot = DEFAULT):
    """(name, grams, (x, y, z)) for every lump of mass."""
    L, P, Ph = R.layout, R.parts, R.phone
    d = derived(R)
    rest = leg_pose(0, R)
    elec_z = d["bb_z0"] + P.breadboard[2] / 2 + 3 if P.breadboard[2] else L.body_z0 + L.wall + P.battery[2] + 8
    m = [
        ("phone", Ph.mass, (0, 0, d["phone_z0"] + Ph.com_from_bottom)),
        ("phone clamp", L.clamp_mass, (0, 0, d["deck"] + 12)),
        ("electronics", P.breadboard_mass, (0, 0, elec_z)),
        ("tray + lid", L.tray_mass, (0, 0, d["core_top"] + L.tray_h / 2)),
        ("battery", P.battery_mass, (0, L.battery_y, L.body_z0 + L.wall + P.battery[2] / 2)),
        ("core body", L.printed_body_mass, (0, 10, L.body_z0 + 10)),
        ("shell", L.shell_mass, (0, 0, d["deck"] + 5)),
    ]
    for s in (-1, 1):
        y = (rest.hip_u[0] + rest.foot_u[0]) / 2
        z = (rest.hip_u[1] + rest.foot_l[1]) / 2
        m += [
            ("links", 2 * L.link_mass, (s * L.link_x, y, z)),
            ("foot block", L.foot_block_mass, (s * (L.link_x + L.plate_x) / 2, 0, 75)),
            ("encoder arm + AS5600", L.encoder_arm_mass + 3, (s * (d["wheel_x"] + 8), 0, 85)),
            ("motor", P.motor_mass, (s * (d["motor_inner"] + P.motor_len / 2), 0, P.wheel_d / 2)),
            ("wheel", P.wheel_mass, (s * d["wheel_x"], 0, P.wheel_d / 2)),
        ]
    return m


def com(items):
    total = sum(g for _, g, _ in items)
    return total, [sum(g * p[i] for _, g, p in items) / total for i in range(3)]


UNSPRUNG = {"motor", "wheel", "foot block", "encoder arm + AS5600"}


def performance(R: Robot = DEFAULT):
    P = R.parts
    items = masses(R)
    total, c = com(items)
    body_m, body_c = com([x for x in items if x[0] not in UNSPRUNG])
    h = (body_c[2] - P.wheel_d / 2) / 1000
    pitch_I = sum(g / 1000 * ((p[1] - body_c[1]) ** 2 + (p[2] - body_c[2]) ** 2) / 1e6
                  for n, g, p in items if n not in UNSPRUNG)
    r = P.wheel_d / 2000
    t_load, t_stall = 0.9 * 0.0981, 4.4 * 0.0981
    f_load = 2 * t_load / r
    a = f_load / (total / 1000)
    return dict(total=total, com_y=c[1], com_h=body_c[2] - P.wheel_d / 2, body_m=body_m,
                fall_ms=1000 * math.sqrt((pitch_I / (body_m / 1000) + h * h) / (9.81 * h)),
                accel=a, catch_deg=math.degrees(math.atan(a / 9.81)), push_stall=2 * t_stall / r,
                speed=425 * 11.1 / 12 * math.pi * P.wheel_d / 60000,
                torque_ratio=t_stall * 2 / (body_m / 1000 * 9.81 * h))


def gaps(R: Robot = DEFAULT):
    L, P = R.layout, R.parts
    d = derived(R)
    g = {
        "motor tails, left to right": 2 * (d["motor_inner"] - P.motor_tail),
        "motor top to core, full bump": L.body_z0 - (P.wheel_d / 2 + L.travel_up + P.motor_d / 2),
        "lower link to motor top": L.foot_z - L.pivot_gap - L.link_w / 2 - (P.wheel_d / 2 + P.motor_d / 2),
        "core side to link": L.link_x - L.link_t / 2 - L.body_w / 2 - 3,
        "shaft inside wheel hub": P.shaft_len - 1,
        "tyre arm to tray, full bump": d["core_top"] - d["arm_top_bump"],
        "strut top eye below tray": d["core_top"] - (L.strut_top[1] + 4),
        "bump stop pin below tray": d["core_top"] - (stops(R)["bump"][1] + L.stop_peg_d / 2),
    }
    Ph = R.phone
    far = L.tray_d / 2 - Ph.t / 2
    g["main camera view over cable cradle"] = (d["cam_z"] - far * math.tan(math.radians(35))) - (d["deck"] + 14)
    if P.breadboard[2]:
        inner = L.tray_h - L.tray_floor - L.lid_t
        g["parts on breadboard to lid"] = inner - P.breadboard[2] - P.parts_above_board
        g["breadboard inside tray, width"] = (L.tray_w - 2 * 3.0 - P.breadboard[0]) / 2
        g["breadboard inside tray, depth"] = (L.tray_d - 2 * 3.0 - P.breadboard[1]) / 2
    return g


def fits(R: Robot = DEFAULT):
    """Tight fits: slack beyond battery_slack, must be >= 0."""
    L, P = R.layout, R.parts
    top = L.body_z0 + L.body_h
    return {
        "battery to core walls": min(L.body_w - 2 * L.wall - P.battery[0],
                                     L.body_d - 2 * L.wall - P.battery[1]) / 2 - L.battery_slack,
        "battery to tray-screw bosses": (top - L.tray_boss_len) - (L.body_z0 + L.wall + P.battery[2]) - L.battery_slack,
    }


def bad_gaps(R: Robot = DEFAULT):
    return [k for k, v in gaps(R).items() if v < 3] + [k for k, v in fits(R).items() if v < 0]


def report(R: Robot = DEFAULT):
    L, Ph = R.layout, R.phone
    d = derived(R)
    pf = performance(R)
    out = []
    out.append(f"Total mass            {pf['total']:6.0f} g   (on the springs: {pf['body_m']:.0f} g)")
    out.append(f"Centre of mass        {pf['com_y']:+5.1f} mm from the axle, {pf['com_h']:.0f} mm above it")
    out.append(f"Fall time constant    {pf['fall_ms']:5.0f} ms   (bigger = easier to balance)")
    out.append(f"Catches a lean up to  {pf['catch_deg']:5.0f} deg at rated torque ({pf['accel']:.1f} m/s^2)")
    out.append(f"Stall torque vs tip-over torque lying flat  {pf['torque_ratio']:.1f}x")
    out.append(f"Top speed (3S at 11.1 V)  {pf['speed']:.1f} m/s")
    out.append("")
    out.append(f"Link length {link_length(R):.1f} mm")
    for c_ in (-L.travel_down, 0, L.travel_up):
        p = leg_pose(c_, R)
        out.append(f"wheel {c_:+4.0f} mm: at y {p.wheel[0]:+5.1f} | band {dist(*p.band):4.1f} mm | "
                   f"strut {dist(*p.strut):4.1f} mm")
    rest, up = leg_pose(0, R), leg_pose(L.travel_up, R)
    torque = pf["body_m"] / 2 * 9.81 / 1000 * (L.hip_y - rest.wheel[0]) / 1000
    (ay, az), (by_, bz_) = rest.band
    hy, hz = rest.hip_l
    arm = abs((by_ - ay) * (az - hz) - (ay - hy) * (bz_ - az)) / dist(*rest.band) / 1000
    out.append(f"band pull needed per leg at rest {torque / arm:4.1f} N")
    out.append(f"band stretch over full bump  {dist(*up.band) - dist(*rest.band):4.1f} mm")
    st = stops(R)
    band_now = dist(*leg_pose(-L.travel_down, R).band)
    out.append(f"droop stop pin at y {st['droop'][0]:.1f} z {st['droop'][1]:.1f}; bump stop pin at y {st['bump'][0]:.1f} "
               f"z {st['bump'][1]:.1f}")
    out.append(f"lifted: wheel hangs {L.travel_down:.0f} mm below its standing height, on the droop stop "
               f"(bands still {band_now:.0f} mm long)")
    out.append(f"strut: {dist(*rest.strut):.0f} mm eye to eye, stroke {dist(*rest.strut) - dist(*up.strut):.0f} mm")
    out.append("")
    for k, v in gaps(R).items():
        out.append(f"{'OK ' if v >= 3 else 'BAD'} {k:34s} {v:6.1f} mm")
    for k, v in fits(R).items():
        out.append(f"{'OK ' if v >= 0 else 'BAD'} {k:34s} {v:+6.1f} mm spare")
    out.append("")
    out.append(f"Overall width {d['width']:.0f} mm, tray {L.tray_w:.0f} x {L.tray_d:.0f} x {L.tray_h:.0f} mm, "
               f"height {d['phone_z0'] + Ph.h:.0f} mm")
    return "\n".join(out)


if __name__ == "__main__":
    print("=== v1: breadboard in the tray ===")
    print(report())
    print("\n=== later: wired, no breadboard ===")
    print(report(wired()))
