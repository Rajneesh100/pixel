"""Top deck with the phone holder, for the rigid track base as it is built.

As built (printed, never changed here): both track frames, the motor bridge, the idler pins, sprockets, idlers, chain,
and the balancer's core (the battery box) with its floor. See rigid_build.py.

New: one print, plus a small clamp pad.
- Top deck: a 3 mm plate screwed onto the battery box's four top inserts (4 x M3x6). It closes the box and carries the
  boards, zip-tied through its windows, so no board's size is needed.
- Phone holder, part of the deck, at the MOTOR end of the robot, the phone looking away from the battery box. The phone
  stands on the deck's lip in a channel that holds it by itself: a back plate behind it, a wall each side, a lip over
  each side bezel, a toe lip in front of its bottom edge. The two walls run back along the deck as gussets.
- Lock: one M3x20 clamp screw through an insert in the right wall pushes a small pad against the phone's side and
  presses the phone against the left wall. Loosen the screw to lift the phone out.
- Cable: the phone's micro-USB plug goes down through a slot in the lip that is open to the outside, into free space
  behind the battery box's end wall and the motor bridge's rail (the user's rule: 60 mm of straight room under the
  phone). A notch in each side edge of the deck lets the cable come back up to the boards.
The printed face plate (sample_build.py's head front) is NOT needed and not shown: the holder does not depend on it.

    uv run python cad/top_build.py          # checks, then out/top/: stl/, pictures, robot_3d.html (one page: tick
                                            # boxes and two buttons switch between "fitted today" and "with new parts")

out/ is scratch (not in git). The files that were printed are kept in final/ and are never written here.
"""
import json
import math
import sys

from build123d import Mesher, Plane, Polygon, Pos, Rot, export_stl, extrude, mirror

import concepts as C
import rigid_build as R

S, D = R.S, R.D
box, prism_yz = R.box, R.prism_yz
OUT = R.ROOT / "out" / "top"
BL_ = R.BL_
PH = S.PH                                          # Redmi 4X: 70.05 x 139.24 x 8.65
SCR = R.SCR

# ---------------------------------------------------------------- the battery box's top, as printed
ZT = R.ZC + BL_.body_h                             # 92: the box's top rim
CW, CD = BL_.body_w / 2, BL_.body_d / 2            # 33, 43: the box's outside, half width and half depth
SCREWS = [(x, y + R.YC) for x, y in R.b_core.lid_bosses(R.BR)]   # the box's 4 top inserts: (+-26, +-36)
WALL_Y = R.YC - CD                                 # -43: the box's end wall at the motor end
RAIL_Y = R.DY + R.RAIL["y"][0][0]                  # -44: the motor bridge's rail just under that wall, its outer edge

# ---------------------------------------------------------------- new sizes
TOP = dict(t=3.0, back=3.0, wall=3.0,              # deck plate; back plate; side walls (and gussets)
           rear=33.0,                              # past the battery box the deck runs straight on, at the width it has
           #                                         there, over the open space between the two hip ears: a plain surface
           front_w=136.0,                          # the deck seen from above is an old TV: this wide at the face end (the
           #                                         140 mm face plate's side edges wrap round it), straight as far as
           #                                         the phone's back plate, then narrowing to the battery box's end
           win_out=((49.0, -46.0), (49.0, -33.0), (49.0, -20.0)),   # extra tie windows in the wide part (x, y)
           side=0.9, depth=10.0,                   # roomy channel, so the phone slides in and out easily: gap each
           #                                         side of a 70.05 mm phone; depth front to back (the phone is 8.65;
           #                                         the user's ruler says about 9). The clamp takes up the side gap
           lip=3.2, lip_t=1.6, bezel=3.9,          # lips over the screen's side bezels: how far in, how thick; the
           #                                         bezel's width (70.05 body, 62.3 display)
           lead=1.5,                               # 45 deg lead-in round the channel's mouth
           hold=70.0, toe=7.0,                     # channel height above the deck; toe lip height (bottom bezel is 14)
           plug=(11.0, 8.0, 18.0), drop=60.0,      # micro-USB plug: width, thickness, length (a guess; the slot is open
           #                                         so any plug fits); straight room under the phone
           slot=16.0, plug_clear=1.5,              # plug slot width; least gap from the plug to the box and the bridge
           u=(24.0, 28.0),                         # opening in the back plate: half width, sill height (open at the top)
           wing_len=40.0,                          # the gussets run this far along the deck
           head_room=4.6,                          # deck screws by the back plate: axis to the plate (head and driver)
           clamp_z=40.0,                           # clamp screw: height above the phone's bottom (below its side buttons)
           boss=(10.0, 12.0, 50.0),                # clamp boss on the right wall: along the robot, tall, outer face x
           pocket=3.4, pad=(7.0, 10.0, 3.2),       # pad's pocket in the wall: depth; pad: width, height, thickness
           ear=(8.0, 8.0, 10.0), ear_slot=(2.2, 6.0),   # hanging ear on each wall, for the optional face plate: out
           #                                         from the wall, along the robot, tall; its slot: width, depth
           cover_ear=(9.0, 44.0),                  # a second pair of ears, on the gussets, for a future back cover:
           #                                         how far behind the back plate, top above the deck
           cover_slot=(34.5, 36.7, 27.0, 37.0),    # and a tab slot in each far corner of the deck: x0, x1, y0, y1
           arm_gate=(12.0, 8.0),                   # an opening at the foot of each gusset, beside the battery box's screw
           #                                         point at the motor end: an arm's flat tab can come in from outside,
           #                                         lie on the deck and take that screw straight into the box. Width
           #                                         along the robot, height of its upright sides; then a 45 deg roof
           hook=(6.8, 1.6, 24.0, 2.4, 5.0), stub=3.0,   # face hook: width, plate and tongue thickness, base height, bar
           #                                         thickness, tongue length; rail stubs left on the face when snipped
           hole=3.6, keep=6.5,                     # deck screw holes; solid plastic kept round each one
           win=(11.0, 9.0), win_x=(-22.5, -7.5, 7.5, 22.5), win_y=(-33.0, -20.0, -7.0, 6.0, 19.0),   # tie windows
           batt=(10.0, 30.0, 38.5),                # battery lead slot over the box's lead pocket: half width, y0, y1
           notch=(8.0, 24.0, 5.2))                 # cable slot each side, just outside the battery box: y0, y1, width
RAIL_IN = PH.w / 2 + TOP["side"]                   # 35.6: inner face of each side wall
HALF_W = RAIL_IN + TOP["wall"]                     # 38.6: the deck's half width
# The channel's back face = the back plate's outer face: placed so that the plug keeps its gap to the motor bridge
# even with the phone pushed right back.
YB = min(WALL_Y, RAIL_Y) - TOP["plug_clear"] - TOP["plug"][1] / 2 + PH.t / 2
YF = YB - TOP["depth"]                             # the channel's front face (the lips' inside)
YP = (YB + YF) / 2                                 # the channel's middle plane: the phone, the pad and the clamp screw
Y0 = YF - TOP["lip_t"]                             # the deck's motor-end edge
Y1 = R.YC + CD                                     # the deck's other edge: the box's wall at the hip end
WB = HALF_W                                        # the deck's half width at that edge
YPI = YB + TOP["back"]                             # the back plate's inner face
ZD = ZT + TOP["t"]                                 # 95: the deck's top, where the phone stands
ZH = ZD + TOP["hold"]                              # top of the channel
ZCL = ZD + TOP["clamp_z"]                          # clamp screw's height
assert YPI <= min(y for _x, y in SCREWS) - TOP["head_room"], "the back plate is in the way of the deck screws"
# Optional face plate (printed earlier, sample_build.py's head front): it hangs on the two ears by two glued-on hooks.
EAR_TOP = ZH - 1.0                                 # the ears' tops
FACE_SET = S.PH.set_back                           # 7: the face's front is this far in front of the phone's screen
FACE_FRONT = YF - FACE_SET                         # the face's front face, with the phone forward against the lips
FACE_IN = FACE_FRONT + S.HD.wall                   # the back of its skin: the hooks' bases are glued here
FACE_MOVE = Pos(0, FACE_FRONT + S.HY1, ZD - S.PB) * Rot(0, 0, 180)   # from sample_build's place to hanging here
WF = TOP["front_w"] / 2                            # 68: the deck's half width at the face end


def deck_half(y):
    """The deck's half width at y: WF as far back as the back plate, then a straight taper to HALF_W at the far end."""
    return WF if y <= YPI else WF - (y - YPI) * (WF - WB) / (Y1 - YPI)


# boards on the deck, for the pictures only: sizes are guesses, the deck does not depend on them
BOARDS = {"ESP32 (guess)": (-31.0, -3.0, -38.0, 25.0, 14.0), "43846 (guess)": (6.0, 27.0, -38.0, -17.0, 10.0),
          "1681309 (guess)": (6.0, 28.0, -13.0, 4.0, 6.0), "R175193 (guess)": (12.0, 29.0, 7.0, 35.0, 5.0)}


def make_top():
    """Top deck with the phone holder. Prints deck down: every wall stands straight up, the clamp boss grows out of
    its wall at 45 degrees, the two sideways holes are teardrops."""
    q = TOP
    plan = Polygon((-WF, Y0), (WF, Y0), (WF, YPI), (WB, Y1), (-WB, Y1), (-WF, YPI), align=None)
    part = Pos(0, 0, ZT) * extrude(plan, q["t"])                                       # deck: an old TV from above
    part += box(-WB, WB, Y1 - 0.1, Y1 + q["rear"], ZT, ZD)                             # plain surface between the ears
    part += box(-HALF_W, HALF_W, YB, YPI, ZD - 0.1, ZH)                                # back plate
    side = prism_yz([(Y0, ZD - 0.1), (Y0, ZH), (YPI, ZH), (YPI + q["wing_len"], ZD - 0.1)], RAIL_IN, HALF_W)   # wall + gusset
    side += box(RAIL_IN - q["lip"], RAIL_IN + 0.1, Y0, YF, ZD - 0.1, ZH)               # lip over the side bezel
    side += box(q["slot"] / 2, RAIL_IN + 0.1, Y0, YF, ZD - 0.1, ZD + q["toe"])         # toe lip
    part += side + mirror(side, Plane.YZ)
    by, bz, bx = q["boss"]                                                             # clamp boss, right wall
    part += S.prism_xz([(HALF_W - 0.1, ZCL - bz / 2 - (bx - HALF_W)), (bx, ZCL - bz / 2), (bx, ZCL + bz / 2),
                        (HALF_W - 0.1, ZCL + bz / 2)], YP - by / 2, YP + by / 2)
    ex, ey, ez = q["ear"]                                                              # hanging ears, both walls
    ear = S.prism_xz([(HALF_W - 0.1, EAR_TOP - ez - ex), (HALF_W + ex, EAR_TOP - ez), (HALF_W + ex, EAR_TOP),
                      (HALF_W - 0.1, EAR_TOP)], YP - ey / 2, YP + ey / 2)
    ear -= box(HALF_W, HALF_W + ex + 1, YP - q["ear_slot"][0] / 2, YP + q["ear_slot"][0] / 2, EAR_TOP - q["ear_slot"][1],
               EAR_TOP + 1)
    part += ear + mirror(ear, Plane.YZ)
    cy, ct = YPI + q["cover_ear"][0], ZD + q["cover_ear"][1]                           # ears for a future back cover
    ear2 = S.prism_xz([(HALF_W - 0.1, ct - ez - ex), (HALF_W + ex, ct - ez), (HALF_W + ex, ct), (HALF_W - 0.1, ct)],
                      cy - ey / 2, cy + ey / 2)
    ear2 -= box(HALF_W, HALF_W + ex + 1, cy - q["ear_slot"][0] / 2, cy + q["ear_slot"][0] / 2, ct - q["ear_slot"][1],
                ct + 1)
    part += ear2 + mirror(ear2, Plane.YZ)
    uw, us = q["u"]
    part -= box(-uw, uw, YB - 1, YPI + 1, ZD + us, ZH + 1)                             # back plate open at the top
    part -= box(-q["slot"] / 2, q["slot"] / 2, Y0 - 1, YB, ZT - 1, ZD + q["toe"] + 1)  # plug slot, open to the outside
    pw, ph, _pt = q["pad"]                                                             # the pad's pocket: 45 deg roof
    pk, z0, z1 = q["pocket"], ZCL - ph / 2 - 0.3, ZCL + ph / 2 + 0.3
    part -= S.prism_xz([(RAIL_IN - 0.01, z0), (RAIL_IN + pk, z0), (RAIL_IN + pk, z1), (RAIL_IN - 0.01, z1 + pk)],
                       YP - pw / 2 - 0.3, YP + pw / 2 + 0.3)
    c = q["lead"]                                                                      # lead-in round the mouth
    cut = S.prism_xz([(RAIL_IN - 0.01, ZH - c), (RAIL_IN + c, ZH + 0.01), (RAIL_IN - 0.01, ZH + 0.01)], Y0 - 1, YB)
    cut += prism_yz([(YB - 0.01, ZH - c), (YB + c, ZH + 0.01), (YB - 0.01, ZH + 0.01)], q["u"][0] - 1, HALF_W + 1)
    cut += prism_yz([(YF + 0.01, ZH - 1.0), (YF - 1.0, ZH + 0.01), (YF + 0.01, ZH + 0.01)], RAIL_IN - q["lip"] - 1,
                    RAIL_IN + 0.5)
    part -= cut + mirror(cut, Plane.YZ)
    up = (0, 1)
    part -= S.tear_x(SCR.insert_d / 2, bx - SCR.insert_depth, bx + 1, YP, ZCL, up)     # clamp screw: insert, then
    part -= S.tear_x(SCR.clear_d / 2, RAIL_IN - 1, bx - SCR.insert_depth + 0.1, YP, ZCL, up)   # a clear hole to the pad
    wx, wy = q["win"]
    spots = [(cx, cy) for cx in q["win_x"] for cy in q["win_y"]]                       # windows for zip ties
    spots += [(sg * cx, cy) for cx, cy in q["win_out"] for sg in (-1, 1)]
    for cx, cy in spots:
        near_screw = any(max(abs(cx - sx) - wx / 2, 0.0) ** 2 + max(abs(cy - sy) - wy / 2, 0.0) ** 2 < q["keep"] ** 2
                         for sx, sy in SCREWS)
        inside = abs(cx) + wx / 2 + 3.0 <= deck_half(cy + wy / 2)                      # 3 mm of plate left at the edge
        if inside and not near_screw:
            part -= box(cx - wx / 2, cx + wx / 2, cy - wy / 2, cy + wy / 2, ZT - 1, ZD + 1)
    lw, l0, l1 = q["batt"]
    part -= box(-lw, lw, l0, l1, ZT - 1, ZD + 1)                                       # battery lead
    n0, n1, nd = q["notch"]
    for sx in (-1, 1):                                                                 # phone cable, motor wires: a
        part -= box(sx * (HALF_W - nd), sx * HALF_W, n0, n1, ZT - 1, ZD + 1)           # slot beside the battery box
    gw, gh = q["arm_gate"]                                                             # arm gates: house-shaped, no bridge
    gate = prism_yz([(YPI, ZD - 0.01), (YPI + gw, ZD - 0.01), (YPI + gw, ZD + gh), (YPI + gw / 2, ZD + gh + gw / 2),
                     (YPI, ZD + gh)], RAIL_IN - 1, HALF_W + 1)
    part -= gate + mirror(gate, Plane.YZ)
    sx0, sx1, sy0, sy1 = q["cover_slot"]
    for sx in (-1, 1):                                                                 # tab slots for a future back cover
        part -= box(sx * sx0, sx * sx1, sy0, sy1, ZT - 1, ZD + 1)
    for x, y in SCREWS:
        part -= D.rod_z(q["hole"] / 2, ZT - 1, ZD + 1, x, y)
    return part


def make_pad():
    """Clamp pad: a small block that sits in the right wall's pocket, between the clamp screw's tip and the phone's
    side. Shown drawn back in its pocket, 0.2 mm behind the wall's face. Prints lying flat."""
    pw, ph, pt = TOP["pad"]
    x1 = RAIL_IN + TOP["pocket"]
    return box(x1 - pt, x1, YP - pw / 2, YP + pw / 2, ZCL - ph / 2, ZCL + ph / 2)


def make_face_hook(sx=1):
    """Face hook (right one): glued to the back of the face plate's skin, it reaches back over the holder's ear and
    drops a tongue into the ear's slot. So the face plate hangs on the two ears: lift it straight up to take it
    off. One outline (seen from the side) grown across its width: prints lying on its side."""
    w, t, bh, bar, tongue = TOP["hook"]
    z_bar = EAR_TOP + 0.6                                            # the bar clears the ear's top
    x0 = HALF_W + (TOP["ear"][0] - w) / 2
    base = [(FACE_IN, z_bar + bar - bh), (FACE_IN + t, z_bar + bar - bh), (FACE_IN + t, z_bar), (YP - t / 2, z_bar),
            (YP - t / 2, z_bar - tongue), (YP + t / 2, z_bar - tongue), (YP + t / 2, z_bar + bar), (FACE_IN, z_bar + bar)]
    hook = prism_yz(base, x0, x0 + w)
    return hook if sx > 0 else mirror(hook, Plane.YZ)


def face() -> dict:
    """The printed face plate as it would hang on the holder: turned to look out of the motor end, its two phone
    rails and two ledges snipped back to short stubs (the holder does their job now), and the two hooks."""
    f = S.head_panels()["head front"]
    keep_y = S.HY1 - S.HD.wall - TOP["stub"]                         # everything further back than this is snipped off
    for sx in (-1, 1):
        f -= box(sx * (S.RAIL_X - 0.15), sx * (S.RAIL_X + S.PHONE_T + 0.15), -300, keep_y, -50, 500)      # rail
        f -= box(sx * 11.9, sx * (S.RAIL_X + 0.2), -300, keep_y, -50, S.PB + 0.05)                        # ledge and its leg
    return {"face plate": FACE_MOVE * f, "face hook R": make_face_hook(1), "face hook L": make_face_hook(-1)}


def as_built() -> dict:
    """What is printed and fitted: the rigid base and the battery box with its floor and battery."""
    parts = R.place()
    for gone in ("tray", "traylid", "clamp", "phone", "breadboard", "ESP32"):         # balancer parts that are not fitted
        parts.pop(gone, None)
    return parts


def top_bought() -> dict:
    """The phone, its plug and the straight room below it, and the boards as plain boxes."""
    pw, pt, pl = TOP["plug"]
    out = {"phone": box(-PH.w / 2, PH.w / 2, YP - PH.t / 2, YP + PH.t / 2, ZD, ZD + PH.h),
           "usb plug": box(-pw / 2, pw / 2, YP - pt / 2, YP + pt / 2, ZD - pl, ZD),
           "usb drop": box(-pw / 2, pw / 2, YP - pt / 2, YP + pt / 2, ZD - TOP["drop"], ZD - pl)}
    for name, (x0, x1, y0, y1, h) in BOARDS.items():
        out[name] = box(x0, x1, y0, y1, ZD, ZD + h)
    return out


def screws() -> dict:
    """The 4 deck screws (M3x6) and the clamp screw (M3x20) as (shank, head + the driver's way in)."""
    out = {f"deck {x:+.0f},{y:+.0f}": (D.rod_z(1.45, ZD - 6.0, ZD, x, y),
                                        D.rod_z(3.5, ZD + 0.05, ZD + 3.2, x, y) + D.rod_z(3.0, ZD + 3.2, ZD + 110, x, y))
           for x, y in SCREWS}
    bx = TOP["boss"][2]
    tip = PH.w / 2 - TOP["side"] + TOP["pad"][2]                     # the screw's tip on the pad's back, phone clamped
    head = tip + 20.0                                                # an M3x20: how far its head stands out
    out["clamp"] = (D.rod_x(1.45, tip, head, YP, ZCL),
                    D.rod_x(3.5, max(head, bx + 0.05), head + 3.2, YP, ZCL) + D.rod_x(3.0, head + 3.2, head + 110, YP, ZCL))
    return out


GUESS = "(guess)"
FACE = ("face plate", "face hook R", "face hook L")
MINE = ("top deck", "clamp pad", "phone", "usb plug", "usb drop") + FACE
SITS_IN = {"phone": ("usb plug",), "usb plug": ("phone", "usb drop"), "usb drop": ("usb plug",)}


def checks(parts, top) -> list:
    bad = []
    bbs = {n: p.bounding_box() for n, p in parts.items()}
    n_pairs = 0
    for a in MINE:                                                   # 1. overlaps
        for b, p in parts.items():
            if a == b or b.endswith(GUESS) or b in SITS_IN.get(a, ()) or not R.near(bbs[a], bbs[b], 0.5):
                continue
            if b in MINE and b < a:
                continue
            n_pairs += 1
            v = R.overlap(parts[a], p)
            if v > 0.3:
                bad.append(f"{a} overlaps {b}: {v:.1f} mm3")
    print(f"1. {n_pairs} neighbouring pairs tested for overlap: the deck, the clamp pad, the phone, its plug and the "
          "room below it against every part")
    # 2. how the phone is held
    lip_hold = TOP["lip"] - 2 * TOP["side"]                          # lip still over the bezel when the phone is clamped
    off_screen = TOP["bezel"] - TOP["lip"]                           # the far lip's edge short of the display, clamped
    pad_in = TOP["pad"][2] - (2 * TOP["side"] + TOP["pocket"] - TOP["pad"][2])   # pad still in its pocket, clamped
    print(f"2. phone {PH.w} x {PH.t}: channel {2 * RAIL_IN:.1f} wide and {TOP['depth']:.1f} deep, so "
          f"{TOP['side']:.1f} mm free each side and {TOP['depth'] - PH.t:.2f} mm front to back before clamping "
          f"({TOP['depth'] - 9.0:.1f} if the phone is 9.0 thick); 45 deg lead-in round the mouth; "
          f"{TOP['hold']:.0f} mm of the phone's {PH.h:.0f} mm stands in the channel")
    print(f"2. clamped: the lips cover at least {lip_hold:.1f} mm of each side bezel and stay {off_screen:.1f} mm off "
          f"the display; the pad travels {2 * TOP['side'] + TOP['pocket'] - TOP['pad'][2]:.1f} mm and keeps "
          f"{pad_in:.1f} mm in its pocket")
    if lip_hold < 1.2 or pad_in < 0.8 or off_screen < 0.3 or TOP["depth"] - 9.2 < 0.7 or TOP["pad"][0] > PH.t - 1.3:
        bad.append("the lips would let the phone out or cover the screen, the pad leaves its pocket or overhangs the "
                   "phone's side, or a 9.2 mm thick phone has too little room")
    # 3. the cable: plug and the straight room below the phone
    pl, dr = bbs["usb plug"], bbs["usb drop"]
    near_bridge = parts["bridge"].distance_to(parts["usb plug"] + parts["usb drop"])
    near_box = parts["core"].distance_to(parts["usb plug"] + parts["usb drop"])
    print(f"3. cable: plug {near_box:.1f} mm from the battery box and {near_bridge:.1f} mm from the motor bridge; "
          f"{TOP['drop']:.0f} mm of straight room under the phone, down to {dr.min.Z:.0f} mm above the ground; slot "
          f"{TOP['slot']:.0f} mm wide for a plug assumed {TOP['plug'][0]:.0f} mm wide")
    if min(near_bridge, near_box) < TOP["plug_clear"] - 0.01 or dr.min.Z < 15.0:
        bad.append("the plug or the room below it is too close to the battery box, the bridge or the ground")
    # 3b. the optional face plate hanging on the ears
    hook, slot_w = parts["face hook R"], TOP["ear_slot"][0]
    seat = parts["face plate"].distance_to(hook)
    in_slot = EAR_TOP - (EAR_TOP + 0.6 - TOP["hook"][4])             # tongue below the ear's top
    lips_gap = Y0 - FACE_IN                                          # room between the holder's lips and the skin
    fb = bbs["face plate"]
    print(f"3b. optional face plate: hangs on 2 ears by 2 glued hooks; each tongue is {in_slot:.1f} mm deep in a "
          f"{slot_w:.1f} mm slot ({(slot_w - TOP['hook'][1]) / 2:.1f} mm free each side); hook to skin {seat:.2f} mm; "
          f"{lips_gap:.1f} mm between the holder's front and the face's skin, so rail stubs up to {TOP['stub']:.0f} mm "
          f"are fine; face spans {fb.min.Z:.0f} to {fb.max.Z:.0f} mm above the ground")
    if seat > 0.05 or in_slot < 3.0 or lips_gap < TOP["stub"] + 1.0 or fb.min.Z < bbs["bridge"].max.Z + 5:
        bad.append("the face plate does not hang as intended")
    for name, (shank, head) in screws().items():                     # 4. screws
        for other, p in parts.items():
            if other.endswith(GUESS) or other in FACE or (name == "clamp" and other in ("clamp pad", "phone")):
                continue                                             # the face plate lifts off before a screw is turned
            for what, solid in (("shank", shank), ("head/driver", head)):
                if R.near(solid.bounding_box(), bbs[other]) and R.overlap(p, solid) > 0.05:
                    bad.append(f"screw {name}: {what} blocked by {other}")
    proud = PH.w / 2 - TOP["side"] + TOP["pad"][2] + 20.0 - TOP["boss"][2]
    print(f"4. {len(screws())} screws tested: shank, head and the driver's way in (4 deck screws from above, the clamp "
          f"screw from the right side; its head stands {proud:.0f} mm out when the phone is clamped)")
    tb = bbs["top deck"]
    if len(top.solids()) != 1 or not top.is_valid:                   # 5. one sound piece that fits the bed
        bad.append("top deck is not one sound piece")
    if max(tb.size.X, tb.size.Y) > 176 or tb.size.Z > 180:
        bad.append("top deck does not fit the bed")
    print(f"5. top deck: one piece, {tb.size.X:.0f} x {tb.size.Y:.0f} x {tb.size.Z:.0f} mm on the bed")
    return bad


def stability(parts) -> str:
    """Centre of mass and tipping angles for the robot with the deck, the phone and the boards."""
    known = {"motor": 90.0, "battery": 130.0, "phone": PH.mass, "core": 55.0, "floor": 8.0, "ESP32": 25.0,
             "43846": 5.0, "1681309": 5.0, "R175193": 8.0}
    items = []
    for n, p in parts.items():
        c = p.center()
        first = n.split()[0]
        g = 20.0 if n == "face plate" else 0.5 if n.startswith("face hook") else known.get(first)
        if g is None:
            if first in R.NEW or n == "top deck":
                g = R.printed_g(p)
            elif first == "link":
                g = p.volume / 1000 * 1.24
            elif first in ("sprocket", "rear", "front"):
                g = 3.0
            else:
                continue
        items.append((g, (c.X, c.Y, c.Z)))
    total = sum(g for g, _ in items)
    com = [sum(g * c[i] for g, c in items) / total for i in range(3)]
    side = S.TRACK_OUT - abs(com[0])
    hip, motor = R.FRONT[0] - com[1], com[1] - R.REAR[0]
    return (f"about {total:.0f} g with the phone; centre of mass {com[2]:.0f} mm up, {abs(com[1]):.0f} mm towards the "
            f"{'motor' if com[1] < 0 else 'hip'} end; tips at a {math.degrees(math.atan2(side, com[2])):.0f} deg side "
            f"slope, {math.degrees(math.atan2(motor, com[2])):.0f} deg towards the motor end (the phone's end), "
            f"{math.degrees(math.atan2(hip, com[2])):.0f} deg towards the other end")


# ---------------------------------------------------------------- 3D page and pictures
GROUPS = ("printed on 3 Dec: top deck with phone holder, clamp pad, 2 face hooks",
          "OPTIONAL: printed face plate, hung on the 2 hooks (its rails snipped short)",
          "printed on 1 Dec and fitted: frames, bridge, pins", "printed earlier and fitted: battery box, sprockets, idlers, chain",
          "bought and fitted: motors, battery", "bought, shown where they would go (board sizes are guesses)")
COL = dict(R.COL, top="#e8590c", face="#c9ced6", frame="#8f969e", bridge="#aab0b8", pin="#c0392b", core="#6d737c", floor="#6d737c",
           usb="#222222", clamp="#ffd43b", **{"43846": "#c0392b", "1681309": "#1e8f4e", "R175193": "#2e8b57"})


def group_of(name):
    first = name.split()[0]
    if name in ("top deck", "clamp pad", "face hook R", "face hook L"):
        return GROUPS[0]
    if name == "face plate":
        return GROUPS[1]
    if first in R.NEW:
        return GROUPS[2]
    if first in ("motor", "battery"):
        return GROUPS[4]
    if first in ("phone", "usb", "ESP32", "43846", "1681309", "R175193"):
        return GROUPS[5]
    return GROUPS[3]


def colour_of(name):
    if name == "top deck":
        return COL["top"]
    if name.startswith("face hook"):
        return COL["clamp"]
    return COL.get(name.split()[0], "#9aa0a8")


HTML = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
html,body{margin:0;height:100%;font:13px/1.35 system-ui,sans-serif;background:#ece8e0;color:#222}
#view{position:fixed;left:0;top:0;right:380px;bottom:0}
#side{position:fixed;right:0;top:0;width:380px;bottom:0;overflow:auto;background:#fbfaf7;border-left:1px solid #ccc;
padding:10px 12px;box-sizing:border-box}
h2{font-size:15px;margin:10px 0 6px}table{border-collapse:collapse;width:100%}
td{padding:2px 4px;border-bottom:1px solid #eee;vertical-align:top}td.n{white-space:nowrap;text-align:right}
tr.grp td{font-weight:600;background:#f1eee8}tr.part{cursor:pointer}tr.part:hover{background:#fff3cf}
tr.sel{background:#ffe08a!important}#info{position:fixed;left:12px;top:10px;line-height:1.7;background:#fffd;padding:6px 10px;
border-radius:6px;font-size:14px;max-width:560px}#grp label{display:block}
@media (max-width:900px){#view{right:0;bottom:45%}#side{left:0;top:55%;width:auto;border-left:0;border-top:1px solid #ccc}}
</style></head><body><div id="view"></div><div id="info"><b>__TITLE__</b><br><span id="msg">drag: turn &middot; wheel or
pinch: zoom &middot; right-drag: move &middot; click a part for its size</span><br><label>pull apart <input id="ex" type="range"
min="0" max="100" value="0" style="width:200px;vertical-align:middle"></label><br>
<button id="b_all">show everything (with the new parts)</button> <button id="b_built">only what is fitted today</button>
<div id="grp"></div></div>
<div id="side"><h2>Sizes worth checking against the real parts</h2><table id="keys"></table>
<h2>Every part (length along the robot x width x height, mm)</h2><table id="parts"></table></div>
<script type="importmap">{"imports":{"three":"https://unpkg.com/three@0.160.0/build/three.module.js",
"three/addons/":"https://unpkg.com/three@0.160.0/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const DATA = __DATA__;
const view = document.getElementById('view');
const r = new THREE.WebGLRenderer({antialias:true}); r.setPixelRatio(devicePixelRatio);
view.appendChild(r.domElement);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xece8e0);
const cam = new THREE.PerspectiveCamera(35, 1, 1, 5000); cam.up.set(0, 0, 1);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8a8a, 2.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.4); sun.position.set(300, -400, 500); scene.add(sun);
const ctl = new OrbitControls(cam, r.domElement);
const objs = [];
for (const p of DATA.parts) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(p.v, 3)); g.setIndex(p.t);
  g.computeVertexNormals();
  const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({color: p.c, roughness: 0.85, metalness: 0,
    side: THREE.DoubleSide, flatShading: true}));
  m.userData = p; scene.add(m); objs.push(m);
}
const box = new THREE.Box3(); objs.forEach(o => box.expandByObject(o));
const c = box.getCenter(new THREE.Vector3()), d = box.getSize(new THREE.Vector3()).length();
for (const o of objs) { o.geometry.computeBoundingBox();
  o.userData.dir = o.geometry.boundingBox.getCenter(new THREE.Vector3()).sub(c); }
document.getElementById('ex').oninput = e => { const k = e.target.value / 100 * 1.2;
  for (const o of objs) o.position.copy(o.userData.dir).multiplyScalar(k); };
const grp = document.getElementById('grp'), ticks = [];
for (const g of [...new Set(DATA.parts.map(p => p.g))]) {
  const l = document.createElement('label'), b = document.createElement('input'); b.type = 'checkbox'; b.checked = true;
  b.onchange = () => { for (const o of objs) if (o.userData.g === g) o.visible = b.checked; };
  const sw = document.createElement('span'), first = DATA.parts.find(p => p.g === g);
  sw.style.cssText = 'display:inline-block;width:11px;height:11px;margin:0 5px 0 3px;border:1px solid #777;background:' + first.c;
  l.append(b, sw, g); grp.appendChild(l); ticks.push([b, first.f]); }
function show(all){ for (const [b, fitted] of ticks) { b.checked = all || !!fitted; b.onchange(); } }
document.getElementById('b_all').onclick = () => show(true);
document.getElementById('b_built').onclick = () => show(false);
ctl.target.copy(c); cam.position.set(c.x + 0.75 * d, c.y - 1.0 * d, c.z + 0.55 * d); ctl.update();
function size(){const w = view.clientWidth, h = view.clientHeight; r.setSize(w, h); cam.aspect = w / h;
  cam.updateProjectionMatrix();}
addEventListener('resize', size); size();
(function loop(){requestAnimationFrame(loop); r.render(scene, cam);})();
const keys = document.getElementById('keys');
for (const [a, b] of DATA.keys) keys.insertAdjacentHTML('beforeend', b === '' ?
  `<tr class="grp"><td colspan="2">${a}</td></tr>` : `<tr><td>${a}</td><td class="n">${b}</td></tr>`);
const parts = document.getElementById('parts'); let group = '';
for (const o of objs) { const p = o.userData;
  if (p.g !== group) { group = p.g; parts.insertAdjacentHTML('beforeend', `<tr class="grp"><td colspan="2">${group}</td></tr>`); }
  const tr = document.createElement('tr'); tr.className = 'part';
  tr.innerHTML = `<td>${p.n}</td><td class="n">${p.s}</td>`; tr.onclick = () => pick(o); parts.appendChild(tr); p.row = tr; }
let sel = null;
function pick(o){ if (sel) { sel.material.emissive.setHex(0); sel.userData.row.classList.remove('sel'); }
  sel = o; if (!o) return; o.material.emissive.setHex(0x664400); o.userData.row.classList.add('sel');
  o.userData.row.scrollIntoView({block: 'nearest'});
  document.getElementById('msg').textContent = o.userData.n + ': ' + o.userData.s + ' mm'; }
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2(); let down = null;
r.domElement.addEventListener('pointerdown', e => down = [e.clientX, e.clientY]);
r.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
  const b = r.domElement.getBoundingClientRect();
  mouse.set((e.clientX - b.left) / b.width * 2 - 1, -(e.clientY - b.top) / b.height * 2 + 1);
  ray.setFromCamera(mouse, cam); const hit = ray.intersectObjects(objs.filter(o => o.visible))[0];
  pick(hit ? hit.object : null); });
</script></body></html>"""


def page(parts, file, title, keys):
    """A 3D page to spin, with a pull-apart slider and a tick box per group of parts (needs internet for three.js)."""
    import view3d as V
    merged = {}
    for name, p in parts.items():
        if name == "usb drop":
            continue
        key = f"chain {name.split()[1]} ({S.RT.track.links} links)" if name.startswith("link") else name
        merged.setdefault(key, []).append((name, p))
    out = []
    for key, items in merged.items():
        v, t = V.merge([V.mesh(p, 0.4 if key.startswith("chain") else 0.25) for _n, p in items])
        xs, ys, zs = v[0::3], v[1::3], v[2::3]
        g = group_of(items[0][0])
        out.append(dict(n=key, g=g, c=colour_of(items[0][0]), f=int(g in GROUPS[2:5]),      # f: fitted on the robot today
                        s=f"{max(ys) - min(ys):.1f} x {max(xs) - min(xs):.1f} x {max(zs) - min(zs):.1f}", v=v, t=t))
    out.sort(key=lambda q: (GROUPS.index(q["g"]), q["n"]))
    path = OUT / file
    path.write_text(HTML.replace("__DATA__", json.dumps(dict(parts=out, keys=keys), separators=(",", ":")))
                    .replace("__TITLE__", title), encoding="utf-8")
    print("3D page:", path, f"({path.stat().st_size / 1e6:.1f} MB)")
    return path


def keys_list():
    return [("Phone holder (NEW)", ""), ("phone assumed", f"{PH.w} x {PH.h} x {PH.t} mm, no case"),
            ("channel", f"{2 * RAIL_IN:.1f} wide, {YB - YF:.1f} deep, {TOP['hold']:.0f} tall"),
            ("room for the phone", f"{TOP['side']:.1f} mm each side, {TOP['depth'] - PH.t:.2f} mm front to back"),
            ("lock", "1 x M3x20 clamp screw + pad, right side"),
            ("face plate (optional)", "hangs on 2 ears by 2 glued hooks; lift up to remove"),
            ("for a back cover later", "2 more ears on the gussets, 2 tab slots in the deck's far corners"),
            ("for arms later", f"an opening {TOP['arm_gate'][0]:.0f} mm wide and {TOP['arm_gate'][1]:.0f} mm tall at the foot of "
                               "each gusset, beside the battery box's screw point"),
            ("clamp screw above the phone's bottom", f"{TOP['clamp_z']:.0f} mm"),
            ("phone's bottom / top above the ground", f"{ZD:.0f} / {ZD + PH.h:.0f} mm"),
            ("selfie camera above the ground", f"{ZD + PH.cam[1]:.0f} mm"),
            ("phone behind the battery box's end wall", f"{WALL_Y - (YP + PH.t / 2):.1f} mm"),
            ("plug slot", f"{TOP['slot']:.0f} mm wide, open to the outside"),
            ("room under the phone for the plug", f"{TOP['drop']:.0f} mm, down to {ZD - TOP['drop']:.0f} mm above the ground"),
            ("surface past the battery box", f"{2 * WB:.0f} wide, {TOP['rear']:.0f} long, between the hip ears"),
            ("deck", f"{2 * WF:.0f} wide at the face end, {2 * WB:.0f} at the far end, {Y1 - Y0:.0f} long, "
                     f"{TOP['t']:.0f} thick; 4 x M3x6 into the battery box"),
            ("tie windows", f"{TOP['win'][0]:.0f} x {TOP['win'][1]:.0f} mm"),
            ("Robot as built", ""), ("width over the tracks", f"{2 * R.PIN_OUT:.0f} mm"),
            ("length over the tracks", "178 mm"), ("battery box's top above the ground", f"{ZT:.0f} mm"),
            ("motor bridge's top above the ground", f"{R.ZC:.0f} mm"),
            ("battery box's 4 top inserts", f"{2 * SCREWS[0][0]:.0f} mm apart across, {2 * SCREWS[0][1]:.0f} mm apart along")]


def pictures(parts):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    alias = {"top deck": "top"}
    meshes = {}
    for n, p in parts.items():
        if n == "usb drop":
            continue
        key = alias.get(n, n)
        meshes[f"{key} {n}" if key != n else n] = C.tessellate(p)
    with_face = dict(meshes)
    meshes = {k: m for k, m in meshes.items() if not k.startswith("face")}             # the face plate is optional
    no_phone = {k: m for k, m in meshes.items() if not k.startswith("phone")}
    fig, axes = plt.subplots(2, 3, figsize=(24, 16), facecolor="#f4f1ea")
    views = ((meshes, (0.9, -1.4, 0.5), "from the motor end: phone in the NEW holder (orange), clamp pad yellow"),
             (with_face, (0.9, -1.4, 0.5), "OPTIONAL: the printed face plate hung on the two ears"),
             (meshes, (1.0, 0.0001, 0.05), "right side: clamp screw's boss; the phone stands just behind the battery box"),
             ({k: m for k, m in with_face.items() if k.split()[0] in ("top", "face", "clamp", "phone")},
              (-1.0, 0.9, 0.5), "behind the face plate: its two hooks (yellow) sit on the holder's ears"),
             (no_phone, (0.9, -1.4, 0.7), "phone taken out: the channel, the plug in its slot, the pad in its pocket"),
             ({"top": meshes["top top deck"], "clamp pad": meshes["clamp pad"]}, (0.9, -1.2, 0.8),
              "the new part alone, as it prints (deck down)"))
    for ax, (what, eye, title) in zip(axes.flat, views):
        C.draw(ax, what, eye, COL)
        ax.set_title(title, fontsize=15)
    fig.tight_layout()
    for k in range(10):
        target = OUT / ("top_robot.png" if k == 0 else f"top_robot_{k}.png")
        try:
            fig.savefig(target, dpi=70, facecolor=fig.get_facecolor())
            print("picture:", target)
            return target
        except OSError:
            continue


def main():
    base = as_built()
    top, pad = make_top(), make_pad()
    parts = dict(base)
    parts["top deck"] = top
    parts["clamp pad"] = pad
    parts.update(top_bought())
    parts.update(face())
    bad = checks(parts, top)
    (OUT / "stl").mkdir(parents=True, exist_ok=True)
    import overhangs
    for name, part, orient in (("top_deck", top, None), ("clamp_pad", pad, S.X_DOWN),
                               ("face_hook", parts["face hook R"], S.X_DOWN)):
        export_stl(S.flat(part, orient), str(OUT / "stl" / f"{name}.stl"))
        over, bridges = overhangs.check(OUT / "stl" / f"{name}.stl")
        for area, w, z, _bb in over:
            bad.append(f"{name} overhangs: {area:.0f} mm2, {w:.1f} wide, at z {z:.1f}")
        print(f"6. {name}: {'OVERHANG' if over else 'no overhang'}, {len(bridges)} small bridges")
    print(stability({n: p for n, p in parts.items() if n not in FACE}), "(without the face plate)")
    print(stability(parts), "(with it)")
    if not bad:                                                      # the plate: deck, 2 pads, 2 hooks
        (OUT / "plates").mkdir(exist_ok=True)
        m, x = Mesher(), 0.0
        for part, orient, n in ((top, None, 1), (pad, S.X_DOWN, 2), (parts["face hook R"], S.X_DOWN, 2)):
            on = S.flat(part, orient)
            bb = on.bounding_box()
            for _ in range(n):
                m.add_shape(Pos(x - bb.min.X, -bb.center().Y, 0) * on)
                x += bb.size.X + 6.0
        m.write(str(OUT / "plates" / "T1_top_deck.3mf"))
        print("plate: T1_top_deck.3mf (top deck, 2 clamp pads, 2 face hooks)")
    page(parts, "robot_3d.html", "Rover: what is fitted today, plus the new top deck with the phone holder (orange)",
         keys_list())
    if "--no-pictures" not in sys.argv:
        pictures(parts)
    for b in bad:
        print("PROBLEM:", b)
    print("TOP DECK: PASS" if not bad else f"TOP DECK: FAIL ({len(bad)})")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
