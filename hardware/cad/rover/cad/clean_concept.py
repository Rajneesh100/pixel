"""LOOK-ONLY concept: the whole rover drawn again from what the built one taught us. Not a printable design.

Asked for by the user on 2026-12-06: fewer joints and screws, nothing left over from the older builds, a better
looking chain, a sprocket that drives it properly, no fixed guards needed to keep the chain on, and a phone holder
that is not tied to the Redmi. Kept exactly as printed and where they are: both arm base gearboxes (base block, tub,
lid, gears, disc, strap), on the same two motor-cap screws per side.

What is drawn:
- chassis, ONE print: both track frames, both motor cradles, the belly and the battery bay. The battery lies low,
  behind the motors. The chain runs 6 mm further in than today (centred on the motor shaft's flat part), so the
  whole chassis fits the 180 mm bed;
- top deck, one print (top face down): both motor caps, the tie across, and the boards' deck over the battery. Its
  top is at the height of today's motor bridge, so the printed gearboxes bolt on unchanged;
- phone holder, one print, with two sliding jaws: any phone from 62 to 86 mm wide, up to 12 mm thick;
- track: the same click joint, a tread pad on every link, a 12-tooth sprocket with round seats whose teeth go right
  through a window in the link, and plain flanged rollers in pairs (no teeth) instead of the toothed idlers.

    uv run python cad/clean_concept.py     # writes out/clean/: clean_robot.png, clean_track.png
"""
import math
import sys

from build123d import Plane, Polygon, Pos, Rot, extrude, mirror

import arm_concept as A
import arm_gearbox as G
import concepts as C
import top_build as T

R, S, D = T.R, T.S, T.D
box, prism_yz = T.box, T.prism_yz
OUT = R.ROOT / "out" / "clean"

# ---------------------------------------------------------------- kept from the built robot
DY = R.DY                                          # -30: the motors' axis along the robot
FACE = R.MOTOR_FACE                                # 64: the gearbox's face (the motor stays where it is across)
ZC = R.ZC                                          # 62: top of the motor caps; the printed gearbox blocks sit on it
BLOCK_TOP = R.BLOCK_TOP                            # 48.4: top of the motor blocks, where the cap screws' inserts are
CAPS = A.CAPS                                      # (58, -47), (58, -13): the cap screws, also the gearboxes' screws
GATE = A.GATE                                      # (26, -36): where each gearbox lid's tab is screwed down, at z 95
PITCH, PIN_H, RING = 10.0, S.SNAP_PIN_H, S.SNAP_TOP - S.SNAP_PIN_H    # joint pitch; joint above the plate's ground
#                                                    face (3.3); the hook's outside radius (2.6)
# ---------------------------------------------------------------- track
W, CX = 20.0, 76.0                                 # chain width; its centre plane (today 22 and 81)
PAD = 1.6                                          # tread pad under every link
TEETH = 12
RS = PITCH / (2 * math.sin(math.pi / TEETH))       # 19.32: sprocket pitch radius
RPL = 16.18                                        # the chain's pitch line on a roller: as on today's idlers
R_ROLL = RPL - RING                                # 13.58: roller drum; the hooks' tops ride on it
FLANGE = dict(r=R_ROLL + 5.2, t=1.6, gap=0.3)      # roller flange beside the chain's edge
ZA = RPL + PIN_H + PAD                             # 21.08: roller axle height
Z0 = PAD + PIN_H + RING + 2.1                      # 9.6: underside of the chassis, 2.1 above the chain's hooks
DZ = 35.3                                          # motor axis height (today 40.4): the bigger sprocket's chain then
#                                                    tops out at 59.5, under the printed gearbox blocks (62) that
#                                                    reach out over it, and 7 mm under the sensor pins
TIP = RS * math.cos(math.pi / TEETH) + PIN_H + PAD - 0.5   # tooth tip: 0.5 mm short of the pad's ground face
WINDOW = (7.0, 4.5)                                # the tooth's window in each link: across, along
DISC = 6.0                                         # sprocket thickness (the tooth is 0.5 clear each side in the window)
YA = -72.0                                         # roller at the phone end (its flange clears the motor block); the
#                                                    other one is solved for the chain
BLADE, BLADE_R = 7.0, 9.0                          # the plate between each pair of rollers; its round end
BAR = (CX - 9.0, CX + 9.0, 13.0)                   # bar inside the chain loop: x0, x1, height


def belt(circles):
    """Pitch line round circles given anticlockwise in (y, z) as ((y, z), r): a list of straight runs and arcs."""
    segs, n = [], len(circles)
    norms = []
    for i in range(n):
        (a, ra), (b, rb) = circles[i], circles[(i + 1) % n]
        ln = math.dist(a, b)
        d = ((b[0] - a[0]) / ln, (b[1] - a[1]) / ln)
        nrm = (d[1], -d[0])
        s = (ra - rb) / ln
        c = math.sqrt(1 - s * s)
        norms.append((s * d[0] + c * nrm[0], s * d[1] + c * nrm[1]))
    for i in range(n):
        (a, ra), (b, rb) = circles[i], circles[(i + 1) % n]
        m = norms[i]
        segs.append(("line", (a[0] + ra * m[0], a[1] + ra * m[1]), (b[0] + rb * m[0], b[1] + rb * m[1])))
        m2 = norms[(i + 1) % n]
        t0, t1 = math.atan2(m[1], m[0]), math.atan2(m2[1], m2[0])
        segs.append(("arc", b, rb, t0, (t1 - t0) % (2 * math.pi)))
    return segs


def seg_len(s):
    return math.dist(s[1], s[2]) if s[0] == "line" else s[2] * s[4]


def belt_points(segs, n):
    lens = [seg_len(s) for s in segs]
    total, out = sum(lens), []
    for k in range(n):
        d = k * total / n
        for s, ln in zip(segs, lens):
            if d <= ln:
                break
            d -= ln
        if s[0] == "line":
            f = d / ln
            out.append((s[1][0] + f * (s[2][0] - s[1][0]), s[1][1] + f * (s[2][1] - s[1][1])))
        else:
            t = s[3] + d / s[2]
            out.append((s[1][0] + s[2] * math.cos(t), s[1][1] + s[2] * math.sin(t)))
    return out


def wheels(yb):
    return [((YA, ZA), RPL), ((yb, ZA), RPL), ((DY, DZ), RS)]


def solve_track():
    """Whole links, 1 mm of slack: move the far roller until the chain fits."""
    def length(yb):
        return sum(seg_len(s) for s in belt(wheels(yb)))
    n = round((length(70.0) + 1.0) / PITCH)
    lo, hi = 50.0, 90.0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if length(mid) < n * PITCH - 1.0 else (lo, mid)
    return n, lo


LINKS, YB = solve_track()
SEGS = belt(wheels(YB))
WRAP = math.degrees(SEGS[3][4])                    # the chain's wrap on the sprocket


# ---------------------------------------------------------------- track parts
def make_link():
    """Today's click joint (hook over a 3 mm bar, cone end stops), 20 mm wide, with a tread pad on the ground side and
    a window the sprocket's tooth goes right through. Ground face of the plate at z = 0, pad below it."""
    t = S.RT.track
    keep = (t.width, t.window)
    t.width, t.window = W, WINDOW
    try:
        link = S.make_link_side()
    finally:
        t.width, t.window = keep
    hw = W / 2
    pad = prism_yz([(-2.9, 0.01), (5.9, 0.01), (5.0, -PAD), (-2.0, -PAD)], -hw, hw)
    wx, wy = WINDOW
    return link + (pad - box(-wx / 2, wx / 2, -wy / 2, wy / 2, -PAD - 1, 1.0))


SPROCKET_LEN = 12.7                                # outer face to the hub's end; the shaft's tip stops 1.2 inside


def make_sprocket():
    """12 teeth, axis along z, outer face at z = 0. Each gap is a round seat for a hook; the teeth stand 3.7 mm above
    the joints' circle (today's tooth: under the plate, 0.3 mm into its window). Hub on the motor's flat-sided shaft."""
    seat = RING + 0.15
    out = D.rod_z(TIP, 0.2, 0.2 + DISC)
    slot = [(RS, -seat), (TIP + 1.0, -seat - (TIP + 1.0 - RS) * math.tan(math.radians(28))),
            (TIP + 1.0, seat + (TIP + 1.0 - RS) * math.tan(math.radians(28))), (RS, seat)]
    for k in range(TEETH):
        cut = D.rod_z(seat, 0, 20, RS, 0) + Pos(0, 0, 0) * extrude(Polygon(*slot, align=None), 20)
        out -= Rot(0, 0, k * 360 / TEETH) * cut
    out += D.rod_z(RS - seat - 0.2, 0, 0.2 + DISC)                                           # body, closed at the shaft's end
    out += D.rod_z(6.5, DISC, SPROCKET_LEN)                                                  # hub towards the motor
    for k in range(6):
        out -= Rot(0, 0, 30 + k * 60) * D.rod_z(3.4, -1, 30, 11.0, 0)
    return out - D.d_hole(S.RT, S.RT.fit.shaft, 1.2, 30)


def make_roller():
    """Plain flanged roller, axis along z, flange on the bed at z = 0. Two of these, back to back on one pin with the
    chassis's blade between them, carry the chain; their flanges stand each side of it."""
    f = FLANGE
    drum = CX + W / 2 + f["gap"] - (CX + BLADE / 2 + 0.4)                    # 6.4: drum length
    out = D.rod_z(f["r"], 0, f["t"]) + D.rod_z(R_ROLL, f["t"] - 0.01, f["t"] + drum)
    for k in range(5):
        out -= Rot(0, 0, k * 72) * D.rod_z(2.6, -1, 30, 8.2, 0)
    return out - D.rod_z(1.8, -1, 30)


def sprocket_placed():
    """On the robot's right side: closed face outwards, hub towards the motor, a seat under a joint."""
    return Pos(CX + DISC / 2 + 0.2, DY, DZ) * Rot(0, -90, 0) * Rot(0, 0, 90 - sprocket_phase()) * make_sprocket()


def chain_frames(sx):
    """Where each link sits: (origin, y axis, z axis) on the robot."""
    pts = belt_points(SEGS, LINKS)
    out = []
    for k in range(LINKS):
        p0, p1 = pts[k], pts[(k + 1) % LINKS]
        ln = math.dist(p0, p1)
        d = ((p1[0] - p0[0]) / ln, (p1[1] - p0[1]) / ln)
        n = (d[1], -d[0])
        mid = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2)
        out.append(((sx * CX, mid[0] + n[0] * PIN_H, mid[1] + n[1] * PIN_H), (0.0, d[0], d[1]), (0.0, -n[0], -n[1])))
    return out


def sprocket_phase():
    """The sprocket's turn that puts a seat under a joint: the angle of a joint that lies on the sprocket's arc."""
    on = [p for p in belt_points(SEGS, LINKS) if abs(math.dist(p, (DY, DZ)) - RS) < 0.02]
    p = min(on, key=lambda q: -q[1]) if on else (DY, DZ + RS)             # the joint nearest the top
    return math.degrees(math.atan2(p[1] - DZ, p[0] - DY))


# ---------------------------------------------------------------- chassis: one print
BELLY = 3.6                                        # belly bars: height (2.4 or 3 wide)
BAT = (58.0, 68.0, 20.0)                           # battery (as in the balancer's parts list; not measured)
BAY_Y = (-12.0, 66.0)                              # battery bay, behind the motors
DECK_Z = (ZC - 3.0, ZC)                            # top deck's plate: 59..62
POSTS = [(sx * 40.0, 59.5) for sx in (-1, 1)]      # two posts carry the deck's far end (a peg each, no screw)


def chull(pts):
    pts = sorted(set((round(x, 3), round(y, 3)) for x, y in pts))

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(pts[::-1])


def _blade(c, ybar):
    """The 7 mm plate that carries one pair of rollers: from the bar's end out round the pin. Flat on the bed, then
    45 degrees up to its round end, so nothing hangs."""
    cy, cz = c
    sg = 1 if cy > ybar else -1
    foot = cy - sg * (cz - Z0 - BLADE_R * math.sqrt(2))               # where the 45 degree line leaves the bed
    pts = [(ybar, Z0), (ybar, Z0 + BAR[2]), (foot, Z0)]
    pts += [(cy + BLADE_R * math.cos(a), cz + BLADE_R * math.sin(a)) for a in [math.radians(k * 7.5) for k in range(48)]
            if (math.sin(a) > -0.7072 or sg * math.cos(a) < 0)]
    return prism_yz(chull(pts), CX - BLADE / 2, CX + BLADE / 2) - D.rod_x(1.75, CX - 10, CX + 10, cy, cz)


def make_chassis():
    yb0, yb1 = YA + FLANGE["r"] + 2.0, YB - FLANGE["r"] - 2.0          # the bars end clear of the rollers' flanges
    m = R.BLOCK
    side = box(BAR[0], BAR[1], yb0, yb1, Z0, Z0 + BAR[2])                                   # bar inside the chain loop
    # the sprocket turns in a round pocket in the bar. (A straight slot right through was wrong: it cut the phone
    # end's roller plates off the bar. The round pocket leaves the bar's end whole and a 1.1 mm floor under the wheel.)
    side -= D.rod_x(TIP + 1.5, CX - DISC / 2 - 1.5, CX + DISC / 2 + 1.5, DY, DZ)
    side += _blade((YA, ZA), yb0) + _blade((YB, ZA), yb1)
    side += box(m["x0"], m["x1"], DY - m["half"], DY + m["half"], Z0, BLOCK_TOP)            # motor block
    side += box(m["x1"] - 0.1, BAR[0] + 0.1, DY - m["half"], DY + m["half"], Z0, Z0 + BAR[2])   # its neck out to the bar
    side += box(58.0, BAR[0] + 0.1, yb0, yb1, Z0, Z0 + 7.0)                                 # 7 mm plate along the bar's inside
    r = R.REST                                                                              # motor rest: keel and saddle
    side += box(r["x0"], m["x0"] + 0.1, DY - r["keel"] / 2, DY + r["keel"] / 2, Z0, DZ - R.BORE_R)
    side += box(*r["saddle"], DY - r["half"], DY + r["half"], Z0, DZ - r["below"])
    side -= D.rod_x(R.BORE_R, 0, m["x1"] + 1, DY, DZ) + box(m["x0"] - 1, m["x1"] + 1, DY - R.BORE_R, DY + R.BORE_R, DZ,
                                                             BLOCK_TOP + 1)                 # U cradle, open at the top
    for cx, cy in CAPS:
        side -= D.rod_z(2.05, BLOCK_TOP - 5.5, BLOCK_TOP + 1, cx, cy)
    px, py = POSTS[1]
    side += box(px - 4, px + 4, py - 4, py + 4, Z0, DECK_Z[0]) + D.rod_z(2.0, DECK_Z[0] - 0.1, ZC, px, py)   # post + peg
    part = side + mirror(side, Plane.YZ)
    for y0, y1, h in ((yb0, yb0 + 3.0, 7.0), (BAY_Y[0] - 3.0, BAY_Y[0], 16.0), (18.0, 21.0, BELLY),
                      (yb1 - 3.0, yb1, BELLY)):                                             # cross bars
        part += box(-58.1, 58.1, y0, y1, Z0, Z0 + h)
    part += box(-44.0, 44.0, BAY_Y[1] - 8.0, BAY_Y[1] - 5.0, Z0, Z0 + 7.0)                   # low lip behind the battery
    for sx in (-1, 1):
        x = sx * (BAT[0] / 2 + 1.0)
        part += box(*sorted((x, x + sx * 2.4)), BAY_Y[0] - 0.1, BAY_Y[1] - 5.0, Z0, Z0 + 16.0)   # battery bay's side rails
        part += box(*sorted((sx * 20.0, sx * 23.0)), yb0, BAY_Y[0], Z0, Z0 + BELLY)         # rails under the motors
        ln = math.hypot(116.0, yb1 - BAY_Y[0])                                              # X brace under the battery
        ang = math.degrees(math.atan2(yb1 - BAY_Y[0], sx * 116.0))
        part += Pos(0, (BAY_Y[0] + yb1) / 2, Z0 + BELLY / 2) * Rot(0, 0, ang) * box(-ln / 2, ln / 2, -1.5, 1.5,
                                                                                -BELLY / 2, BELLY / 2)
    return part


def make_deck():
    """Top deck: both motor caps, the tie across, the boards' deck. Its top is where the motor bridge's top is today."""
    z0, z1 = DECK_Z
    m = R.BLOCK
    part = box(-m["x1"], m["x1"], DY - m["half"], DY + m["half"], z0, z1) + box(-46, 46, DY + m["half"] - 0.1, 68, z0, z1)
    for sx in (-1, 1):
        xs = sorted((sx * m["x0"], sx * m["x1"]))
        cap = box(*xs, DY - m["half"], DY + m["half"], BLOCK_TOP + R.CAP_GAP, z0 + 0.1)
        cap += box(*xs, DY - R.BORE_R + 0.3, DY + R.BORE_R - 0.3, DZ, BLOCK_TOP + R.CAP_GAP + 0.1)   # tongue down onto the motor
        part += cap - D.rod_x(R.BORE_R, -80, 80, DY, DZ)
        part += box(*sorted((sx * 32.0, sx * 35.0)), -44, 68, z0 - 5.0, z0 + 0.1)           # stiffening rib underneath
        for cx, cy in CAPS:
            part -= D.rod_z(1.7, 0, 100, sx * cx, cy)
        part -= D.rod_z(2.2, 0, 100, *POSTS[0 if sx < 0 else 1])
    for x in (-40.5, -24.0, -8.0, 8.0, 24.0, 40.5):                                         # zip-tie windows
        for y in (-2.0, 11.0, 24.0, 37.0, 50.0):
            if abs(x) > 30 and y > 45:
                continue                                                                    # the posts' pegs come up here
            part -= box(x - 4.5, x + 4.5, y - 4.5, y + 4.5, z0 - 1, z1 + 1)
    return part


# ---------------------------------------------------------------- phone holder: any phone
PHONE = dict(w=(62.0, 86.0), t=12.0, hold=70.0)    # widths taken; thickness taken; how far up the back plate goes
PZ = ZC + 3.0                                      # 65: the phone's bottom edge (today 95)
HB = DY - R.BLOCK["half"] - 3.4                    # -55.4: the channel's back face; the back plate behind it ends just
#                                                    in front of the printed gearbox blocks
HF = HB - PHONE["t"] - 1.0                         # the lips' inside
HALF = PHONE["w"][1] / 2 + 11.0                    # 54: the back plate's half width
JAW = dict(t=8.0, z=(PZ + 14.0, PZ + 58.0), lip=3.0)
SLOT_Z = PZ + 36.0                                 # the jaws' screw slot in the back plate


def make_holder():
    part = box(-HALF, HALF, HF - 1.6, HB + 3.0, ZC, PZ) + box(-38, 38, HB, -12, ZC, PZ)     # foot: shelf + flange on the deck
    part += box(-HALF, HALF, HB, HB + 3.0, PZ - 0.1, PZ + PHONE["hold"])                    # back plate
    part += box(-HALF, HALF, HF - 1.6, HF, PZ - 0.1, PZ + 7.0)                              # toe lip
    part -= box(-12, 12, HF - 3, HB, ZC - 1, PZ + 8)                                        # plug slot, open to the front
    part -= box(-22, 22, HB - 1, HB + 4, PZ + 48.0, 300)                                    # open top middle: thumb room
    for sx in (-1, 1):
        part -= box(*sorted((sx * 32.5, sx * 50.0)), HB - 1, HB + 4, SLOT_Z - 1.7, SLOT_Z + 1.7)   # jaw's screw slot
        gx = sorted((sx * (GATE[0] - 5.0), sx * (GATE[0] + 5.0)))
        part += box(*gx, GATE[1] - 5.5, GATE[1] + 5.5, PZ - 0.1, 95.0)                      # post under the gearbox lid's tab
        part += prism_yz([(HB + 2.9, PZ - 0.1), (HB + 2.9, PZ + PHONE["hold"]), (GATE[1] - 6.5, 95.0),
                          (GATE[1] - 5.4, 95.0), (GATE[1] - 5.4, PZ - 0.1)], *gx)           # gusset up the back plate
        part -= D.rod_z(2.05, 89.5, 96, sx * GATE[0], GATE[1])
        part -= D.rod_z(1.7, 0, 100, sx * 30.0, -20.0)                                      # foot screws into the deck
    return part


def make_jaw(sx, phone_w):
    """Sliding jaw: a block beside the phone with a lip over its front edge. One screw from behind, through the back
    plate's slot, into a brass insert in the block."""
    x0 = phone_w / 2 + 0.3
    z0, z1 = JAW["z"]
    jaw = box(x0, x0 + JAW["t"], HF - 1.6, HB, z0, z1) + box(x0 - JAW["lip"], x0 + 0.1, HF - 1.6, HF, z0, z1)
    jaw += box(x0 + 2.0, x0 + JAW["t"] - 2.0, HB - 0.1, HB + 3.0, SLOT_Z - 1.5, SLOT_Z + 1.5)   # key in the slot
    return jaw if sx > 0 else mirror(jaw, Plane.YZ)


def phone(w=S.PH.w, h=S.PH.h, t=S.PH.t):
    return box(-w / 2, w / 2, HF, HF + t, PZ, PZ + h)


# ---------------------------------------------------------------- assembly
BOARDS = {"ESP32 (guess)": (-44.0, -16.0, -4.0, 59.0, 14.0), "L298N board (guess)": (-11.0, 28.0, -9.0, 34.0, 12.0),
          "L298N heat sink (guess)": (2.0, 25.0, 24.5, 34.0, 27.0), "1681309 (guess)": (-10.0, 7.0, 40.0, 62.0, 6.0),
          "R175193 (guess)": (29.0, 46.0, 14.0, 42.0, 5.0)}                  # boxes only: sizes are guesses
def new_robot(phone_w=S.PH.w, phone_h=S.PH.h):
    parts = {"chassis": make_chassis(), "deck": make_deck(), "holder": make_holder()}
    for sx, side in ((1, "R"), (-1, "L")):
        parts[f"jaw {side}"] = make_jaw(sx, phone_w)
        body = (D.rod_x(12.5, FACE - 50, FACE, DY, DZ) + D.rod_x(5.0, FACE - 56, FACE - 50, DY, DZ)
                + D.rod_x(2.0, FACE, FACE + 14, DY, DZ))
        parts[f"motor {side}"] = body if sx > 0 else mirror(body, Plane.YZ)
    parts["battery"] = box(-BAT[0] / 2, BAT[0] / 2, BAY_Y[0] + 1, BAY_Y[0] + 1 + BAT[1], Z0 + BELLY, Z0 + BELLY + BAT[2])
    parts["phone"] = phone(phone_w, phone_h)
    parts["usb plug"] = box(-5.5, 5.5, HF + 0.3, HF + 8.3, PZ - 18, PZ)
    for name, (x0, x1, y0, y1, h) in BOARDS.items():
        parts[name] = box(x0, x1, y0, y1, ZC, ZC + h)
    return parts


def track_meshes(np, sx, pre=""):
    """Chain, sprocket and the two pairs of rollers of one side, as triangles."""
    tl = C.tessellate(make_link())
    out = {}
    for k, (o, yv, zv) in enumerate(chain_frames(sx)):
        m = np.array([(1.0, 0.0, 0.0), yv, zv])
        out[f"{pre}link {sx} {k}"] = tl @ m + np.array(o)
    out[f"{pre}sprocket {sx}"] = _side(np, C.tessellate(sprocket_placed()), sx)
    f = FLANGE
    x_out = CX + W / 2 + f["gap"] + f["t"]
    x_in = CX - W / 2 - f["gap"] - f["t"]
    for i, c in enumerate(((YA, ZA), (YB, ZA))):
        out[f"{pre}roller {sx} {i} a"] = _side(np, C.tessellate(Pos(x_out, *c) * Rot(0, -90, 0) * make_roller()), sx)
        out[f"{pre}roller {sx} {i} b"] = _side(np, C.tessellate(Pos(x_in, *c) * Rot(0, 90, 0) * make_roller()), sx)
        out[f"{pre}pin {sx} {i}"] = _side(np, C.tessellate(D.rod_x(1.45, x_in - 1.0, x_out, *c) + D.rod_x(2.7, x_out, x_out + 1.2, *c)), sx)
    return out


def _side(np, t, sx):
    if sx > 0:
        return t
    t = t.copy()
    t[:, :, 0] *= -1
    return t[:, ::-1]


def gearboxes(np):
    """Both printed arm gearboxes with their motors, where they are today: triangles."""
    out = {}
    parts = {**G.assembly(), **G.bought()}
    for n, p in parts.items():
        t = C.tessellate(p)
        first = n.split()[0]
        key = {"bo": "bo", "can": "can", "sens": "sens", "magnet": "magnet"}.get(first, "gearbox")
        out[f"{key} R {n}"] = t
        out[f"{key} L {n}"] = _side(np, t, -1)
    return out


# ---------------------------------------------------------------- numbers
def weigh(items):
    """items: (grams, centre). Total, centre of mass."""
    total = sum(g for g, _ in items)
    return total, [sum(g * c[i] for g, c in items) / total for i in range(3)]


KNOWN = {"motor": 90.0, "battery": 130.0, "phone": S.PH.mass, "ESP32": 25.0, "L298N": 15.0, "1681309": 5.0, "R175193": 8.0,
         "core": 55.0, "floor": 8.0}
GEARBOX_G = 77.0 + 30.0 + 2.0                      # printed set (sliced) + yellow motor + sensor


def mass_items(parts, link_g, chain_c, n_links):
    items = []
    for n, p in parts.items():
        first = n.split()[0]
        if first in ("usb", "clamp") and n != "clamp pad":
            continue
        g = KNOWN.get(first)
        if g is None and first in ("link",):
            continue
        if g is None:
            g = R.printed_g(p) if first not in ("sprocket", "rear", "front") else 3.0
        c = p.center()
        items.append((g, (c.X, c.Y, c.Z)))
    for sx in (-1, 1):
        items.append((n_links * link_g + 12.0, (sx * chain_c[0], chain_c[1], chain_c[2])))
        items.append((GEARBOX_G, (sx * A.O[0], 5.0, 95.0)))
    return items


def tip(com, half_w, y_lo, y_hi):
    return (math.degrees(math.atan2(half_w - abs(com[0]), com[2])), math.degrees(math.atan2(com[1] - y_lo, com[2])),
            math.degrees(math.atan2(y_hi - com[1], com[2])))


# ---------------------------------------------------------------- a rough clash test (it is a concept, not a gate)
def clashes(new):
    """The new parts against the printed gearboxes (right side; the left is the mirror image), and against each
    other, with the widest phone in the jaws. Shared volume over 2 mm3 is reported."""
    f = FLANGE
    x_out, x_in = CX + W / 2 + f["gap"] + f["t"], CX - W / 2 - f["gap"] - f["t"]
    lk = make_link()
    mine = dict(new, sprocket=sprocket_placed())
    mine["jaw R"], mine["jaw L"], mine["phone"] = make_jaw(1, PHONE["w"][1]), make_jaw(-1, PHONE["w"][1]), phone(PHONE["w"][1], 165.0, 9.0)
    for i, c in enumerate(((YA, ZA), (YB, ZA))):
        mine[f"roller out {i}"] = Pos(x_out, *c) * Rot(0, -90, 0) * make_roller()
        mine[f"roller in {i}"] = Pos(x_in, *c) * Rot(0, 90, 0) * make_roller()
    for k, (o, _yv, zv) in enumerate(chain_frames(1)):
        mine[f"link {k}"] = Plane(origin=o, x_dir=(1, 0, 0), z_dir=zv) * lk
    gear = {**G.assembly(), **{n: q for n, q in G.bought().items() if n.split()[0] in ("bo", "can")}}
    allowed = (("motor", "chassis"), ("motor", "deck"), ("motor", "sprocket"), ("usb", "phone"), ("link", "link"),
               ("link", "sprocket"), ("roller", "roller"), ("L298N", "L298N"))
    bbs = {n: q.bounding_box() for n, q in {**mine, **gear}.items()}
    bad, names, pairs = [], list(mine), 0
    for i, a_ in enumerate(names):
        for b_ in names[i + 1:] + list(gear):
            fa, fb = a_.split()[0], b_.split()[0]
            if any({fa, fb} == set(q) or (fa == fb == q[0] == q[1]) for q in allowed) or not R.near(bbs[a_], bbs[b_]):
                continue
            pa, pb = mine[a_], mine.get(b_, gear.get(b_))
            pairs += 1
            v = R.overlap(pa, pb)
            if v > 2.0:
                bad.append(f"{a_} / {b_}: {v:.0f} mm3")
    print(f"ROUGH CLASH TEST: {pairs} neighbouring pairs; " + ("nothing overlaps" if not bad else "OVERLAPS: " + "; ".join(bad)))
    return bad


def one_piece(new):
    """Every print must be ONE solid: a part that falls into pieces has something hanging in the air."""
    prints = {"chassis": new["chassis"], "deck": new["deck"], "holder": new["holder"], "jaw": new["jaw R"],
              "link": make_link(), "sprocket": make_sprocket(), "roller": make_roller()}
    bad = [f"{n}: {len(q.solids())} pieces" for n, q in prints.items() if len(q.solids()) != 1]
    print("ONE PIECE CHECK: " + ("every print is one solid" if not bad else "IN PIECES: " + "; ".join(bad)))
    if bad:
        raise SystemExit("a print is in pieces: " + "; ".join(bad))


def gearbox_fit(new, old=None):
    """Do the two PRINTED arm gearboxes (frozen parts) still bolt on? Checked on both sides: the two motor-cap screws
    of each base block (free hole in the deck, insert hole with a wall round it in the chassis, the same screw
    reach as today), the block's seat on the deck, the lid tab's screw in the phone holder's post, and that no
    gearbox part, bought part of it or screw shares room with the new body. Returns the list of faults."""
    bad, notes = [], []
    seat_z = ZC + G.FOOT_T                                             # under the cap screw's head, in the block's floor
    tip = seat_z - 20.0                                                # M3x20
    grip = BLOCK_TOP - tip                                             # screw inside the chassis's insert
    if not 3.0 <= grip <= 5.5:
        bad.append(f"cap screw: {grip:.1f} mm in the insert (wants 3 to 5.5)")
    tab = G.screws()["tab (the deck's own screw)"]
    wide = dict(new, **{"jaw R": make_jaw(1, PHONE["w"][1]), "jaw L": make_jaw(-1, PHONE["w"][1]),
                        "phone": phone(PHONE["w"][1], 165.0, 9.0)})
    body = {n: q for n, q in wide.items() if n.split()[0] in ("chassis", "deck", "holder", "jaw", "phone", "motor", "battery")}
    bbs = {n: q.bounding_box() for n, q in body.items()}
    x0, x1, y0, y1 = G.BLOCK
    for sx, side in ((1, "right"), (-1, "left")):
        for cx, cy in CAPS:
            at = (sx * cx, cy)
            if R.overlap(D.rod_z(G.CLEAR_R - 0.2, BLOCK_TOP + R.CAP_GAP, ZC, *at), new["deck"]) > 0.05:
                bad.append(f"{side}: the deck has no free hole at ({at[0]:.0f}, {at[1]:.0f})")
            if R.overlap(D.rod_z(1.9, BLOCK_TOP - 5.3, BLOCK_TOP, *at), new["chassis"]) > 0.05:
                bad.append(f"{side}: the chassis has no insert hole at ({at[0]:.0f}, {at[1]:.0f})")
            ring = D.rod_z(3.6, BLOCK_TOP - 5.3, BLOCK_TOP - 0.2, *at) - D.rod_z(2.1, 0, 100, *at)
            if R.overlap(ring, new["chassis"]) < 0.97 * ring.volume:
                bad.append(f"{side}: thin wall round the insert at ({at[0]:.0f}, {at[1]:.0f})")
        slab = box(*sorted((sx * x0, sx * x1)), y0, y1, ZC - 0.4, ZC) - box(*sorted((sx * G.BLOCK_WIN[0], sx * G.BLOCK_WIN[1])),
                                                                           *G.BLOCK_WIN[2:], 0, 100)
        seat = R.overlap(slab, new["deck"]) / 0.4
        was = R.overlap(slab, old["bridge"]) / 0.4 if old else None
        notes.append(f"{side} block sits on {seat:.0f} mm2 of deck" + (f" (today {was:.0f} on the bridge)" if old else ""))
        if old and seat < 0.9 * was:
            bad.append(f"{side}: the block's seat is smaller than today ({seat:.0f} against {was:.0f} mm2)")
        gate = (sx * GATE[0], GATE[1])
        if R.overlap(D.rod_z(1.6, tab[2] - tab[3], tab[2] - G.TAB_SEAT, *gate), new["holder"]) > 0.05:
            bad.append(f"{side}: no hole for the lid tab's screw in the holder's post")
        ring = D.rod_z(4.0, G.Z1 - 5.0, G.Z1, *gate) - D.rod_z(2.1, 0, 200, *gate)
        if R.overlap(ring, new["holder"]) < 0.97 * ring.volume:
            bad.append(f"{side}: the post under the lid's tab is missing or thin")
        if R.overlap(D.rod_z(3.0, G.Z1, G.Z1 + 0.5, *gate), new["holder"]) > 0.05:
            bad.append(f"{side}: the post stands higher than the tab's underside")
        gear = {**G.assembly(), **G.bought(), **{n: q for n, q in G.screw_solids().items() if n.startswith("screw")}}
        for cx, cy in CAPS:                                            # the cap screws themselves, heads and shanks
            gear[f"cap screw {cy:.0f}"] = D.rod_z(1.45, tip, seat_z, cx, cy) + D.rod_z(G.HEAD_R - 0.2, seat_z + 0.02, seat_z + 3.0, cx, cy)
        for gn, gp in gear.items():
            gp = gp if sx > 0 else mirror(gp, Plane.YZ)
            gb = gp.bounding_box()
            for bn, bp in body.items():
                if R.near(gb, bbs[bn]):
                    v = R.overlap(gp, bp)
                    if v > 1.0:
                        bad.append(f"{side}: gearbox {gn} / {bn}: {v:.0f} mm3")
    print(f"ARM GEARBOX FIT (printed parts, both sides): cap screws M3x20 at ({CAPS[0][0]:.0f}, {CAPS[0][1]:.0f}) and "
          f"({CAPS[1][0]:.0f}, {CAPS[1][1]:.0f}), {grip:.1f} mm into the chassis's inserts; " + "; ".join(notes) + "; lid tab's M3x6 "
          f"{tab[3] - G.TAB_SEAT:.0f} mm into the holder's post at ({GATE[0]:.0f}, {GATE[1]:.0f}, z {G.Z1:.0f}). "
          + ("EVERYTHING FITS" if not bad else "FAULTS: " + "; ".join(bad)))
    return bad


# ---------------------------------------------------------------- pictures
COL = dict(chassis="#e8590c", deck="#f2a03d", holder="#2f9e8f", jaw="#ffd43b", link="#2b2b2b", sprocket="#d6312b",
           roller="#c9ced6", pin="#d6312b", motor="#b9bec5", battery="#1f6fd1", phone="#0f1720", usb="#222222",
           gearbox="#7d8590", bo="#f2c200", can="#b9bec5", sens="#3b7dd8", magnet="#222222", ESP32="#1e8f4e",
           L298N="#b03a2e", R175193="#2e8b57", frame="#8f969e", bridge="#aab0b8", core="#6d737c", floor="#6d737c",
           top="#a3a9b1", clamp="#8f969e", rear="#9a9a9a", front="#9a9a9a", old="#9aa0a8", cut="#f4f1ea")
COL["1681309"] = "#1e8f4e"


def old_key(n):
    first = n.split()[0]
    return "rear " + n if first == "sprocket" else n if first in COL else "old " + n


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    OUT.mkdir(parents=True, exist_ok=True)
    new = new_robot()
    old = A.robot_parts()
    old.pop("usb drop", None)

    # ---- numbers
    link = make_link()
    link_g, old_link_g = link.volume * 1.24 / 1000, D.make_link(S.RT).volume * 1.24 / 1000
    prints = {n: R.printed_g(new[n]) for n in ("chassis", "deck", "holder")}
    prints["2 jaws"] = 2 * R.printed_g(new["jaw R"])
    prints[f"{2 * LINKS} links"] = 2 * LINKS * link_g
    prints["2 sprockets"] = 2 * R.printed_g(make_sprocket())
    prints["8 rollers"] = 8 * R.printed_g(make_roller())
    old_prints = {n: R.printed_g(old[n]) for n in ("frame R", "frame L", "bridge", "core", "floor", "top deck")}
    bb = new["chassis"].bounding_box()
    print(f"TRACK: {LINKS} links a side (today {S.RT.track.links}), far roller at y {YB:.1f}; sprocket {TEETH} teeth, pitch radius "
          f"{RS:.2f}; wrap {WRAP:.0f} deg = {WRAP / 360 * TEETH:.1f} teeth in the chain (today 39 deg = 1.1 of 10)")
    print(f"       tooth tip {TIP - RS:.1f} mm above the joints' circle and {PAD + 1.2 - 0.5:.1f} mm deep in its window "
          f"(today 0.3); chain top over the sprocket at z {DZ + RS + PIN_H + PAD:.1f}: {A.ZB - (DZ + RS + PIN_H + PAD):.1f} under "
          f"the gearbox tubs, {A.ZB - 6 - (DZ + RS + PIN_H + PAD):.1f} under the sensor pins")
    print(f"CHASSIS: {bb.size.X:.0f} x {bb.size.Y:.0f} x {bb.size.Z:.0f} mm on the bed; over the roller flanges the robot is "
          f"{2 * (CX + W / 2 + FLANGE['gap'] + FLANGE['t']):.0f} wide (today 189)")
    print("NEW PRINTS (rough grams): " + ", ".join(f"{n} {g:.0f}" for n, g in prints.items()) + f"; total {sum(prints.values()):.0f}")
    print("TODAY'S BODY (same estimate): " + ", ".join(f"{n} {g:.0f}" for n, g in old_prints.items())
          + f"; total {sum(old_prints.values()):.0f}; 78 links {78 * old_link_g:.0f}")
    t_new, c_new = weigh(mass_items(new, link_g, (CX, 0.0, 22.0), LINKS))
    t_old, c_old = weigh(mass_items(old, old_link_g, (S.TX, 0.0, 22.0), S.RT.track.links))
    a_new = tip(c_new, CX + W / 2, YA, YB)
    a_old = tip(c_old, S.TRACK_OUT, R.REAR[0], R.FRONT[0])
    for name, t, c, a in (("TODAY (with both gearboxes)", t_old, c_old, a_old), ("CLEAN", t_new, c_new, a_new)):
        print(f"{name}: about {t:.0f} g; centre of mass {c[2]:.0f} mm up, {-c[1]:.0f} mm towards the phone end; tips at "
              f"{a[0]:.0f} deg sideways, {a[1]:.0f} deg towards the phone end, {a[2]:.0f} deg towards the other end")
    print(f"phone: bottom edge at z {PZ:.0f} (today 95); a Redmi's top at {PZ + S.PH.h:.0f} (today 234)")

    one_piece(new)
    gearbox_fit(new, old)
    if "--no-checks" not in sys.argv:
        clashes(new)

    # ---- meshes
    gb = gearboxes(np)
    m_new = {n: C.tessellate(p) for n, p in new.items()}
    for sx in (-1, 1):
        m_new.update(track_meshes(np, sx))
    m_new.update(gb)
    m_old = {}
    for n, p in old.items():
        first = n.split()[0]
        m_old[old_key(n)] = C.tessellate(p)
    m_old.update(gb)

    def shifted(m, dy, tag):
        return {f"{n.split()[0]} {tag} {n}": t + np.array((0.0, dy, 0.0)) for n, t in m.items()}

    fig, axes = plt.subplots(2, 3, figsize=(27, 17), facecolor="#f4f1ea")
    both_side = dict(shifted(m_old, 0.0, "a"), **shifted(m_new, 230.0, "b"))
    prints3 = {"chassis": C.tessellate(new["chassis"]),
               "deck": C.tessellate(Pos(185, 8, ZC + Z0) * Rot(0, 180, 0) * new["deck"]),
               "holder": C.tessellate(Pos(-190, 40, Z0 - ZC) * new["holder"]),
               "jaw a": C.tessellate(Pos(-190, -50, Z0 - JAW["z"][0]) * new["jaw R"]),
               "jaw b": C.tessellate(Pos(-190, -50, Z0 - JAW["z"][0]) * new["jaw L"])}
    wide = new_robot(84.0, 164.0)
    hold = {n: C.tessellate(p) for n, p in new.items() if n.split()[0] in ("holder", "jaw", "phone", "deck")}
    hold.update({f"{n.split()[0]} w {n}": C.tessellate(Pos(150, 0, 0) * p) for n, p in wide.items()
                 if n.split()[0] in ("holder", "jaw", "phone", "deck")})
    views = ((m_old, (0.9, -1.25, 0.75), "TODAY: battery box on its hip plates, tall stack, fixed guards at the chain"),
             (m_new, (0.9, -1.25, 0.75), "CLEAN: one chassis, battery low behind the motors, the same two arm gearboxes"),
             (m_new, (-0.9, 1.3, 0.9), "CLEAN from behind: the boards' deck; the battery slides in under it"),
             (both_side, (1.0, 0.0001, 0.02), "side by side, same scale: today (left), clean (right)"),
             (prints3, (0.45, -1.0, 0.95), "the 3 body prints as they lie on the bed: phone holder + jaws, chassis, top deck (upside down)"),
             (hold, (0.25, -1.0, 0.45), "phone holder: two sliding jaws. Left a 70 mm phone, right an 84 mm one"))
    for ax, (what, eye, title) in zip(axes.flat, views):
        C.draw(ax, what, eye, COL)
        ax.set_title(title, fontsize=15)
    fig.suptitle("Rover, cleaned up: look-only concept (nothing here is ready to print)", fontsize=20)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(OUT / "clean_robot.png", dpi=70, facecolor=fig.get_facecolor())
    print("picture:", OUT / "clean_robot.png")

    # ---- track picture
    def cut(p, x):
        return p - box(x, 300, -300, 300, -50, 300)

    lk = make_link()
    cut_new = {"sprocket": C.tessellate(cut(sprocket_placed(), CX)),
               "motor": C.tessellate(D.rod_x(2.0, FACE, FACE + 14, DY, DZ) + D.rod_x(12.5, FACE - 6, FACE, DY, DZ))}
    for k, (o, yv, zv) in enumerate(chain_frames(1)):
        if math.dist(o[1:], (DY, DZ)) < 50:
            cut_new[f"link {k}"] = C.tessellate(cut(Plane(origin=o, x_dir=(1, 0, 0), z_dir=zv) * lk, CX))
    cut_old = {"rear sprocket": C.tessellate(cut(old["sprocket R"], S.TX))}
    for n, p in old.items():
        if n.startswith("link R") and math.dist((p.center().Y, p.center().Z), R.DRIVE) < 46:
            cut_old[n] = C.tessellate(cut(p, S.TX))
    tr_new = track_meshes(np, 1)
    tr_new["chassis"] = m_new["chassis"][m_new["chassis"][:, :, 0].min(axis=1) > 40]
    tr_old = {old_key(n): C.tessellate(p) for n, p in old.items()
              if n in ("frame R", "front idler R") or n.startswith("link R") or n.startswith("pin R")}
    old_l, new_l = D.make_link(S.RT), make_link()
    links = {}
    for k in range(3):
        links[f"link o{k}"] = C.tessellate(Pos(0, k * 10.0, 0) * Rot(0, 180, 0) * old_l)
        links[f"link n{k}"] = C.tessellate(Pos(34, k * 10.0, 0) * Rot(0, 180, 0) * new_l)
        links[f"link p{k}"] = C.tessellate(Pos(0, k * 10.0 + 44, 0) * old_l)
        links[f"link q{k}"] = C.tessellate(Pos(34, k * 10.0 + 44, 0) * new_l)
    wheels3 = {"sprocket new": C.tessellate(Pos(50, 0, 0) * make_sprocket()),
               "old sprocket": C.tessellate(S.make_sprocket_enc()),
               "roller a": C.tessellate(Pos(100, 0, 0) * make_roller()),
               "roller b": C.tessellate(Pos(142, 0, 0) * make_roller()),
               "old idler": C.tessellate(Pos(0, -45, 0) * S.make_short_idler())}
    fig, axes = plt.subplots(2, 3, figsize=(27, 17), facecolor="#f4f1ea")
    views = ((cut_old, (1.0, 0.0001, 0.0001),
              "TODAY, cut down the middle of the chain: 10 teeth, 1.1 of them in the chain,\neach only 0.3 mm into its window"),
             (cut_new, (1.0, 0.0001, 0.0001),
              f"CLEAN, same cut: {TEETH} teeth with round seats, {WRAP / 360 * TEETH:.1f} in the chain,\n"
              f"each {PAD + 0.7:.1f} mm deep, right through the link and its tread pad"),
             (links, (0.5, -1.0, 0.9), "links: today's (left) and the new one (right). Front row: ground side, with\n"
                                       "the tread pad. Back row: inside, with the same click joint"),
             ({n: t for n, t in tr_old.items() if n.split()[0] != "link" or t[:, :, 1].mean() > 38}, (0.7, 1.2, 0.5),
              "TODAY, one end: a toothed idler in a fork, fixed guards rubbing the chain's edges"),
             ({n: t for n, t in tr_new.items() if n.split()[0] != "link" or t[:, :, 1].mean() > 38}, (0.7, 1.2, 0.5),
              "CLEAN, one end: two plain flanged rollers on one pin, the chassis's plate between;\nthe flanges turn with the chain"),
             (wheels3, (0.2, -0.7, 1.0), "wheels as they print: today's sprocket and idler (left); new sprocket, two rollers"))
    for ax, (what, eye, title) in zip(axes.flat, views):
        C.draw(ax, what, eye, COL)
        ax.set_title(title, fontsize=15)
    fig.suptitle("Track, cleaned up: look-only concept", fontsize=20)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(OUT / "clean_track.png", dpi=70, facecolor=fig.get_facecolor())
    print("picture:", OUT / "clean_track.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
