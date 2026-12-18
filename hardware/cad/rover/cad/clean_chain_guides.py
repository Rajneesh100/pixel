"""LOOK-ONLY: can the chain carry its own guide? Three ways to keep the chain on the rollers, side by side.
Writes out/clean/clean_chain.png.

    uv run python cad/clean_chain_guides.py     # --no-checks skips the clash test of version C

A  flanged rollers (the clean concept as drawn so far): plain links, the rollers' flanges stand beside the chain.
B  centre fin: every link carries a fin that runs between the two rollers, as on a tank. Drawn only to show why it
   was not chosen: the links print standing on their side, so one side of a fin in the middle has to be a 45 degree
   ramp, and the fin takes the place of the sprocket's tooth and window.
C  edge horns: every link carries one horn on one edge; links of two mirrored kinds alternate, so there is a row of
   horns along each edge of the chain. Plain rollers run between the rows. The middle of the link stays free: same
   window, same sprocket as A. The chassis's underside is 2 mm higher so the horns pass under it.
"""
import math
import sys

import numpy as np
from build123d import Plane, Pos, Rot

import clean_concept as K
import clean_roller_picture as P

C, D, R, S, box, prism_yz = K.C, K.D, K.R, K.S, K.box, K.prism_yz
END = (K.YB, K.ZA)
HW = K.W / 2
MID = K.RPL * math.cos(math.pi / 10) + K.PIN_H     # 18.69: roller axle above a wrapped link's ground face, mid link
DRUM = MID - K.R_ROLL                              # 5.11: the drum's surface in the link's own height, mid link
A_Z0 = K.Z0

# ---- version C: edge horns
HORN = dict(t=1.6, top=9.2, y=(-2.1, 2.0), y_top=1.2)      # thickness at the edge, top height, length at foot and top
RAISE = 2.0                                                # the chassis's underside goes up this much for the horns
DRUM_C = (3.9, 8.0)                                        # a plain roller, from the plate out to the horns' row
BAR_C = (K.CX - 7.8, K.CX + 7.8, K.BAR[2])                 # the bar inside the loop, narrow enough to pass between
# ---- version B: centre fin
FIN = dict(top=8.9, square=3.5, flat=-1.2)                 # top height; the square face; where the ramp meets the top


def horn(side):
    """The horn alone, standing on the edge `side` (+1 or -1) of A's link. The link prints standing on that edge."""
    h = HORN
    pts = [(h["y"][0], 1.0), (h["y"][1], 1.0), (h["y_top"], h["top"]), (-h["y_top"], h["top"])]
    x0, x1 = sorted((side * (HW - h["t"]), side * HW))
    return prism_yz(pts, x0, x1)


def horn_link(side):
    return K.make_link() + horn(side)


def closed_link():
    """A's link with its window filled in."""
    wx, wy = K.WINDOW
    link = K.make_link() + box(-wx / 2 - wy / 2 - 0.2, wx / 2 + wy / 2 + 0.2, -wy / 2 - 0.2, 2.0, -K.PAD, 1.2)
    return link + box(-wx / 2 - wy / 2 - 0.2, wx / 2 + wy / 2 + 0.2, 1.9, wy / 2 + 0.2, -K.PAD, S.SNAP["thin"])


def fin():
    """The fin alone, in the middle of the link: square face on +x, a 45 degree ramp on -x (the side that is
    underneath as the link prints), so nothing hangs. It stands where the tooth went through."""
    f = FIN
    foot = f["flat"] - (f["top"] - 1.19)
    body = S.prism_xz([(foot, 1.19), (f["flat"], f["top"]), (f["square"], f["top"]), (f["square"], 1.19)], -2.1, 2.0)
    taper = prism_yz([(-2.1, 1.0), (2.0, 1.0), (1.2, f["top"] + 0.5), (-1.2, f["top"] + 0.5)], -HW, HW)
    return body & taper


def fin_link():
    return closed_link() + fin()


def plain_roller(length):
    out = D.rod_z(K.R_ROLL, 0, length)
    for k in range(5):
        out -= Rot(0, 0, k * 72) * D.rod_z(2.6, -1, 30, 8.2, 0)
    return out - D.rod_z(1.8, -1, 30)


def end_parts(drum, plate):
    """One pair of plain rollers on its pin, with the piece of chassis that carries it."""
    a, b = drum
    r = plain_roller(b - a)
    return {"roller outer": Pos(K.CX + b, *END) * Rot(0, -90, 0) * r,
            "rollerb inner": Pos(K.CX - b, *END) * Rot(0, 90, 0) * r,
            "pin": D.rod_x(1.45, K.CX - b - 1.0, K.CX + b, *END) + D.rod_x(2.7, K.CX + b, K.CX + b + 1.2, *END),
            "chassis plate": plate}


def chain(make, near=lambda o: True, sx=1):
    """Links on the right track: make(k) gives link number k."""
    return {f"link {k}": Plane(origin=o, x_dir=(1, 0, 0), z_dir=zv) * make(k)
            for k, (o, _yv, zv) in enumerate(K.chain_frames(sx)) if near(o)}


def plate_piece():
    yb1 = K.YB - K.FLANGE["r"] - 2.0
    return K._blade(END, yb1) + box(K.BAR[0], K.BAR[1], yb1 - 14, yb1, K.Z0, K.Z0 + K.BAR[2])


def clash_c(chassis, new, links):
    """Version C, right side: every link against the chassis, deck, rollers, pins, motor and the printed gearbox."""
    drum = plain_roller(DRUM_C[1] - DRUM_C[0])
    fixed = {"chassis": chassis, "deck": new["deck"], "motor": new["motor R"]}
    for i, c in enumerate(((K.YA, K.ZA), (K.YB, K.ZA))):
        fixed[f"roller out {i}"] = Pos(K.CX + DRUM_C[1], *c) * Rot(0, -90, 0) * drum
        fixed[f"roller in {i}"] = Pos(K.CX - DRUM_C[1], *c) * Rot(0, 90, 0) * drum
        fixed[f"pin {i}"] = (D.rod_x(1.45, K.CX - DRUM_C[1] - 1.0, K.CX + DRUM_C[1], *c)
                             + D.rod_x(2.7, K.CX + DRUM_C[1], K.CX + DRUM_C[1] + 1.2, *c))
    fixed.update({f"gearbox {n}": q for n, q in K.G.assembly().items()})
    fixed.update({f"gearbox {n}": q for n, q in K.G.bought().items() if n.split()[0] in ("bo", "can")})
    bbs = {n: q.bounding_box() for n, q in {**fixed, **links}.items()}
    bad, pairs = [], 0
    for ln, lk in links.items():
        for fn, fp in fixed.items():
            if not R.near(bbs[ln], bbs[fn]):
                continue
            pairs += 1
            v = R.overlap(lk, fp)
            if v > 2.0:
                bad.append(f"{ln} / {fn}: {v:.0f} mm3")
    spr = K.sprocket_placed()
    sb = spr.bounding_box()
    plain = chain(lambda k: PLAIN)
    on_spr = [n for n in links if R.near(bbs[n], sb)]
    with_horn = sum(R.overlap(links[n], spr) for n in on_spr)
    without = sum(R.overlap(plain[n], spr) for n in on_spr)
    names = list(links)
    bend_h = sum(R.overlap(links[a], links[b]) for a, b in zip(names, names[1:] + names[:1]))
    bend_p = sum(R.overlap(plain[a], plain[b]) for a, b in zip(names, names[1:] + names[:1]))
    print(f"CLASH TEST, version C: {pairs} link-to-part pairs; " + ("nothing overlaps" if not bad else "OVERLAPS: " + "; ".join(bad)))
    print(f"   links on the sprocket share {with_horn:.1f} mm3 with it, plain links {without:.1f} (the horns add "
          f"{with_horn - without:.1f}); neighbouring links share {bend_h:.1f} mm3 round the whole loop, plain links {bend_p:.1f}")
    if with_horn - without > 1.0 or bend_h - bend_p > 1.0:
        bad.append("the horns touch the sprocket or the next link")
    return bad


PLAIN = None


def main():
    global PLAIN
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    K.OUT.mkdir(parents=True, exist_ok=True)
    y, z = END
    PLAIN = K.make_link()
    link_r, link_l, link_fin = horn_link(1), horn_link(-1), fin_link()
    for n, q in (("horn link", link_r), ("fin link", link_fin)):
        if len(q.solids()) != 1:
            raise SystemExit(f"{n} is in {len(q.solids())} pieces")

    # ---- A, as drawn so far (before the chassis is changed for the horns)
    a_end = P.parts()
    a_links = chain(lambda k: PLAIN, lambda o: abs(o[1] - y) < 9.0 or o[1] > y)
    a_roll_g = 8 * R.printed_g(K.make_roller())
    a_chassis_g = R.printed_g(K.make_chassis())

    # ---- C: underside 2 mm up, narrower bar
    K.Z0 = A_Z0 + RAISE
    K.BAR = BAR_C
    chassis = K.make_chassis()
    if len(chassis.solids()) != 1:
        raise SystemExit(f"version C's chassis is in {len(chassis.solids())} pieces")
    new = K.new_robot()
    c_end = end_parts(DRUM_C, plate_piece())
    kinds = lambda k: link_r if k % 2 == 0 else link_l
    c_all = chain(kinds)
    b_end = end_parts((3.9, 9.5), plate_piece())

    g = lambda q: q.volume * 1.24 / 1000
    c_roll_g = 8 * R.printed_g(plain_roller(DRUM_C[1] - DRUM_C[0]))
    print(f"LINK: plain {g(PLAIN):.2f} g, with an edge horn {g(link_r):.2f} g, with a centre fin {g(link_fin):.2f} g "
          f"(78 links: {78 * g(PLAIN):.0f} / {78 * g(link_r):.0f} / {78 * g(link_fin):.0f} g)")
    print(f"ROLLERS, 8: flanged {a_roll_g:.0f} g, plain for the horns {c_roll_g:.0f} g; chassis {a_chassis_g:.0f} -> "
          f"{R.printed_g(chassis):.0f} g")
    print(f"GUIDE: flange stands {K.FLANGE['r'] - K.R_ROLL:.1f} mm up the chain's edge; a horn overlaps the roller's end "
          f"by {HORN['top'] - DRUM:.1f} mm, the fin's square face by {FIN['top'] - DRUM:.1f} mm; horn top "
          f"{K.Z0 - K.PAD - HORN['top']:.1f} mm under the chassis on the ground run")
    print(f"WIDTH over the tracks: flanged rollers {2 * (K.CX + HW + K.FLANGE['gap'] + K.FLANGE['t']):.0f} mm, horns or "
          f"fin {2 * (K.CX + HW):.0f} mm; chassis underside {A_Z0:.1f} -> {K.Z0:.1f} mm above the ground")
    print("version C, ", end="")
    if K.gearbox_fit(new):
        raise SystemExit("version C: the printed arm gearboxes do not fit")
    if "--no-checks" not in sys.argv:
        clash_c(chassis, new, c_all)

    # ---- picture: links mid grey, each guide in its own colour
    COL = dict(P.COL, link="#555b64", horn="#ffc21a", fin="#19b5a0", flange="#ffc21a")
    frames = K.chain_frames(1)
    on = lambda k, q: Plane(origin=frames[k][0], x_dir=(1, 0, 0), z_dir=frames[k][2]) * q
    low = min(range(len(frames)), key=lambda k: math.dist(frames[k][0][1:], (y, K.PIN_H + K.PAD)))    # under the axle
    high = min(range(len(frames)), key=lambda k: math.dist(frames[k][0][1:], (y, 2 * z - K.PIN_H - K.PAD)))
    step = 1 if frames[(low + 1) % len(frames)][0][1] > frames[low][0][1] else -1    # towards the far end
    fig, axes = plt.subplots(2, 3, figsize=(30, 20), facecolor="#f4f1ea")

    def cut_view(ax, end, pieces, title, notes):
        """Rollers, pin and plate cut through the pin; the link under the axle and the one over it cut through their
        own middles; the next link along (behind the cut) left whole. pieces(k): {colour name: solid} for link k."""
        here = {n: q - box(-300, 300, -300, y, -50, 300) for n, q in end.items()}
        for k in (low, high):
            for n, q in pieces(k).items():
                here[f"{n} {k}"] = on(k, q) - box(-300, 300, -300, frames[k][0][1], -50, 300)
        for n, q in pieces(low + step).items():
            here[f"{n} behind"] = on((low + step) % len(frames), q)
        here = {n: q for n, q in here.items() if q.volume > 0.5}
        C.draw(ax, {n: C.tessellate(q) for n, q in here.items()}, (0.0001, -1.0, 0.0001), COL)
        ax.axhline(0.0, color="#8a8478", lw=2.5, zorder=0)
        for at, text, off in notes:
            P.label(ax, at, text, off)
        ax.set_aspect("equal", adjustable="datalim")
        ax.margins(0.3, 0.28)
        ax.set_title(title, fontsize=21)

    closed, the_fin = closed_link(), fin()
    c_pieces = lambda k: {"link": PLAIN, "horn": horn(1 if k % 2 == 0 else -1)}
    side_low = 1 if low % 2 == 0 else -1                       # which edge the cut link's horn is on

    # 1: the three links, inner side up
    ax, eye = axes[0][0], (0.55, -1.0, 0.85)
    rows = {}
    for k in range(4):
        rows[f"link a{k}"] = Pos(0, k * 10.0, 0) * PLAIN
        rows[f"link b{k}"] = Pos(30, k * 10.0, 0) * closed
        rows[f"fin b{k}"] = Pos(30, k * 10.0, 0) * the_fin
        rows[f"link c{k}"] = Pos(60, k * 10.0, 0) * PLAIN
        rows[f"horn c{k}"] = Pos(60, k * 10.0, 0) * horn(1 if k % 2 == 0 else -1)
    C.draw(ax, {n: C.tessellate(q) for n, q in rows.items()}, eye, COL)
    pr = P.project(eye)
    P.label(ax, pr((-4, 0, 0)), "A: plain link\n(the rollers' flanges\nguide it)", (-60, -120))
    P.label(ax, pr((30, 0, 0)), "B: a fin in the middle,\nno window", (0, -150))
    P.label(ax, pr((64, 0, 0)), "C: a horn on one edge,\nleft and right links\ntaking turns", (90, -130))
    P.label(ax, pr((60 + HW - 0.8, 20, HORN["top"])), "horn", (90, 70))
    P.label(ax, pr((31.0, 30, FIN["top"])), "fin", (-10, 120))
    P.label(ax, pr((0, 30, 1.2)), "window for the\nsprocket's tooth", (-130, 110))
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.12, 0.32)
    ax.set_title("The three links, inner side up (4 joined of each)", fontsize=21)

    # 2-4: cut through the roller pin
    cut_view(axes[0][1], a_end, lambda k: {"link": PLAIN},
             "A. Flanged rollers (as drawn so far):\nthe guide is on the rollers",
             [((P.X_OUT - 0.8, z - K.FLANGE["r"] + 4), "flange, 5.2 mm up\nthe chain's edge,\nboth sides", (160, -20)),
              ((K.CX + 6, 2.2), "plain link", (150, -90)),
              ((K.CX, 4.2), "window: the sprocket's\ntooth goes through here", (-170, -100))])
    cut_view(axes[0][2], b_end, lambda k: {"link": closed, "fin": the_fin},
             "B. Centre fin, as on a tank: NOT chosen",
             [((K.CX + FIN["square"], K.PAD + 7.0), "square face against\nthe roller's end:\nholds well", (190, 10)),
              ((K.CX - 4.2, K.PAD + 4.6), "this side must be a 45 degree\nramp or the link cannot be\nprinted: the chain can\nclimb up it", (-200, 20)),
              ((K.CX + 1.0, K.PAD + 1.0), "no window left: the fin stands\nwhere the tooth went through", (120, -110))])
    cut_view(axes[1][0], c_end, c_pieces,
             "C. Edge horns: the guide is on the chain,\nthe middle stays free for the sprocket",
             [((K.CX + side_low * (HW - 0.8), K.PAD + 7.0), "horn: square on both\nsides, 4 mm against\nthe roller's end", (side_low * 190, 10)),
              ((K.CX - side_low * (HW - 0.8), K.PAD + 8.5), "the next link's horn is\non the other edge", (-side_low * 190, 40)),
              ((K.CX + side_low * 6.0, z + 8), "plain roller,\nno flange", (side_low * 180, 120)),
              ((K.CX, 4.2), "same window and\nsame sprocket as A", (-side_low * 60, -110))])

    # 5: version C, one end put together
    ax, eye = axes[1][1], (1.0, 0.9, 0.5)
    whole = dict(c_end)
    for k, (o, _yv, _zv) in enumerate(frames):
        if o[1] > y - 34:
            for n, q in c_pieces(k).items():
                whole[f"{n} {k}"] = on(k, q)
    C.draw(ax, {n: C.tessellate(q) for n, q in whole.items()}, eye, COL)
    pr = P.project(eye)
    P.label(ax, pr((K.CX + DRUM_C[1], y, z + 6)), "plain roller: nothing\nsticks out past the chain", (190, 170))
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.3, 0.3)
    ax.set_title("C put together: the far end of the right track.\nA row of horns runs along each edge of the chain", fontsize=21)

    # 6: how C's two links print
    ax, eye = axes[1][2], (0.7, -1.0, 0.6)
    bed = {"ghost bed": box(-16, 32, -10, 10, -0.6, 0.0)}
    for tag, x, turn, side in (("r", 0.0, 90, 1), ("l", 18.0, -90, -1)):
        bed[f"link {tag}"] = Pos(x, 0, HW) * Rot(0, turn, 0) * PLAIN
        bed[f"horn {tag}"] = Pos(x, 0, HW) * Rot(0, turn, 0) * horn(side)
    C.draw(ax, {n: C.tessellate(q) for n, q in bed.items()}, eye, COL)
    pr = P.project(eye)
    P.label(ax, pr((-HORN["top"] + 1, 0, 0.8)), "the horn lies on the bed:\nnothing hangs", (-150, -100))
    P.label(ax, pr((18, 0, 2 * HW)), "the mirrored kind stands\non its other edge", (160, 100))
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.3, 0.35)
    ax.set_title("C's two links as they print: each stands on its horn edge", fontsize=21)

    fig.suptitle("Can the chain carry its own guide? Three versions, look-only (nothing here is ready to print)", fontsize=25)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    path = K.OUT / "clean_chain.png"
    fig.savefig(path, dpi=60, facecolor=fig.get_facecolor())
    print("picture:", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
