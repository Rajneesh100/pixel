"""LOOK-ONLY: how one pair of rollers sits at a track end in the clean concept. Writes out/clean/clean_roller.png.

    uv run python cad/clean_roller_picture.py

Three views of the right track's far end: pulled apart along the pin, cut through the pin, and put together.
"""
import sys

import numpy as np
from build123d import Plane, Pos, Rot

import clean_concept as K

C, D, box = K.C, K.D, K.box
END = (K.YB, K.ZA)                                  # the far end's axle: along the robot, height
F = K.FLANGE
X_OUT = K.CX + K.W / 2 + F["gap"] + F["t"]          # outer roller's outside face
X_IN = K.CX - K.W / 2 - F["gap"] - F["t"]           # inner roller's inside face
COL = dict(K.COL, rollerb="#aeb5bf", ghost="#d9d5cc")


def parts():
    yb1 = K.YB - F["r"] - 2.0
    plate = K._blade(END, yb1) + box(K.BAR[0], K.BAR[1], yb1 - 14, yb1, K.Z0, K.Z0 + K.BAR[2])
    return {"roller outer": Pos(X_OUT, *END) * Rot(0, -90, 0) * K.make_roller(),
            "rollerb inner": Pos(X_IN, *END) * Rot(0, 90, 0) * K.make_roller(),
            "pin": D.rod_x(1.45, X_IN - 1.0, X_OUT, *END) + D.rod_x(2.7, X_OUT, X_OUT + 1.2, *END),
            "chassis plate": plate}


def links(near):
    lk = K.make_link()
    return {f"link {k}": Plane(origin=o, x_dir=(1, 0, 0), z_dir=zv) * lk
            for k, (o, _yv, zv) in enumerate(K.chain_frames(1)) if near(o)}


def project(eye):
    v = -np.asarray(eye, float) / np.linalg.norm(eye)
    right = np.cross(v, (0, 0, 1))
    right /= np.linalg.norm(right)
    up = np.cross(right, v)
    return lambda p: (float(np.dot(p, right)), float(np.dot(p, up)))


def label(ax, at, text, offset, ha="center"):
    ax.annotate(text, xy=at, xytext=offset, textcoords="offset points", ha=ha, va="center", fontsize=17,
                arrowprops=dict(arrowstyle="-|>", color="#222", lw=1.6, shrinkA=2, shrinkB=1),
                bbox=dict(boxstyle="round,pad=0.35", fc="#fffdf5", ec="#888", lw=0.8))


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    K.OUT.mkdir(parents=True, exist_ok=True)
    p = parts()
    y, z = END
    fig = plt.figure(figsize=(24, 19), facecolor="#f4f1ea")
    gs = fig.add_gridspec(2, 2, height_ratios=(1.0, 1.35))
    axes = [fig.add_subplot(gs[0, :]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])]

    # 1: pulled apart along the pin
    ax, eye = axes[0], (0.45, -1.0, 0.4)
    gap = {"pin": 56.0, "roller outer": 26.0, "chassis plate": 0.0, "rollerb inner": -26.0}
    C.draw(ax, {n: C.tessellate(Pos(gap[n], 0, 0) * q) for n, q in p.items()}, eye, COL)
    pr = project(eye)
    label(ax, pr((X_OUT + 56 - 12, y, z)), "pin: one plain 2.9 mm rod\nwith a head. It goes through\nboth rollers and the plate", (150, 110))
    label(ax, pr((X_OUT + 26, y, z + F["r"])), "outer roller", (20, 70))
    label(ax, pr((X_OUT + 26, y, z - F["r"] + 1)), "flange: stands beside\nthe chain's edge", (40, -90))
    label(ax, pr((K.CX, y, z + K.BLADE_R)), "plate of the chassis\n(7 mm, does not move)", (0, 110))
    label(ax, pr((X_IN - 26, y, z + F["r"])), "inner roller (the same\npart, turned round)", (-60, 70))
    label(ax, pr((X_IN - 26 + F["t"] + 3.5, y, z - K.R_ROLL)), "drum: the chain\nrides on this", (40, -90))
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.05, 0.5)
    ax.set_title("1. Pulled apart: roller, chassis plate, roller, pin", fontsize=21)

    # 2: cut through the pin, seen from the phone end
    ax = axes[1]
    cut = box(-300, 300, -300, y, -50, 300)
    here = {n: q - cut for n, q in p.items()}
    here.update({n: q - cut for n, q in links(lambda o: abs(o[1] - y) < 9.0 or o[1] > y).items()})
    here = {n: q for n, q in here.items() if q.volume > 0.5}
    C.draw(ax, {n: C.tessellate(q) for n, q in here.items()}, (0.0001, -1.0, 0.0001), COL)
    ax.axhline(0.0, color="#8a8478", lw=2.5, zorder=0)
    ax.text(X_IN - 14, -1.6, "ground", fontsize=13, color="#6a6458", va="top")
    label(ax, (X_OUT + 0.6, z), "pin (red): stands in the plate;\nboth rollers spin on it", (150, 70))
    label(ax, (K.CX, z + 5.5), "chassis plate:\ndoes not move", (-10, 235))
    label(ax, (K.CX + 6.5, z + 9), "outer roller:\nturns", (165, 150))
    label(ax, (K.CX - 6.5, z + 9), "inner roller:\nturns", (-175, 150))
    label(ax, (X_OUT - 0.8, z - F["r"] + 4), "flange: 5 mm up the\nchain's edge, turns\nwith the chain", (150, -20))
    label(ax, (X_IN + 0.8, z - F["r"] + 4), "flange", (-120, -10))
    label(ax, (K.CX + 5, 3.4), "chain link, cut: it lies on\nthe two drums, between\nthe two flanges", (175, -95))
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.3, 0.32)
    ax.set_title("2. Cut through the pin, seen from the phone end.\nNothing that touches the chain stands still", fontsize=21)

    # 3: put together
    ax, eye = axes[2], (1.0, 0.9, 0.5)
    whole = dict(p)
    whole.update(links(lambda o: o[1] > y - 34))
    C.draw(ax, {n: C.tessellate(q) for n, q in whole.items()}, eye, COL)
    pr = project(eye)
    label(ax, pr((X_OUT + 1.2, y, z)), "the pin's head", (190, -70))
    label(ax, pr((X_OUT, y + 12, z + 10)), "the roller turns with the chain,\nlike a wheel: no sliding", (120, 190))
    label(ax, pr((K.CX, y - 30, 3.0)), "chain", (-40, -90))
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.3, 0.3)
    ax.set_title("3. Put together: the far end of the right track", fontsize=21)

    fig.suptitle("Clean concept, one track end: two plain rollers on one pin (look-only, nothing here is ready to print)",
                 fontsize=24)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    path = K.OUT / "clean_roller.png"
    fig.savefig(path, dpi=70, facecolor=fig.get_facecolor())
    print("picture:", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
