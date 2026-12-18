"""Printed stand-ins for the brass inserts: pivot studs with C-clips, and band spools.

Until the heat-set inserts arrive, every insert pocket (4.1 mm, 5.5 deep) is empty. These parts press into those
pockets instead, and pull out with pliers when the inserts come.

- Pivot stud (8 + 2 spare): its fat end presses hard into the pocket in the hip ear or the foot, a 2.7 mm shank
  sticks out through the link (the link turns freely on it), and a C-clip in the groove keeps the link on. Filling
  the pocket matters: a plain bar through the 3.4 mm holes would float in the empty pocket and bend about 11 mm
  from its support; the stud is held 0.5 mm from the link.
- C-clip (8 + 4 spare): pushed sideways into the stud groove, it spreads past a neck and clicks shut.
Sizes were tuned on printed parts (Bambu A1 mini, PLA): a 3.2 mm shank jammed in the link, 2.9 slid in but did
not turn, 2.7 turns freely.
- Band spool, ear (2 + 1 spare) and link (2 + 1 spare): replaces the M3 band posts. Wrap the rubber band round the
  spool core to shorten it until the leg stands level.

    python cad/temp_pins.py          # checks against the robot at rest, full bump and full droop, then exports
"""
import sys
from pathlib import Path

from build123d import (Align, Box, Circle, Compound, Cylinder, Mesher, Part, Plane, Polygon, Pos, Rot, Vector,
                       export_stl, extrude, mirror)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from layout import leg_pose  # noqa: E402
from params import DEFAULT, Robot  # noqa: E402

PRESS_D = 4.15        # into the 4.1 mm insert pocket; a little tight because printed holes come out small
PRESS_LEN = 5.3       # pocket is 5.5 deep
GUIDE_D, GUIDE_LEN = 3.2, 3.0   # continues into the 3.4 mm screw bore past the pocket
SHANK_D = 2.7         # turns in the link's 3.4 mm hole; printed: 3.2 jammed, 2.9 slid in but did not turn freely
FACE_GAP = 0.5        # pocket face to link (hip boss face 41.5 to link 42; link 48 to foot face 48.5)
LINK_PLAY = 2.3       # link to clip; 0.3 left the link rubbing on the press end
GROOVE_D, GROOVE_W = 2.0, 1.4
END_LAND = 1.5
# The clip snaps: its hole is a touch bigger than the groove so it closes fully, and a neck narrower than the groove
# sits below the hole, so the C wraps ~260 deg and has to spread 0.4 mm to get on or off.
CLIP_T, CLIP_OD, CLIP_ID, CLIP_MOUTH = 1.2, 6.5, 2.05, 1.6
CLIP_NECK_LEN, CLIP_LEAD_W = 1.6, 3.2
# Collar: the same C carried on from the snap layer down to the link, filling the 2.3 mm play that let the link slide
# along the pin and rock. It sits on the 2.7 shank with room (printed holes come out small), and its mouth is wider
# than the shank, so only the 1.2 mm snap layer grips; the collar just takes the link's push on its end face.
CLIP_COLLAR_GAP = 0.3                            # left between collar and link so the link still turns freely
CLIP_COLLAR_LEN = LINK_PLAY - CLIP_COLLAR_GAP    # 2.0: whole clip 3.2 mm = 16 layers at 0.2
CLIP_COLLAR_ID, CLIP_COLLAR_MOUTH = 3.3, 3.0
SPOOL_CORE_D, SPOOL_CORE_LEN = 6.0, 8.0
SPOOL_FLANGE_D, SPOOL_FLANGE_T = 11.0, 1.2
EAR_STEM_D = 8.0
FLAT = {"stud": SHANK_D / 2 - 0.1, "spool": 2.05}   # printed lying down: flat this far below the axis
EXPORT_COUNTS = {"pivot_stud": 10, "c_clip": 12, "spool_ear": 3, "spool_link": 3}


def _rod(d, z0, z1) -> Part:
    return Pos(0, 0, z0) * Cylinder(d / 2, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def _flat(part: Part, below: float) -> Part:
    """Cut a flat along the axis so the part prints lying down without supports."""
    return part - Pos(0, -below - 50, 0) * Box(100, 100, 200)


def shank_len(R: Robot) -> float:
    return FACE_GAP + R.layout.link_t + LINK_PLAY


def make_stud(R: Robot = DEFAULT, press_d: float = PRESS_D) -> Part:
    """Axis +Z, z = 0 at the pocket face, the press end at z < 0."""
    s = shank_len(R)
    p = _rod(GUIDE_D, -PRESS_LEN - GUIDE_LEN, -PRESS_LEN) + _rod(press_d, -PRESS_LEN, 0)
    p += _rod(SHANK_D, 0, s) + _rod(GROOVE_D, s, s + GROOVE_W) + _rod(SHANK_D, s + GROOVE_W, s + GROOVE_W + END_LAND)
    return _flat(p, FLAT["stud"])


def make_clip(R: Robot = DEFAULT, collar: float = CLIP_COLLAR_LEN) -> Part:
    """C opening toward -Y. Snap layer z = 0..CLIP_T in the groove: a straight neck narrower than the groove, then a
    V lead-in. Collar z = -collar..0, toward the link: same outside, bigger bore and mouth, so it never grips."""
    m, neck_end, out = CLIP_MOUTH / 2, -CLIP_ID / 2 - CLIP_NECK_LEN, -CLIP_OD / 2 - 1
    mouth = Polygon((-m, 0), (m, 0), (m, neck_end), (CLIP_LEAD_W / 2, out), (-CLIP_LEAD_W / 2, out), (-m, neck_end),
                    align=None)
    clip = extrude(Circle(CLIP_OD / 2) - Circle(CLIP_ID / 2) - mouth, CLIP_T)
    if collar <= 0:
        return clip
    c = CLIP_COLLAR_MOUTH / 2
    slot = Polygon((-c, 0), (c, 0), (c, -CLIP_OD), (-c, -CLIP_OD), align=None)
    ring = Circle(CLIP_OD / 2) - Circle(CLIP_COLLAR_ID / 2) - slot - mouth   # stays inside the snap layer's outline
    return clip + Pos(0, 0, -collar) * extrude(ring, collar)


def make_spool(R: Robot = DEFAULT, stem: float = 0.0, press_d: float = PRESS_D) -> Part:
    """Axis +Z, z = 0 at the pocket face. `stem` lifts the spool clear of the link plane (ear spool)."""
    p = _rod(press_d, -PRESS_LEN, 0)
    z = 0.0
    if stem:
        p += _rod(EAR_STEM_D, 0, stem)
        z = stem
    p += _rod(SPOOL_FLANGE_D, z, z + SPOOL_FLANGE_T)
    z += SPOOL_FLANGE_T
    p += _rod(SPOOL_CORE_D, z, z + SPOOL_CORE_LEN)
    z += SPOOL_CORE_LEN
    p += _rod(SPOOL_FLANGE_D, z, z + SPOOL_FLANGE_T)
    return _flat(p, FLAT["spool"])


def ear_stem(R: Robot) -> float:
    """The band must run outside the link (x > link face + 0.5), so the ear spool stands off the ear face."""
    L = R.layout
    ear_face = L.body_w / 2 + L.ear_t
    return L.link_x + L.link_t / 2 + 0.5 - ear_face


def mounts(R: Robot = DEFAULT) -> list:
    """(name, builder, origin, outward direction, motion) on the right side, at rest."""
    L = R.layout
    hip_face = L.body_w / 2 + L.ear_t + 1.5
    foot_face = L.link_x + L.link_t / 2 + 0.5
    link_face = L.link_x + L.link_t / 2
    rest = leg_pose(0, R)
    stud = lambda R_: make_stud(R_, press_d=4.08)          # noqa: E731  collision check: no press interference
    out = []
    for i, (y, z) in enumerate((rest.hip_u, rest.hip_l)):
        out.append((f"hip stud {i}", stud, (hip_face, y, z), (1, 0, 0), "static"))
        out.append((f"hip clip {i}", make_clip, (hip_face + shank_len(R), y, z), (1, 0, 0), "static"))
    for i, (y, z) in enumerate((rest.foot_u, rest.foot_l)):
        out.append((f"foot stud {i}", stud, (foot_face, y, z), (-1, 0, 0), "foot"))
        out.append((f"foot clip {i}", make_clip, (foot_face - shank_len(R), y, z), (-1, 0, 0), "foot"))
    ear_face = L.body_w / 2 + L.ear_t
    out.append(("ear spool", lambda R_: make_spool(R_, ear_stem(R_), press_d=4.08), (ear_face, *L.band_post),
                (1, 0, 0), "static"))
    out.append(("link spool", lambda R_: make_spool(R_, 0.0, press_d=4.08), (link_face, *rest.band[1]), (1, 0, 0),
                "lower_link"))
    return out


def _place(part: Part, origin, direction) -> Part:
    # x_dir chosen so the printing flat (local -Y) faces down where it can.
    return Plane(origin=Vector(origin), x_dir=(0, 1, 0), z_dir=Vector(direction)) * part


def check(R: Robot = DEFAULT, tol_mm3: float = 0.5) -> list:
    """Every new part against every robot part at rest, full bump and full droop, both wheels."""
    import assembly
    import parts  # noqa: F401  registers the robot parts
    L = R.layout
    hits = []
    for c in (0.0, L.travel_up, -L.travel_down):
        robot = assembly.place(R, (c, c))
        for name, builder, origin, direction, kind in mounts(R):
            new = assembly.motion(R, c, kind) * _place(builder(R), origin, direction)
            for side, part in (("R", new), ("L", mirror(new, Plane.YZ))):
                for other in robot:
                    if other.side not in (side, "C"):
                        continue
                    v = assembly._overlap(part, other.part)
                    if v > tol_mm3:
                        hits.append((c, f"{name}_{side}", f"{other.name}_{other.side}", round(v, 2)))
    return hits


def print_orient(part: Part, name: str = "") -> Part:
    """Lay a part on its flat (local -Y) with its axis along X. The clip stands on its snap layer, collar up, so the
    collar's bigger bore and mouth sit on solid layers below and nothing overhangs."""
    if name == "c_clip":
        up = Rot(180, 0, 0) * part
        bb = up.bounding_box()
        return Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * up
    laid = Rot(90, 0, 0) * part          # local -Y (the flat) goes to -Z, the axis lies along Y
    lb = laid.bounding_box()
    return Pos(-lb.center().X, -lb.center().Y, -lb.min.Z) * laid


def builders(R: Robot = DEFAULT) -> dict:
    return {"pivot_stud": make_stud(R), "c_clip": make_clip(R), "spool_ear": make_spool(R, ear_stem(R)),
            "spool_link": make_spool(R, 0.0)}


def export(R: Robot = DEFAULT, out: Path = None, only: tuple = ()) -> Path:
    """`only` = part names: writes a plate of just those, e.g. a reprint of the studs and clips."""
    out = out or Path(__file__).resolve().parent.parent / "out" / "temp_pins"
    out.mkdir(parents=True, exist_ok=True)
    placed, x, y, row_h = [], 0.0, 0.0, 0.0
    for name, part in builders(R).items():
        if only and name not in only:
            continue
        part = print_orient(part, name)
        export_stl(part, str(out / f"{name}.stl"))
        bb = part.bounding_box()
        for _ in range(EXPORT_COUNTS[name]):
            if x + bb.size.X > 120:
                x, y, row_h = 0.0, y + row_h + 4, 0.0
            placed.append(Pos(x + bb.size.X / 2, y + bb.size.Y / 2, 0) * part)
            x += bb.size.X + 4
            row_h = max(row_h, bb.size.Y)
        x, y, row_h = 0.0, y + row_h + 6, 0.0
    plate = Compound(placed)
    bb = plate.bounding_box()
    plate = Pos(90 - bb.center().X, 90 - bb.center().Y, 0) * plate
    stem = "_".join(only) + "_plate" if only else "temp_pins_plate"
    export_stl(plate, str(out / f"{stem}.stl"))
    mesher = Mesher()
    for i, p in enumerate(plate.solids()):
        mesher.add_shape(p, part_number=str(i))
    mesher.write(str(out / f"{stem}.3mf"))
    return out


if __name__ == "__main__":
    hits = check()
    for h in hits:
        print("HIT", h)
    print("checks:", "all clear at rest, +25 mm and -10 mm" if not hits else f"{len(hits)} collisions")
    export(only=("pivot_stud", "c_clip"))
    export(only=("c_clip",))
    path = export()
    print("written to", path)
    for f in sorted(path.iterdir()):
        print(f"  {f.name:28s} {f.stat().st_size / 1024:7.1f} kB")
