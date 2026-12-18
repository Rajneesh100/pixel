"""Exports printable STL/STEP, the whole-robot STEP, PRINT_LIST.md and MEASURE.md into balancer/out/."""
import re
from collections import Counter
from pathlib import Path

from build123d import CenterOf, Compound, Location, Plane, Pos, Rot, export_step, export_stl, mirror

import assembly
import bought
import layout
import parts  # noqa: F401
from params import DEFAULT, Robot
from parts import clamp, core, foot, leg, shell, tray, wheel

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "out"

FLAT = Location()
OUTER_FACE_DOWN = Rot(0, 90, 0)
INNER_FACE_DOWN = Rot(0, -90, 0)
UPSIDE_DOWN = Rot(180, 0, 0)
ON_SIDE = Rot(90, 0, 0)

# name, builder(R, registry), print orientation, sided, copies per side, how it lies on the bed
PARTS = [
    ("core", core.make_core, UPSIDE_DOWN, False, 1, "upside down: rim and ear tops on the bed, no floor, nothing bridged"),
    ("floor", core.make_floor, UPSIDE_DOWN, False, 1, "flat, battery side down, tabs on the bed"),
    ("link", leg.make_link, OUTER_FACE_DOWN, True, 2, "flat, outer face down"),
    ("foot", foot.make_foot, OUTER_FACE_DOWN, True, 1, "plate outer face down, collar up"),
    ("encoder arm", foot.make_encoder_arm, OUTER_FACE_DOWN, True, 1, "sensor plate down"),
    ("wheel", wheel.make_wheel, INNER_FACE_DOWN, True, 1, "web side down, magnet boss up"),
    ("tray", tray.make_tray, FLAT, False, 1, "floor down"),
    ("lid", tray.make_lid, FLAT, False, 1, "flat, cable clips up"),
    ("clamp base", clamp.make_base, FLAT, False, 1, "flat bottom down"),
    ("phone jaw", clamp.make_jaw, ON_SIDE, True, 1, "on its side, channel horizontal"),
    ("phone pads", clamp.make_pads, OUTER_FACE_DOWN, True, 1, "flat back down"),
    ("shell", shell.make_shell, UPSIDE_DOWN, True, 1, "upside down, top on the bed"),
]
# walls, infill pattern, infill %: gyroid is strong in every direction, so every load path uses it
INFILL = {
    "core": (5, "gyroid", 35), "floor": (3, "gyroid", 25), "link": (4, "gyroid", 50), "foot": (5, "gyroid", 40),
    "encoder arm": (4, "gyroid", 30), "wheel": (4, "gyroid", 40), "tray": (4, "gyroid", 20),
    "lid": (4, "gyroid", 25), "clamp base": (4, "gyroid", 35), "phone jaw": (4, "gyroid", 40),
    "phone pads": (3, "rectilinear", 100), "shell": (3, "rectilinear", 100),
}
PRINTED = [(n, b, o) for n, b, o, *_ in PARTS]
PRINT_INFO = {n: rest for n, _, _, *rest in PARTS}

MODULES = (core, leg, foot, wheel, tray, clamp, shell)
PRINTED_NAMES = {"core", "floor", "upper link", "lower link", "foot", "encoder arm", "wheel", "tray", "lid",
                 "clamp base", "phone jaw", "phone pads", "shell"}
REPLACED_LUMPS = {"phone clamp", "tray + lid", "core body", "links", "foot block", "encoder arm + AS5600", "wheel",
                  "shell"}
SOLID_PARTS = {"shell"}
AS5600_G = 3.0
GRAMS_PER_HOUR = 15.0


def grams(part, R: Robot = DEFAULT, solid: bool = False) -> float:
    F = R.fasteners
    return part.volume / 1000 * F.pla_density * (1.0 if solid else F.fill_factor)


def fastener_totals() -> Counter:
    t = Counter()
    for m in MODULES:
        t.update(m.FASTENERS)
    for k in ("m3x20", "m3x6", "insert", "m3x20_optional", "insert_optional"):
        t.setdefault(k, 0)
    return t


def mass_table(R: Robot = DEFAULT) -> list:
    """layout.masses with every printed part replaced by its CAD mass and centre of mass."""
    items = [m for m in layout.masses(R) if m[0] not in REPLACED_LUMPS]
    for p in assembly.place(R):
        if p.name in PRINTED_NAMES:
            c = p.part.center(CenterOf.MASS)
            items.append((p.name, grams(p.part, R, p.name in SOLID_PARTS), (c.X, c.Y, c.Z)))
        elif p.name == "AS5600":
            c = p.part.center(CenterOf.BOUNDING_BOX)
            items.append(("AS5600", AS5600_G, (c.X, c.Y, c.Z)))
    return items


def _measure_lines() -> list:
    rows = []
    for line in (Path(__file__).parent / "params.py").read_text().splitlines():
        m = re.match(r"\s*(\w+):\s*\w+\s*=\s*(.+?)\s*#\s*MEASURE\s*(.*)", line)
        if m:
            rows.append(m.groups())
    return rows


def robot_variants(part, sided: bool) -> dict:
    return {"_R": part, "_L": mirror(part, Plane.YZ)} if sided else {"": part}


def bed_variants(part, orient, sided: bool) -> dict:
    """Rotated for printing; the left copy is mirrored after rotating so the same face stays on the bed."""
    on_bed = orient * part
    return {"_R": on_bed, "_L": mirror(on_bed, Plane.YZ)} if sided else {"": on_bed}


def main(R: Robot = DEFAULT):
    for d in ("stl", "step"):
        (OUT / d).mkdir(parents=True, exist_ok=True)
    rows, total_g = [], 0.0
    for name, builder, orient in PRINTED:
        sided, copies, how = PRINT_INFO[name]
        reg = []
        part = builder(R, reg)
        slug = name.replace(" ", "_")
        for suffix, v in bed_variants(part, orient, sided).items():
            bb = v.bounding_box()
            export_stl(Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * v, str(OUT / "stl" / f"{slug}{suffix}.stl"))
        for suffix, v in robot_variants(part, sided).items():
            export_step(v, str(OUT / "step" / f"{slug}{suffix}.step"))
        qty = copies * (2 if sided else 1)
        g = grams(part, R, name in SOLID_PARTS)
        total_g += g * qty
        files = ", ".join(f"{slug}{s}.stl" for s in robot_variants(part, sided))
        walls, pattern, infill = INFILL[name]
        rows.append(f"| {name} | {qty} | {files} | {how} | {walls} walls, {infill} % {pattern} | {g:.0f} | "
                    f"{g / GRAMS_PER_HOUR * 60:.0f} | {len(reg)} |")

    placed = assembly.place(R)
    asm = Compound(children=[p.part for p in placed])
    for child, p in zip(asm.children, placed):
        child.label = f"{p.name}_{p.side}"
    export_step(asm, str(OUT / "assembly.step"))

    t = fastener_totals()
    (OUT / "PRINT_LIST.md").write_text("\n".join([
        "# Print list",
        "",
        "PLA, 0.2 mm layers, 5 top and bottom layers; walls and infill per part below. Grams and minutes are rough",
        f"(CAD volume x {R.fasteners.pla_density} x {R.fasteners.fill_factor}; {GRAMS_PER_HOUR:.0f} g per hour).",
        "",
        "| part | qty | files | on the bed | walls, infill | g each | min each | insert holes each |",
        "|---|---|---|---|---|---|---|---|",
        *rows,
        "",
        f"Total about {total_g:.0f} g of PLA.",
        "",
        "Not every insert hole gets an insert: the core's 6 spare band-post holes stay empty until you need them,",
        "the 2 strut-stud holes only for the optional shocks, and of the 4 links only the 2 lower ones take a band-post insert.",
        "",
        "## Fasteners",
        "",
        f"- M3 x 20: {t['m3x20']} (+{t['m3x20_optional']} for the optional shock struts)",
        f"- M3 x 6: {t['m3x6']}",
        f"- M3 heat-set inserts (M3 x 5.7 x 4.6): {t['insert']} (+{t['insert_optional']} optional)",
        "",
    ]))
    (OUT / "MEASURE.md").write_text("\n".join([
        "# Measure these when the parts arrive",
        "",
        "Change the value in `cad/params.py`, then run `uv run pytest` and `uv run python cad/export.py`.",
        "",
        "| field | current value | what |",
        "|---|---|---|",
        *[f"| {n} | {v} | {w} |" for n, v, w in _measure_lines()],
        "",
    ]))
    tot, c = layout.com(mass_table(R))
    print(f"exported {len(rows)} parts, {total_g:.0f} g PLA; robot {tot:.0f} g, com y {c[1]:+.1f} z {c[2]:.0f}")


if __name__ == "__main__":
    main()
