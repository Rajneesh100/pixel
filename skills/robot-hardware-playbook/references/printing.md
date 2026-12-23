# Printed parts: orientation, overhangs, tolerances, fasteners, strength

Contents: orientation first · overhang rules · the checker (printcheck.py) · tolerances that worked · fasteners ·
strength and weight · CAD hygiene · plates, slicing and hand-over

Numbers are for PLA/PLA+, a 0.4 mm nozzle and 0.2 mm layers on a Bambu A1 mini. Other printers land close, but
tolerance-sensitive joints should still get a variant spread on the real plate.

## Orientation first

Choose how each part lies on the bed before you draw details: that choice decides overhangs, strength and fits.

- **A real flat face on the bed.** Never an edge, a curve or a point. Parts that stood on an edge were rejected; a
  cylinder lying on its side touches the bed along a 0.2 mm line.
- **Tall, thin parts tip.** Height over about 4× the foot width gets knocked over by the nozzle, and stacked layers
  are weak across. Lay them down, or add a brim.
- **Large walls and boxes:** split them into flat panels printed lying down. The panel that owns a chamfered or
  rounded corner owns all of it. Join panels with screws (press or slide fits in slots rarely come out the right
  size) or glued 5 mm laps.
- **Gears, sprockets, pulleys:** axis vertical, so every tooth is whole in each layer. Teeth sticking out sideways
  were called unprintable, and rightly.
- **Pin joints:** put the joint axis vertical in the print. Track links printed standing on their sides, each hook
  ring around an upright bar, gave a strong click-on hinge.
- **Load across layers is the weak direction.** Orient so the main load runs along the layers. If it can't, give the
  joint a big cross-section and webs.

## Overhang rules (what printed clean with no supports)

| feature | rule |
|---|---|
| slope | up to 45° from vertical is fine. Steeper: chamfer to 45°, reorient, or split the part |
| bridge (held at both ends) | ≤ 5 mm fine; up to about 12 mm prints with a saggy underside; longer: redesign. No bars or rods bridged between two supports |
| ledge (held on one side only) | ≤ about 1 mm. Beyond that the slicer extrudes into air |
| floating region (starts in mid-air) | never. Bambu Studio's "floating cantilever" / "floating regions" warning is always a real defect |
| horizontal round hole | ≤ about 5 mm across prints as a small bridge. Bigger: a teardrop (45° roof) or a flat top ≤ 5 mm |
| first ~0.5 mm above the bed | overhangs there droop onto the bed and print |
| downward point or cone tip | starts as a point in mid-air: start it on the bed or on a ledge |
| skins | 0.8 mm (two lines of a 0.4 nozzle) is enough for covers that carry nothing |

Many printers manage 55–60° slopes and 20 mm bridges. These limits are the conservative ones that never needed a
reprint. Loosen them only for a printer you know.

## The checker: `scripts/printcheck.py`

```
uv run --with numpy --with scipy python scripts/printcheck.py PART.stl [more files or folders]
    --bed 180x180x180   build volume (A1 mini; X1/P1 256x256x256)
    --turn x180         check it turned over first (also y90, z45, or a list "x90,z45")
    --angle 45          steepest slope allowed, from vertical
    --bridge-ok 5 --bridge-max 12 --ledge 1.0
    --json              machine-readable
```

It slices the part into 0.2 mm layers the way a slicer does. In each layer it finds plastic with nothing under it,
then sorts it: held on two sides (a bridge, with its span), held on one side (a ledge, with how far it reaches), or
held by nothing (floating). Separately it groups down-facing faces steeper than 45° and fails the wide ones. It also
reports:

- **neck**: a cross-section much thinner than the layers above and below it. That is where the part breaks if load
  pulls across the layers.
- **bed**: the area of flat face on the bed, tall-and-thin parts, and whether it fits the build volume.
- **mesh**: open or non-manifold edges, which make the other results unreliable.
- **pieces**: more than one body. Fine for a plate of parts; for a single part it means something didn't fuse.

How to read the output:

- FAIL lines give z and x/y in the STL's own coordinates. Look at that spot in the CAD before changing anything.
- *Specks under 0.5 mm²* next to a *non-manifold edges* warning usually mean two solids touch along an edge (a cone
  meeting a bar). Fuse them properly, or ignore it if a print of the same geometry came out fine.
- It checks the file's orientation, and so does the slicer unless someone rotates the part. An STL saved in assembly
  orientation needs `--turn` before the result means anything.
- Run it on every STL before calling a plate ready, then still read the slicer's own warnings after slicing.

Why it works this way: two earlier checks each missed a real defect. A face-based check passed a 4.5 mm one-sided
ledge as a "small bridge", because it only looked at how narrow the face was. A down-facing-faces check never saw a
strip that started in mid-air. The slicer flagged both, after the plate had been handed over.

## Tolerances that worked

| joint | drawn | result |
|---|---|---|
| 25 mm gear motor in a round collar | bore 25.2 (+0.1/side) | fitted well |
| 4 mm D-shaft in a printed hub | bore 4.3, 3.8 across the flat (+0.15/side) | fits; +0.05/side would not go on |
| servo spline (MG90S, catalogue 4.8 mm) in a printed pinion | hole 4.75 (4.9 as a fallback) | 4.5 would not go on, 5.1 slipped and had to be glued |
| magnet about 4 × 2 mm | pocket 4.2 wide, 2 deep, 0.4 skin behind | press fit; first try at 3.2 was far too small |
| shaft turning in a printed bearing hole | +0.15 to +0.20/side | turns freely; +0.25 wobbled |
| gear on a fixed printed post | +0.18/side | free, little wobble |
| printed involute gear teeth, module 1 | each flank thinned 0.04–0.06 | mesh freely; 12-tooth pinion with +0.4 profile shift |
| part sliding into a slot | +0.3/side | slides; press fits in slots "never come out right" |
| servo body in its pocket | +0.3/side all round, held by the servo's own ear screws into solid posts | play 0.2 mm (held) |
| lid over a servo | 3 mm of room above it, packed with paper | the first lid pressed on the servo and had to be chipped |
| phone (70 × 9 mm) in a holder | channel 71.8 × 10.0 with a 45° lead-in, one clamp screw pushing a pad | slides in and out; the clamp takes up the slack |
| M3 brass heat-set insert (4.8 OD × 4 mm) | hole 4.0–4.2, 5–6 deep, ≥ 1.5 mm of wall | |
| M3 screw straight into plastic | 2.7 mm hole | |
| printed stand-in for an insert | stud 4.15 into a 4.1 pocket | jams firmly |
| snap hook over a 3.0 mm bar | throat drawn 2.5 | printed gap came out 3.2 and fell apart; tighten and retest snaps |
| snap pin through a hole | split end with a bulge on each half; three bulge sizes on one plate | a solid PLA ball can't squeeze through; the slit does it |

Small sizes from the builder's calipers ran low: a 5 mm spline read 4.5, and a printed caliper read about 0.5 mm
under. Add a few tenths, or put 2–3 sizes on the plate.

## Fasteners

- Design only with fasteners the builder has, and ask for the kit at the start (for example "M3×6, M3×20 and M3
  heat-set inserts, no nuts"). A floor printed with hex-nut pockets for nuts the builder didn't own needed a printed
  bush to rescue it.
- Every screw has to reach its thread: count the engagement. Two millimetres of printed thread under a lock nut is
  useless.
- Keep the head, the shank and the screwdriver's path clear of every other part.
- Use the fewest screws: one per assembly plus slide-in pockets, pegs or crush ribs, especially when heat-set inserts
  are running low. Still, every lid or cover gets at least one screw. A cover held only by being trapped gets
  rejected, and a lid with one screw in the middle rocks: put two posts in opposite corners.
- A joint that carries load clamps tight (screw plus a wide washer or lock), not loose in a pocket, while the wheel
  beyond it stays free to turn.
- Reuse what already worked (a pin, a clip, a clamp) before inventing a new fastener, and say which old part it is.

## Strength and weight

- **Defaults:** 2 walls and 10–15 % infill for most parts; 3 walls and 10 % for load frames; small pins 6 walls with
  a brim; small high-stress parts (track links) solid with a brim.
- **The mass is mostly skin.** Plastic ≈ surface area × walls, so thinning a section saves little, and windows cut
  through a part can add plastic (more perimeters). Compare options by the slicer's grams, not by guessing.
- **Structural parts:** a flat plate plus a grid of solid bars, with heavy things resting on the bars. Not sloped
  panels, bevelled trays or fill-in blocks. A see-through bar floor was good enough and printed faster.
- **Thickness ceiling:** for a robot of about 1 kg, a 7 mm plate at a hip joint was "monstrous in strength". A thicker
  section needs a reason. Put material where an axle or insert sits and use sparse infill elsewhere.
- **Wall too thin?** A thicker wall with sparse infill beats a thin solid one, and prints faster.
- **Round in round:** a round part sits in a half-circle cradle, not a V that touches at two points.
- **Support both ends** of a motor: clamp plus a rest at its far end, so it doesn't hang.
- **Thin side panels bend under chain pull** and suspension legs splay under side loads. Tracks needed rigid frames.
- **Necks across layers:** measure the cross-section of every load-carrying joint across the layers. A claw standing
  on one rack tooth (about 3 mm²) snapped; claws whose rack ran the full length with a web (about 35 mm²) held.

## CAD hygiene (build123d, CadQuery and other OCC-based tools, and in general)

- Keep one parameters file and derive every size from it. A size change should rebuild every part, picture and check.
- **Booleans fail silently.** A cut can hand back the uncut solid, still valid and still one piece: a snap pin lost
  its slot in one of three sizes after the plate was declared ready. In the build script, assert every feature the
  part needs (slot width, hole diameter, pocket depth) on the built solid *and* on the exported STL.
- **Intersection can lie.** `a & b` sometimes returned empty for overlapping solids. Test overlap with volumes:
  `vol(a) + vol(b) - vol(a + b) > 1e-3`.
- **One piece:** assert each printed part is a single solid. A slot once cut a roller plate off its bar, leaving it
  "hanging in air".
- **Clash check:** every pair of parts, panel against panel too. Allow overlap only for real shared space (shaft in
  hole, board on screws). One clash check skipped whole families of parts, and the flaws turned up during printing.
- **Frozen parts:** keep printed parts in a folder the scripts never write to, keep the plate file that was printed,
  and check that rebuilds still produce identical parts (same volume and bounding box, or the same bytes).
- **Reuse printed hardware:** a "clean start" still uses the parts already printed and mounted. Ask before replacing
  them, and keep a check that they still bolt on.

## Plates, slicing and hand-over

- One plate per assembly, with exactly the parts that assembly needs. Variants only for the one doubtful feature,
  marked with 1/2/3 dimples on a hidden face.
- Mark which way up each part prints in its file name or the plate notes.
- **Bambu Studio from the command line** (for grams and time):
  `BambuStudio --load-settings "machine.json;process.json" --load-filaments filament.json --slice 0 --export-3mf
  out.gcode.3mf part.stl`. Each preset file must be flattened first: fold in its `inherits` chain and `include` list
  from the app's `profiles/BBL` folder. Read grams and time from `Metadata/slice_info.config` inside the 3MF. The CLI
  refuses `sparse_infill_density: 100%`; use a high wall count instead.
- Starting a print over LAN from a third-party tool needs the printer's LAN-only plus developer mode, which cuts off
  the cloud app. It's simpler to open the sliced file in the slicer and let the builder press Print.
- **Hand-over message:** a picture of the plate, each part and how it lies, settings, sliced grams and time, the
  checker's result, fasteners and inserts needed, which variant to try first, assembly order, and anything still
  predicted rather than measured.
