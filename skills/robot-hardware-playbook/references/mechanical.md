# Mechanical design: holding, moving, lifting

Contents: measuring bought parts · the play check · holders and locks · torque budgets · printed gearboxes ·
grippers · tracks and wheels · stability · arm reach and cameras · servo calibration

## Measuring bought parts

- Measure the builder's own part with calipers, twice. Cheap and printed calipers read low on small parts (a printed
  one about 0.5 mm low; a 5 mm spline read 4.5), so treat any small size from them as ± a few tenths.
- The best source is the maker's dimensioned drawing. For cheap gear motors, the drawing for the motor family is
  often linked from one seller's listing even when another seller's page has only text. Look in attachments and extra
  tabs.
- Model the mating feature, not just the body: shaft length out of the face, how much of it is D-shaped, the locating
  nub, mounting-hole spacing, the plug *and* its cable's bend room. A phone's micro-USB plug and cable needed 60 mm of
  straight room below the phone. A motor shaft left at a guessed 8 mm (the real one is 14 mm, 10 of it D-shaped)
  would have put the sprocket 5 mm off the track line.
- Before calling a design ready, list every guessed value (search the CAD for `MEASURE`) and get each from a drawing
  or the builder's ruler. If one stays uncertain, let the joint slide: a motor that slides in its clamp until its
  shaft bottoms in the sprocket fits any shaft from 11.5 to 15 mm.

## The play check: "held", not "no collision"

A clash check proves nothing about holding. Before showing a part as able to hold something, measure how far the held
part can move in each direction against *everything* meant to hold it, screws and lids included:

```python
# build123d; the same idea works in any CAD kernel with boolean volumes
from build123d import Pos

def overlap(a, b):
    return a.volume + b.volume - (a + b).volume        # union-volume test; `a & b` sometimes lies

def play(held, holders, limit=5.0, step=0.5, tol=0.02):
    """Free travel (mm) of `held` along +-x, +-y, +-z before it touches `holders` (one fused solid or compound).
    Walks out in `step` increments before bisecting: one big jump can pass right over a thin stop (a 1.5 mm screw
    head read as "free" when tested 5 mm away), so keep `step` below the thinnest feature that could stop the part."""
    out = {}
    for name, v in {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0),
                    "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}.items():
        hit = lambda d: overlap(Pos(*(d * c for c in v)) * held, holders) > 1e-3
        if hit(0):
            out[name] = 0.0                               # already pressed in (or interfering)
            continue
        lo, hi = 0.0, None
        while lo < limit:                                 # walk out until something is hit
            nxt = min(lo + step, limit)
            if hit(nxt):
                hi = nxt
                break
            lo = nxt
        if hi is None:
            out[name] = float("inf")                      # free: nothing stops it this way
            continue
        while hi - lo > tol:                              # then narrow it down
            mid = (lo + hi) / 2
            lo, hi = (lo, mid) if hit(mid) else (mid, hi)
        out[name] = round(hi, 2)
    return out
```

Read it as follows: each direction should come out between about 0.05 and 0.5 mm; above 0.5 mm the part rattles. `inf`
means nothing stops it that way, so add a stop or a lock. Report the six numbers with the design. A servo held by its
own two ear screws into solid posts came out at 0.2 mm. The same servo in a pocket called "snug" by an overlap-only
check had 4–7 mm of play.

## Holders and locks

- A holder must hold by itself. Before showing it, say what stops the part in each direction and what the lock is.
  One clamp screw through an insert, pushing a printed pad against the part, was accepted for a phone.
- A decorative skin or face plate is never the load path. A phone mounted on a decorative plate's thin rails was
  rejected.
- Let bought parts slide in and out easily (a lead-in, about 1 mm of slack) and let the clamp take up the slack.
  Don't try to grip with the fit.
- Leave room for anything that must reach the part: cable plugs, a screwdriver, fingers.

## Torque budgets

For every joint, at its worst pose (usually the arm straight out, horizontal):

    τ_joint = Σ m_i · d_i        m in kg, d = horizontal distance from the joint axis in cm  →  kg·cm

Sum everything beyond the joint: links (use the slicer's grams, not solid volume), servos and motors (13–14 g for an
MG90S), the gripper and the payload. Compare with the actuator's **stall** torque **at the voltage it really gets**,
and keep the ratio under about 40–50 %. The listing's stall figure is an upper bound measured under ideal conditions.

Worked numbers from a 4-servo arm (shoulder, elbow, wrist, gripper; 162 mm reach, 117 g moving; 2 walls, 15 % infill):

- empty and straight out: 0.90 kg·cm on the shoulder, 50 % of an MG90S's 1.8 kg·cm stall at 4.8 V (about 40 % at
  6 V);
- each 10 g held in the gripper added about 9 %;
- thicker walls put it at 56 %; a single wall loop at 42 %. Weight at the far end costs the most, so keep decorative
  shapes and wide jaws thin.

Do the sum before the first render of an adapted design. An adapted arm was printed (85 g) before anyone checked
that its servos were half the size the original was built for. The arm wasn't strong enough, and the parts didn't
hold the servos.

## Printed gearboxes

- Module 1, 20° involute teeth, gears printed flat with the axis vertical. Use a 12-tooth pinion with +0.4 profile
  shift, and thin each flank by 0.04–0.06 mm.
- Example: a motor gear of 12 teeth drives a 30/12 double gear, which drives a 38-tooth output: 30/12 × 38/12 ≈
  7.9 : 1.
- **Support the output shaft at both ends.** Held only in the lid, it rocked 2–5° at the output disc. A ring with a
  groove in the floor under the output gear fixed that in the next version.
- A gear on a fixed post: +0.18 mm/side. +0.25 wobbled.
- Measure the angle **after** the gears, with a magnet on the output shaft over a magnetic angle sensor. That cancels
  the slop in a cheap motor's own gearbox and in its wobbly double-flat shaft.
- Bench-test a new gearbox before mounting it: run it from a supply, log the angle sensor, and check speed in each
  direction, steadiness over a turn and binding. Measure play by rocking the output by hand while logging. A slow
  spot once per turn turned out to be the sensor's filtered register, not the gears.
- Cheap yellow gear motors are very hard to back-drive when unpowered, which is good for holding a position.

## Grippers (rack and pinion on a hobby servo)

- One pinion on the servo spline (hole 4.75 for an MG90S; see the tolerance table). Each claw is a rail toothed end
  to end with a thick flat back and a web along its full length. Claws slide in from their own sides after the gear
  is on.
- No wall between a shaft and what it drives. Keep 0.3 mm of clearance around the servo body and about 3 mm of room
  under the lid.
- Flat gripping faces with small zigzag ridges, about 0.5 mm high, interlocking when closed. Lips at the claw tips are
  bad for pencils.
- Limit the opening in firmware so the claws can't run off the gear, instead of adding stops that jam.
- If the parts only go together in one order, say so *before* the print.
- If the builder has to fight an assembly (gear slipping, claws blocking each other, servo pinched), the design is at
  fault. Fix the design; don't ask for more care.

## Tracks and wheels

- **Rigid frames.** Tracks hung on suspended legs splayed them, and thin side panels bent under the chain's pull.
  Solid track frames screwed to the body fixed both.
- **Derailing at speed:** small rounded guards on both sides of the chain at the idlers, about 0.7 mm from its edges,
  kept it on. Long walls along the whole run weren't needed.
- **Sprocket engagement:** check how far each tooth reaches into the link window and how many teeth the chain wraps.
  0.3 mm of tooth depth and 1.1 teeth wrapped let the chain jump. More wrap needs the driven sprocket where the chain
  turns sharply.
- **Idler axles:** a pin held on both sides of the idler, either a snap pin (split end with bulges) or a screw. A
  2 mm printed thread will not hold.
- Rubber-band springs on a linkage can have negative stiffness as the lever arm shrinks, and they sag under small
  loads. Simulate or compute the stiffness before relying on them (see simulation.md).

## Stability

    side tip angle = atan( half the track width / height of the centre of mass )     (likewise front and back)

Check it in every direction for every layout, including the heavy end (often the phone or battery end). A tall
stance on a pedestal tipped at 35° to the side; lowering the body between the tracks raised that to 51°. Get the
centre of mass from the CAD with real part masses.

## Arm reach and cameras

- In the full-robot model, sweep each joint's range against the robot's own body: the arm over its motor, past the
  phone holder's clamp screw, and down to the floor. Limiting joints to "level" left the claws short of the floor.
- **Can the camera see the work?** A level front camera 23 cm up first saw the floor 34 cm ahead, while the claws
  worked within 15 cm beside the tracks. A learned policy (ACT, diffusion policy and the like) needs a camera on the
  work spot. Check this before planning vision-based grasping.
- Route the cables: servo plugs (about 7.6 × 2.6 mm) must pass the openings, and the leads must reach through every
  joint at full travel. Expect extension leads.

## Servo calibration recipe

1. Decide the rest pose (folded, gravity-safe) with the builder. If a joint is clipped in a folded pose, its servo
   should sit near the *end* of its travel there, not the middle, so the useful travel goes the working way.
2. Find each joint's direction with a 4° test move (write "watch now" first). Mirrored servos turn the other way. When
   the servo body rides on the moving link and its horn is fixed to the base, the link turns opposite to what the bare
   shaft shows. Work the direction out once, *before* asking the builder to re-clip anything.
3. Find the real ends with small steps. Save limits about 10° inside them on the board.
4. Write the mapping down: pulse ↔ angle, sign and offset per joint, in a file the code reads. Never keep it in
   someone's head or a chat log.
5. Save the rest pose on the board. `rest` goes there slowly, then releases; boot restores it.
6. When two options both fail ("low end", "high end"), stop flipping and find the mechanical reason.
