---
name: robot-hardware-playbook
description: Field-tested rules for building robots and gadgets without wasting parts, filament or days. Covers safe wiring of microcontrollers, motor drivers, servos and sensors (unverified pinouts, staged first power-up); 3D-printed parts that print with no supports and actually fit (overhangs, bridges, floating regions, tolerances, screws and inserts, strength across layers); adapting someone else's design; torque budgets; and MuJoCo simulation that survives real hardware. Bundles printcheck.py, an STL checker. Use whenever the user wires or powers electronics, picks pins, draws a wiring diagram, writes firmware that moves motors or servos, designs or edits a printable part (STL, build123d, CadQuery, OpenSCAD, FreeCAD), prepares a print, fits a bought part (servo, motor, phone, board, magnet) into a printed one, sizes an arm, gripper or gearbox, or builds a robot simulation, even when the ask is narrow like "which pins" or "make this bracket printable".
---

# Robot hardware playbook

These rules come from building a phone-brained tracked robot with two 4-servo arms: an ESP32-S3, L298N and
TB6612 motor drivers, MG90S servos, magnetic angle sensors, PLA parts printed on a Bambu A1 mini, and a MuJoCo
+ PPO simulation. Each rule is here because skipping it once cost a burned board, a reprint, a broken servo or a day
of rework. What happened each time is in [references/field-notes.md](references/field-notes.md).

Default numbers assume PLA, a 0.4 mm nozzle, 0.2 mm layers, M3 hardware and hobby servos. Ask about the builder's
own printer, filament, fastener kit and parts at the start, and prefer their numbers.

## The principle

Physical mistakes are slow and expensive; checks are cheap. A burned driver is a week of shipping, a bad plate is
hours of printing, and the builder only finds the flaw with the part in their hand. So:

1. **Check before every step that can't be undone:** first power-up, first motion of an actuator, starting a print,
   cutting a printed part, ordering parts. Use the checks below *before* the step. Don't let the builder discover the
   problem after it.
2. **Only claim what a check proved.** Don't write "fits", "snug", "held", "strong enough", "printable", "safe to
   power" or "verified" from inference, or from a check that tests something else. A no-collision check passes a
   servo rattling loose in its pocket. Tag every number with where it came from: *measured* (by whom, with what),
   *maker's drawing*, *shop listing*, or *guess*. Listings are often wrong: a gear motor sold as 300 rpm ran at
   475 rpm on 5 V, and a servo spline listed as 4.8 mm needed a 4.75 mm hole.
3. **The builder's bench is the truth.** Their parts, fasteners, printer and measurements beat typical values. When
   a value is missing, ask for it or make the joint adjustable. Never fill it in quietly.

## Checks before each step

### 1. Before drawing wiring or naming pins

- Take pin positions for a module only from the builder's own board (a photo of both sides) or the seller's photo
  of that exact item. Pin order differs between batches of the "same" cheap board. When the order isn't confirmed,
  draw the part with **named wire ends and no pin layout**, and say "wire by the names printed on your board".
- People wire a picture by position, whatever its caption says. A warning under an unverified drawing does not make
  it safe. This is how a motor driver burned on its first power-up.
- For "which pins / how do I connect / how do I test" questions, answer first from the project's saved pin file and
  wiring notes, in a few lines. Investigate and measure afterwards.
- Avoid pins that misbehave: strapping/boot pins, pins held high at boot (a servo there twitches on every reset),
  pins used by flash, PSRAM, USB or the camera, and ADC channels that stop working with Wi-Fi on. Details in
  [references/electronics.md](references/electronics.md).

### 2. Before power reaches anything: staged first power-up

1. **USB only, battery unplugged.** Flash a pin-test firmware, drive each control pin high and measure it at the
   module's end of the wire. A pin that reads 0 V is on the wrong pin.
2. **Continuity, still no battery.** Supply + to − must not beep. Each supply lead must reach the terminal it's meant
   for.
3. **Battery on, wheels off the ground, finger near the driver chip.** If anything is warm while nothing runs,
   **unplug at once**, and run no more motor tests until the cause is found, even if the builder asks to "try again".
4. **Then short, low-duty runs**, one actuator at a time.

Set buck converters to their voltage *before* any load is connected. Put a fuse on battery +. Feed the
microcontroller from one source at a time. Give servos their own supply. Suggest a spare of any cheap part a wiring
slip can kill.

### 3. Before the first motion of a motor or servo

- Write "watch now" and give the builder a few seconds before any move: one joint, a small move, slowly.
- The controller must know where a joint is before commanding it. A hobby servo jumps to its first pulse at full
  speed. Firmware should restore a saved parked pose, accept "the joint is here" after a manual move, and refuse
  orders for joints whose position it doesn't know.
- Cap speed in firmware: about 20°/s for an arm with printed links. Stay about 10° inside the nominal 500/2500 µs
  ends, because real end stops are short of them. Never run a servo end to end at full speed for minutes.
- Decide hold versus release on purpose. A loaded joint drops when its signal stops, and the next order yanks it back
  at full speed. Hold through a sequence. Release only after a slow move to a rest pose where nothing can fall.
- Never loop a command to fight a stall, and never leave a "hold" script running.
- Keep first-motion code small: a short test for one joint first, then the task. Size the safety code to the job,
  and add nothing that moves by itself (an automatic rest after idle, a motion at boot) unless the builder agrees
  and is warned.
- One controller at a time. Before sending manual orders, check that no autonomous program, other script or other
  session is driving the same board.

### 4. Before designing around a bought part

- Get real sizes: calipers on the builder's own part, or the maker's dimensioned drawing (often in the listing's
  attachments, not its text). Cheap and printed calipers can read about 0.5 mm low on small parts. Allow for that,
  or put sized variants on the plate.
- Mark every guessed size in the CAD (`MEASURE`) and list them all before calling a design ready. Model the real
  mating feature: the full shaft length and its flat, a plug plus its cable's bend room, the magnet that was
  actually bought.
- Ask which exact part (which magnet, servo, screw, phone) before drawing its pocket.
- Where a size stays uncertain, make the joint adjustable: a slot with a locking screw, or a part that slides in its
  clamp.

### 5. Before adapting someone else's design

- Find what it was built for: read the designer's parts list and measure its pockets. A design built for servos
  twice the size holds small servos loosely, and the builder finds that out with a printed part in hand.
- Do the torque budget for every joint before the first render: weight × horizontal distance at the worst pose,
  against stall torque at the real supply voltage. Keep it under about 40–50 % of stall. See
  [references/mechanical.md](references/mechanical.md).
- The design the builder picked is the brief, so keep its shapes. Before building, list in two or three lines what
  can't be copied as it is (wrong-size part, missing hardware, no-derivatives licence) and what you'd do instead,
  and get a yes. Never swap a mechanism or mounting quietly.

### 6. Before calling a part printable

Run the bundled checker on every STL, **in the orientation it will print** (`--turn x180` checks it upside down):

```
uv run --with numpy --with scipy python scripts/printcheck.py out/stl/ --bed 180x180x180
# or: pip install numpy scipy && python scripts/printcheck.py part.stl
```

It reports floating regions, one-sided ledges, long bridges, undersides steeper than 45°, thin necks between
layers, parts standing on an edge, tall and thin parts, mesh errors and bed fit, with positions. Treat FAIL as "do
not hand over". Fix it by reorienting, chamfering undersides to 45°, making horizontal holes teardrops, splitting
into flat panels, or adding a web. Then check what the script can't judge:

- **Orientation:** a real flat face on the bed, never an edge. Gear and pulley axes vertical, so every tooth is
  whole in each layer. Load running along the layers, not across them, wherever it matters.
- **Load paths:** every joint that carries load has a real cross-section across the layers. A claw standing on one
  rack tooth (about 3 mm²) snapped.
- **Features exist:** CAD booleans can fail silently and return the uncut solid. Measure every slot, hole and pocket
  the part can't work without, in the exported STL.
- **Assembly:** each part is one solid, no two parts overlap, and screws, heads and the screwdriver's path are clear.
- **Hardware:** only fasteners the builder owns, and screws long enough to reach their thread.

Details and the tolerance table: [references/printing.md](references/printing.md).

### 7. Fit check: held, not just "no collision"

For anything a printed part must hold (servo, motor, board, phone, bearing, magnet), move the held part along ±x,
±y and ±z until it touches, and report the play in each direction. More than about 0.5 mm is loose. Say how it is
locked in each direction: positive stops plus the lock, such as a clamp screw with a pad. A decorative skin is never
the load path. Snippet in [references/mechanical.md](references/mechanical.md).

### 8. Before the print starts

- Show a rendered picture of exactly what will print, and wait for an OK.
- Give the plate summary: the parts and how each lies, walls and infill, the slicer's grams and time (quoted, not
  estimated), fasteners and inserts needed, and the assembly order when parts only go together one way.
- Put uncertainty on the real plate as 2–3 sizes of the one doubtful feature, marked with 1/2/3 dimples. Don't add a
  separate test print, and don't duplicate whole parts.
- Print light by default: 2 walls and 10–15 % infill, more walls only where load goes in. The first parts on this
  robot (4–5 walls, 30–50 % gyroid) were about ten times stronger than needed.

### 9. After printing

- A printed part is frozen. Fix problems in the parts not yet printed, or with a small add-on, and say which printed
  parts are affected (ideally none).
- Keep the exact file that was printed. When the builder praises a printed part, copy that build exactly. If it's
  unclear which version they mean, ask for one dimension.
- Record what fitted and what didn't, as numbers. They are the next design's tolerances.

## Simulation, briefly

Simulate when control is hard to tune on hardware (balancing, legs, learned policies) or when a mechanism can be
checked cheaply in software (spring rates, tipping, reach). Skip it for things the bench calibrates faster, like a
tracked rover's turn rates. First make sure the mechanism can be built and fixed with the builder's tools: a
well-trained balancing policy did not save a robot that was too complicated to build. See
[references/simulation.md](references/simulation.md).

## Working with the builder

- Name parts plainly and say how they look: "motor driver (small red board, 8 pins down each side)", not a chip
  number alone. Give wiring as a picture: each part drawn as it looks, wires between the pin names printed on it.
- When appearance matters, show quick look-only concepts before detailed printable CAD.
- When they name a shape ("a flat pad", "straight walls", "simple"), build that shape. Don't keep your own and polish
  it.
- Build the plain feature that was asked for, state any risk in one line, and leave the decision to them.
- If a sketch or slicer screenshot could mean two things, ask which feature they mean. A wrong guess costs a whole
  design round.
- Answer first, investigate after. Keep progress notes short.

## Reference files

| file | read it when |
|---|---|
| [references/electronics.md](references/electronics.md) | wiring, power, pins, motor drivers, servos, sensors, firmware safety, Wi-Fi and over-the-air updates, driving hardware from an agent session |
| [references/printing.md](references/printing.md) | designing or checking any printed part: orientation, overhang rules, the checker, tolerances, fasteners, strength and weight, CAD hygiene, slicing |
| [references/mechanical.md](references/mechanical.md) | holding parts, the play check, torque budgets, printed gearboxes, grippers, tracks, tipping, servo calibration |
| [references/simulation.md](references/simulation.md) | MuJoCo models built from CAD, motor/battery/sensor models, domain randomization, policy export to a microcontroller, sim-to-real checks |
| [references/field-notes.md](references/field-notes.md) | the incidents behind these rules and what each cost |
