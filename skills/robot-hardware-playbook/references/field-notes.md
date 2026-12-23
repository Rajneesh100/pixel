# Field notes: what went wrong, what it cost, the rule it produced

These are from about six weeks of building one robot (Nov–Dec 2026), with an AI assistant doing most of the CAD,
firmware and wiring docs and a person doing the printing, wiring and testing. Most of the waste came from a handful
of habits: guessing sizes, calling things checked when they weren't, and finding problems after the irreversible
step. Use these as worked examples when explaining a rule to a builder.

## Electronics

| what happened | cost | rule now |
|---|---|---|
| A wiring picture showed the motor driver with a pin order that couldn't be confirmed (the shop page was blocked, so "the usual order" was drawn). The builder wired by position. On first power-up the chip ran hot while idle, the control pins read 0 V, the battery drained, no motor moved, and three more motor tests were run after the heat was reported. | the only motor driver; about a week waiting for a replacement | pin positions only from a photo of the actual board; named wire ends otherwise; staged power-up; hot at idle = stop, no matter who asks |
| The arm's servos shared the microcontroller's small 5 V converter | the board restarted on every move; a day of confusing "no answer" | servos on their own supply with a common ground |
| A script re-sent the arm's pose every 2 s for 10 minutes to "hold" it | servo strain and heat, board restarts, a damaged gripper servo the same day | no hold loops; firmware owns holding and resting |
| Servo signals were cut 0.6 s after every move (to avoid holding) | the hand flopped over at the wrist and was yanked back at full speed on the next order ("violent moves") | hold through a sequence; release only after a slow move to a safe rest pose |
| Joints were commanded after a restart while their real positions were guessed from a photo | full-speed jumps | firmware saves and restores the parked pose and refuses orders for unknown joints; never command from a guess |
| A new servo was parked at the nominal 2500 µs end | it hit its real end stop, short of the nominal end | find the real ends; stay about 10° inside |
| The gripper was run end to end at full speed for a minute while debugging | afterwards the servo made noise but its shaft did not turn | speed caps; short tests |
| The firmware's stale-order check compared `millis()` without a signed difference | every drive order was cancelled the moment it arrived; hidden until the first real drive | `(int32_t)(now - last)` everywhere |
| The board couldn't be reached on home Wi-Fi | hours; the router isolates 2.4 GHz clients from each other | a dedicated access point (phone hotspot) |
| The hotspot came back on a new subnet after a phone restart | every script with a fixed IP said "no answer" | find the board by its UDP beacon |
| Two sessions drove the same arm at night; later a manual "close" was sent over ssh while an autonomous program ran | conflicting moves; an order undone the same second | one controller at a time; check first, or go through the running program |
| A vision loop was left running for an hour after a test | the phone's CPU reached 74 °C with its RAM full | clean up processes after every session |
| The arm rose by itself while "off" and parked | a scare; recovered by one-degree nudges | suspect loose signal jumpers; secure connectors |

## Printing and CAD

| what happened | cost | rule now |
|---|---|---|
| First parts printed at 4–5 walls and 30–50 % gyroid | about ten times stronger than needed: filament and hours | 2 walls, 10–15 % by default; strength only where load goes in |
| A wheel's D-bore drawn at +0.05 mm per side | the wheel wouldn't go on the shaft | +0.15/side for small shafts; tolerance table |
| A head printed face down with tall standing walls; wheel teeth sticking out sideways | rejected before or after printing | orientation first: flat panels, gear axes vertical |
| A base drawn as a 0.45 mm skin with thin battery walls and no bars | rejected as "will crumble" | flat plate + solid bar grid for anything that carries load |
| A base floor printed with hex-nut pockets; the builder had only heat-set inserts | an extra printed bush to rescue the pockets | design only with the builder's fastener kit |
| A lock nut with 2.4 mm of printed thread on an axle | several rounds of new shapes, all rejected | reuse a fastener that already worked (printed pivot stud + clip) |
| Flaws in deck posts, a head front, idler mounts and a base turned up after the builder had started printing; the clash check skipped whole part families | anger and reprints | the full check runs before any plate is opened in the slicer; clash-check every pair |
| A motor shaft left at a guessed 8 mm (really 14 mm) in a design that was sliced and pushed | caught by the builder, not the checks; the sprocket would have sat 5 mm off the track line | list every `MEASURE` value; model the real mating feature; make the joint adjustable |
| A boolean cut silently failed in one of three snap-pin sizes after the plate was declared ready | a pin with no slot | assert every critical feature in the exported STL |
| A sprocket slot cut a roller plate off its bar ("hanging in air") | caught in the 3D view | assert each print is one solid |
| An overhang check passed a 4.5 mm one-sided ledge as a "small bridge"; another missed a strip starting in mid-air | the slicer's "floating cantilever" warning, after hand-over | the layer-based checker (printcheck.py) plus reading the slicer's warnings |
| Servos were called "snug" from an overlap check; the parts were adapted from a design made for servos twice the size | 85 g plus part of a second plate printed; servos loose by 4–7 mm | find what a design was built for; torque budget; play check in every direction |
| A magnet pocket drawn for two 5×2 mm discs; the builder's magnet was a single smaller one; the next pocket was drawn from an eyeballed size | two small reprints | ask which part; put 2–3 hole sizes on the plate (the biggest fitted) |
| A gripper pinion hole: 4.5 wouldn't go on, 5.1 slipped and was glued | three prints | 4.75 for an MG90S spline; variants on the real plate |
| A claw pad stood on one rack tooth (about 3 mm² across the layers) | claws snapped on first use | check cross-sections across layers at every load joint (`neck` in printcheck) |
| Two servo-tab posts stood alone, 2 mm thick and 25 mm tall | snapped | tie tall thin features to a wall |
| A lid sat directly on a servo | the lid had to be chipped away | leave about 3 mm of room over a servo |
| A test piece was added ahead of the real parts when the sizes were already known | pushback: "we already know the sizes" | no separate test prints; put the doubt on the real plate |
| Spare sizes of three parts across two plates | "just print one gearbox" | variants only for the one doubtful feature |
| A gearbox's output gear was held only at the top | 2–5° of play at the output | support shafts at both ends |
| Tracks hung on a balancer's suspended legs | the legs splayed and the thin side panels bent under chain pull; the printed set was dropped | rigid frames for tracks |
| The chain derailed at speed; the first fix proposed long walls along the whole run | the builder's sketch showed small guards at the idlers only, which worked | smallest fix at the cause |
| A self-balancing robot was fully simulated and trained, its legs, wheels and tray printed | the hardware was shelved as too complicated; a simpler rover shipped | prove the mechanism is buildable before polishing the controller |

## Working together

| what happened | cost | rule now |
|---|---|---|
| A boxy body was designed in full before showing any look | several full designs rejected | quick look-only concepts first, matching the builder's sketches |
| A design "in the style of" the reference the builder picked, instead of the reference itself | two full builds rejected in one day, then everything deleted | the reference is the brief; list what can't be copied and get a yes first |
| A shape the builder named ("a rectangular pad") came back as an improved block | an angry round trip | build the named shape |
| A simple requested opening was enlarged to guard against a risk the builder had already accepted | the run was stopped: "keep it simple" | make the plain feature, state the risk in one line |
| A question about which pins to use got a long session of flashing and probing before any answer | frustration: the pins were already saved in a file | answer from the saved config first, investigate after |
| Moves were made without warning while the builder was watching the arm | "violent moves" and lost trust | "watch now" before every move |
| A slicer screenshot was misread (the wrong feature was "fixed") | a full design round | ask which feature when unsure |
| A part the builder liked was rebuilt from guesses about which version had been printed | a mismatched next part | copy the praised part exactly; ask for one dimension |
| Chip numbers in instructions for someone working from labelled bags | confusion, anger | plain names, how it looks, the bag code |
