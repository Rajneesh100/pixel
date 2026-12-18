# 2. Print and assemble

All parts: PLA, 0.2 mm layers, no supports. Open the 3D viewers in [hardware/3d/](../hardware/3d/) in a browser to
see how everything goes together (drag to turn, scroll to zoom; the arm viewer has a pull-apart view).

## The rover ([hardware/stl/rover/](../hardware/stl/rover/))

| part | file | count | settings |
|---|---|---|---|
| battery box | `battery_box.stl` | 1 | 5 walls, 35 % gyroid, upside down |
| battery box floor | `battery_box_floor.stl` | 1 | 3 walls, 25 % gyroid |
| track frame, left and right | `track_frame_L.stl`, `track_frame_R.stl` | 1 each | 3 walls, 10 %, standing |
| idler pin | `idler_pin.stl` (2 marks), `idler_pin_easy.stl` (1 mark), `idler_pin_firm.stl` (3 marks) | 4 | print all three kinds; use the set that clicks best |
| motor bridge | `motor_bridge.stl` | 1 | 3 walls, 10 % |
| sprocket, 10 teeth | `sprocket_enc.stl` | 2 | 2 walls, 10 % |
| idler | `idler.stl` | 4 | 2 walls, 10 % |
| track links | `track_links_x40.stl` (40 links) | 2 plates (78 links, 39 a side) | solid, brim on, standing on their sides |
| top deck with the phone holder | `top_deck.stl` | 1 | 3 walls, 10 %, deck down |
| clamp pad | `clamp_pad.stl` | 1 | |
| face hook | `face_hook.stl` | 2 | only for the face plate |
| face plate (optional, decoration) | `head_front.stl` | 1 | 2 walls, 10 %, face down |

### Screws and inserts

| where | screws | inserts |
|---|---|---|
| each track frame to the battery box's hip ear | 2 × M3×20 per side | 4 in the box's hip holes |
| motor bridge to the frames (the motor caps) | 4 × M3×20 | 4 in the frames |
| top deck to the battery box | 4 × M3×6 | 4 in the box's top |
| phone clamp | 1 × M3×20 | 1 in the holder's right wall |
| battery box floor | 2 × M3×6 | 2 in the box's corner posts |

### Putting it together

1. **Battery box:** pull the printed studs out of its hip ears and melt brass inserts into the four hip holes.
2. **Track frames:** one per side. The idler turns between the two tines at each end, on a printed pin that clicks
   through the frame and opens behind it (push it out from the inside to remove it). Each frame's flat plate screws to
   the box's hip ear with 2 × M3×20.
3. **Motors and sprockets.** The sprocket's shaft hole is blind and 8.5 mm deep. Put the chain on the idlers and the
   sprocket in the chain, lay the motor in its cradle and push it outwards until its shaft stops on the floor of the
   sprocket's hole, then put the motor bridge on and tighten its 4 × M3×20.
4. **Tracks:** 39 links a side. Each link's hook clicks over the next link's 3.0 mm bar; cones at both ends stop the
   bar sliding out sideways.
5. **Top deck:** on the box's four top inserts with 4 × M3×6. It closes the box and carries the boards, zip-tied
   through its windows. The battery lead comes up through the slot over the box's lead pocket; the motor wires and
   the phone cable come up through the notch in each side edge.
6. **Phone:** it stands in the holder at the motor end (the robot's front), screen facing forward. One M3×20 through
   the insert in the holder's right wall pushes the clamp pad against the phone. The selfie camera ends up 226 mm
   above the floor.
7. **Face plate** (optional): it hangs on two ears on the holder's walls by the two printed hooks.

The robot is 189 mm wide over the tracks, 178 mm long and 234 mm to the top of the phone; about 850 g with the phone.

## The arm ([hardware/stl/arm/](../hardware/stl/arm/))

Four MG90S servos: shoulder, elbow, wrist and a rack-and-pinion gripper. Printed for 2 walls and 15 % infill; at that
the arm straight out and empty loads the shoulder servo to 0.90 kg·cm, 50 % of its stall torque at 4.8 V (each 10 g
in the gripper adds 9 %).

| part | file |
|---|---|
| turret (on the base gearbox's disc) | `turret_body.stl`, `turret_ear.stl` |
| upper arm | `upper_body.stl`, `upper_lid.stl` |
| forearm | `forearm_body.stl`, `forearm_lid.stl` |
| hand | `hand_body.stl`, `hand_lid.stl` |
| claws | `jaw.stl`, `jaw_2.stl` |
| gripper pinion, two hole sizes | `gear_hole_4.75.stl`, `gear_hole_4.90.stl`: print both, keep the one that goes onto your servo's spline snugly |

## The arm-base gearbox ([hardware/stl/arm-base-gearbox/](../hardware/stl/arm-base-gearbox/))

The arm turns on a printed two-stage gearbox driven by the yellow gear motor: a 12-tooth motor gear drives a 30/12
double gear, which drives the 38-tooth output gear: 30/12 × 38/12 = 7.9 : 1. A magnet in the output shaft sits over
the AS5600 board in the gearbox floor, so the sensor reads the arm's angle after all the gears.

| part | file |
|---|---|
| gearbox body and lid | `tub.stl`, `lid.stl`, `base_block.stl` |
| motor gear (12 teeth, on the motor's shaft) | `motor_gear.stl` |
| double gear (30 + 12) | `double_gear.stl`, or `double_gear_tight.stl` if the first wobbles on its post |
| output gear with its shaft (38 teeth) | `output_gear_shaft.stl` |
| magnet holder | `magnet_mount.stl` |
| motor strap | `motor_strap.stl` |
| disc the arm stands on | `arm_disc.stl` |

The gears are module 1, 20° involute teeth, printed flat as exported.

## Changing the parts: the CAD source

Every printed part is made by Python scripts ([build123d](https://github.com/gumyr/build123d)) in
[hardware/cad/rover/cad/](../hardware/cad/rover/cad/); the battery box comes from [hardware/cad/balancer/](../hardware/cad/balancer/).
Each script checks fits and clearances before it writes anything, to `hardware/cad/rover/out/`:

```
cd hardware/cad/rover
uv run python cad/top_build.py        # top deck, phone holder, clamp pad, face hooks
uv run python cad/rigid_build.py      # track frames, motor bridge, idler pins
uv run python cad/sample_build.py     # tracks, sprockets, idlers, face plate
uv run python cad/mini_arm.py         # the arm (also prints its torque check)
uv run python cad/arm_gearbox.py      # the arm-base gearbox (also prints its gear ratio)
uv run python cad/overhangs.py        # checks every STL in hardware/stl/rover prints without overhangs
```

For a different phone: its width goes in `class Phone` in `cad/sample_build.py` (the holder's channel is built from
it), and for a phone thicker than about 9.5 mm raise the channel's `depth` in `TOP` in `cad/top_build.py`; then rebuild
the top deck. Rebuilt unchanged, the
scripts give the same parts as in `hardware/stl/rover/` (same triangles, volume and size).
