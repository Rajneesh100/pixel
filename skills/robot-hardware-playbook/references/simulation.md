# Simulation (MuJoCo) and sim-to-real

Contents: when it pays · one source of truth · actuator and battery models · sensors as the robot measures them ·
randomization · baseline first · training notes · export to a microcontroller · signs and axes · before the first
real run · MuJoCo practicalities · perception in sim · gaps seen on the real robot

## When it pays, and when it doesn't

Worth it:
- Control that is hard or dangerous to tune on hardware: two-wheel balancing, legs, learned policies.
- Mechanisms you can check in software before printing: spring rates, tipping, joint reach, collisions in motion.
- Searching behaviours you'd otherwise test for hours (a PPO search-and-approach policy reached 95 % success after
  82 k steps, 100 % at 1.5 M).

Not worth it:
- Things the bench calibrates in an afternoon: a tracked rover's turn rates and deadband were measured with the
  phone's IMU faster than any sim could have predicted them.

The trap: a full balancer pipeline (MuJoCo model from CAD, electrical models, randomized terrain, PPO at 97 % upright,
policy exported to C and timed on the board) was done before parts arrived. Then the physical robot was shelved as too
complicated to build and maintain, and a simpler tracked rover shipped instead. Before investing in sim, make sure the
mechanism is one the builder can print, assemble and fix. Prove the mechanical platform with real parts early.

## One source of truth

- One parameters file holds dimensions, masses and electrical constants. CAD reads it; the MJCF is generated from
  the CAD; the firmware header is generated from the trained policy and the same constants. The sim never hard-codes
  a dimension.
- Masses: printed parts from CAD volume × PLA density, scaled to the slicer's grams if known (infill makes them much
  lighter than solid). Bought parts from measured weights. Inertia tensors from the solids.
- Body origins at the joint pivots in the rest pose, so `qpos = 0` is the CAD pose.
- Closed linkages (a four-bar leg): hinges plus an `equality connect` to close the loop. Joint ranges from the CAD
  travel, with stiff, damped limits as stops.
- Contacts: only what touches the world (tyres, a body box). Turn self-collision off unless it matters.

## Actuator and battery models (they decide sim-to-real)

- **Battery:** open-circuit voltage from a per-cell table against state of charge, minus internal resistance ×
  current. Clamp state of charge and current so the voltage stays finite.
- **DC gear motor:** fit to the maker's figures (voltage, free speed, free current, stall current and stall torque):
  `R = V / I_stall`, back-EMF constant from the free speed, torque constant from the stall torque, and the free
  current split into Coulomb and viscous friction. Reflected rotor inertia `rotor_inertia × ratio²` as the joint's
  `armature`: it is larger than the wheel's own inertia.
- **Driver:** duty × battery voltage, minus the driver's on-resistance (TB6612: the stall current through it drops
  from 1.5 to about 1.3 A).
- **Current limit:** current = `(duty·V − ke·ω) / (R + r_on)`. Clamp the duty to
  `(ke·ω ± I_limit·(R + r_on)) / V`, and use 0 if the clamp would flip the command's sign. Run the same code with the
  same constants in the sim and the firmware.
- **Measure the real motor:** the listing's free speed was 60 % off on one motor. Fit to your own bench numbers when
  you can.

## Sensors as the robot measures them

- Encoders: quantise to their real resolution (12-bit AS5600), and compute speed as the difference of successive
  angles at the control rate, wrapped to ±π.
- IMU: white noise from the datasheet densities over the sample rate's bandwidth, plus a gyro bias that random-walks.
  Run the **same** complementary filter (same alpha) as the firmware, so the filtered pitch under-reads during
  acceleration exactly as it will on hardware.
- Battery voltage with ADC noise.
- Delay: control at the firmware's rate (200 Hz over 1 kHz physics), with the policy seeing the sensor snapshot from
  1–2 steps earlier, chosen per episode.
- Give the policy only inputs the real robot has. The leg-angle inputs were dropped because the robot had no hip
  sensor. Stack the last 4 observation frames so it can see trends; the firmware keeps the same ring buffer.

## Randomization: everything the robot will meet, within what it can survive

Randomize each episode: payload mass and centre of mass (different phones, a future shell), state of charge
(20–100 %), motor constants ±15 % per side, friction, ground tilt and terrain (rolling hills, roughness, bumps and
dips), pushes, IMU noise, initial lean, and commands that ramp and change mid-run.

Set the ranges by physics, not by taste. A controller that knows the true state should survive about 99 % of
randomized episodes. If it can't, the range is beyond the robot and the policy will learn to fail. Check the limits:
for example, torque needed on the steepest slope against stall, and slope against the tyre slip angle at the lowest
friction.

## Baseline first

Before any RL, write a hand-tuned controller (PD on pitch plus speed and turn loops) on the same observations. If it
balances (96.5 % of randomized episodes here), the plant can be controlled and the sim is believable. It is also the
yardstick the learned policy must beat.

## Training notes (PPO, Stable-Baselines3)

- 8 parallel environments; a 2 × 64 network (small enough to run in well under 1 ms on an ESP32-S3).
- Reward: staying alive, tracking the commanded speed and yaw rate, small pitch and pitch rate, small smooth actions.
  A fall costs 100 and ends the episode. Keep the action-size penalty small, or the policy won't hold torque on a
  slope.
- Learning rate decaying to zero, checkpoints every 1 M steps, evaluate on 200 randomized episodes, keep the best
  checkpoint (`evaluate --pick`), not the last.
- Save every policy version with its evaluation report. Policies trained with a different observation layout or a
  different "front" won't transfer: record both with the weights.

## Export to a microcontroller

- Write the weights as plain C99 `const float` arrays with a single `policy_act(obs, act)`, and check the output
  against the Python policy to 1e-5.
- The header carries everything the firmware must match: frame layout, observation scales, filter alpha, control rate,
  drive signs, current-limit constants, command ramp rates.
- Time it on the real board: 0.40 ms per inference on an ESP32-S3 at 240 MHz for about 6.5 k multiply-adds, at an
  exact 200 Hz loop. A bench build compares the board's outputs with PyTorch over serial.

## Signs and axes (write the table down)

For every observation, document what the firmware computes and when it is positive:

| input | firmware computes | positive when |
|---|---|---|
| pitch | complementary filter of gyro rate and `atan2(-acc_y, acc_z)` | leaning forward |
| pitch rate | `-gyro_x` (rad/s), for how this IMU is mounted | tipping forward |
| wheel speed L/R | `FORWARD × wrapped Δangle × rate` from each encoder | that wheel rolling forward |
| last action | previous `act` | — |

Mirrored motors turn opposite ways for the same command: multiply by a per-side `drive_sign` in both the sim and the
firmware. When the CAD's +Y isn't the robot's front, turn the CAD 180° inside a frame in the model and say so.

## Before the first real run

1. Hold the robot and check each sign by hand: tilt forward and watch the pitch sign; roll each wheel forward and
   watch its speed sign; command a small forward action and see each wheel turn forward, off the ground.
2. Check that the firmware applies the same command ramp, the same current clamp and the same scaling as the sim.
3. First runs tethered or held, with a kill command within reach.

## MuJoCo practicalities

- On macOS the interactive viewer needs `mjpython`.
- **Geoms moved after compile become ghosts.** MuJoCo builds a bounding-volume tree over each body's geoms at compile
  time. Tree trunks compiled parked under the floor and moved into place each episode were driven straight through.
  Fix: `<flag midphase="disable"/>` and update each geom's bounding sphere and box when you resize it. Physics speed
  didn't change.
- Viewer speed: render the ground as a coarse mesh (4 cm cells) while physics keeps the fine heightfield (1.5 cm).
  Start with shadows off, draw a camera inset only when it's needed, and use coarser sphere tessellation. One viewer
  went from 199 ms to 21 ms a frame.
- The viewer reports only the first press of a held key. For hold-to-drive on macOS, ask the OS whether the key is
  still down.
- Use geom groups to keep viewer-only scenery out of training and to hide collision boxes.

## Perception in sim

- Match the camera to the real one: field of view from the lens and sensor size (`dumpsys media.camera` on Android),
  resolution, mounting height and orientation.
- Use a detector stand-in with the measured behaviour, not a perfect one: 10 detections/s, 0.15 s late, 10 % missed
  frames, 2 % box jitter, nothing seen under the real minimum box width, and occlusion by ray test.
- Distance from the box's *width* and the object's known width. Height fails up close, because the image edge cuts
  it off.
- The stopping distance must include coasting (about 10 cm here) and the distance from the camera to the robot's
  front. Stop settings of 0.1–0.2 m ran into the target every time.
- A stuck rule (driving forward 3 s without getting 4 % closer → back off and retry) avoids wheel odometry, but
  "stuck right at the goal" must count as arrived.

## Gaps seen on the real robot

- Motor deadband and stiction: below about 60 % duty through an L298N the tracks only jiggled, and pulses under
  0.35 s did nothing. Model a deadband, or calibrate on the bench and close the loop on the IMU.
- Left and right turns needed different power.
- Real motor speed differed from the listing by 60 %.
- A phone mounted upside down in its holder turned every vision distance wrong until the pipeline was told
  (`--flipped`). Check which way up the camera is before any vision work.
