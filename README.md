# Pixel

A 3D-printed tracked robot with a 4-DOF arm. An Android phone is its camera, IMU, microphone, speaker and face. An
ESP32-S3 drives the tracks and the arm. The models run on a laptop next to it over Tailscale, and small ones can run
on the phone itself.

![Pixel](media/front.jpg)

Film (2:38): https://rajneesh100.github.io/itsme/pixel/

## Uncut footage

Straight from the phone that filmed them: no cuts, no edits, original sound. Watch them on the
[project page](https://rajneesh100.github.io/itsme/pixel/#uncut), or download them from [media/uncut/](media/uncut/).

| clip | length | what happens |
|---|---|---|
| [find-the-bottle-1.mp4](media/uncut/find-the-bottle-1.mp4) | 2:00 | asked to find a bottle that starts out of view: it says it sees nothing, is asked to turn round, turns on the IMU, describes what it sees, takes a correction of 10° right |
| [find-the-bottle-2.mp4](media/uncut/find-the-bottle-2.mp4) | 0:21 | it has the bottle dead ahead and asks to go; told yes, it lines up and drives into it |
| [follow-a-bottle.mp4](media/uncut/follow-a-bottle.mp4) | 0:25 | the object follower on the phone alone, driving toward a bottle; part way, its live page on the laptop |
| [face.mp4](media/uncut/face.mp4) | 0:06 | the phone as the robot's face (no sound) |
| [printing.mp4](media/uncut/printing.mp4) | 0:02 | arm parts on the printer |

## What it does

- **Drives and turns by itself.** Turns are closed on the phone's IMU and land within 3–4° of the target. Distance
  comes from tracking the floor through the camera (no wheel encoders). A monocular depth model keeps it off obstacles.
- **Listens and talks.** Whisper (speech to text) → Dolphin 3 8B (a local LLM) → Kokoro (text to speech), through the
  phone's microphone and speaker.
- **Finds things by name.** A vision-language model (Qwen3-VL 4B) points at what you name; the robot turns, lines up
  and drives to it.
- **Follows an object with the phone alone.** An SSD MobileNet detector on the phone, 10 times a second, drives it to
  a bottle, a cup or any COCO object, no laptop needed.
- **Remembers places** on a small map and drives back to them.
- **Arm:** 4 MG90S servos on a printed 7.9 : 1 base gearbox with an AS5600 angle sensor. Every arm move passes a
  safety gate; a small policy trained with PPO in a simulator of the arm brings the claws to a goal.
- **A search policy trained in MuJoCo** with PPO: 95 % success after 82k steps.

## How it fits together

![System](media/pixel-wiring.jpg)

```
laptop (models) ──Tailscale──► phone (camera, IMU, mic, speaker, face) ──phone's own Wi-Fi hotspot, UDP──► ESP32-S3
                                                                                                            ├─► L298N ─► 2 track motors
                                                                                                            ├─► 4 MG90S servos (arm)
                                                                                                            ├─► small motor driver ─► arm base motor
                                                                                                            └─◄ AS5600 angle sensor (I²C)
```

## Build it, in order

| step | guide |
|---|---|
| 1 | [Parts](docs/1-parts.md): what to buy, in plain names |
| 2 | [Print and assemble](docs/2-print.md): every printed part, settings, screws |
| 3 | [Wire](docs/3-wiring.md): by the names printed on the boards, with a staged power-up check |
| 4 | [Firmware](docs/4-firmware.md): flash the ESP32-S3, test the tracks and servos |
| 5 | [Phone](docs/5-phone.md): root, Termux, ssh, Tailscale, the phone programs |
| 6 | [Laptop](docs/6-laptop.md): models, then run the robot |
| 7 | [Simulation](docs/7-simulation.md) (optional): train and film the search policy |
| | [Troubleshooting](docs/troubleshooting.md): the Android and hardware traps we hit |

## What you need, in short

- An **Android phone you can root**, arm64, at most 71 mm wide and 10 mm thick (it stands in a printed holder).
  Qualcomm Snapdragon phones are the easiest: most have LineageOS builds and Magisk works on them. Tested on a
  Snapdragon 435 phone with 2 GB RAM, LineageOS 23.2 (Android 16) and Magisk.
- An **Apple Silicon Mac** for the models as written (the vision model runs through MLX).
- A **3D printer** (every part prints without supports), an ESP32-S3 board, an L298N motor driver, two 12 V gear
  motors, a 12 V Li-ion pack, a 5 V converter, 4 MG90S servos, a small gear motor and an AS5600 board for the arm base.

## Repo map

| folder | what is in it |
|---|---|
| [hardware/](hardware/) | STLs for the rover, the arm and the arm-base gearbox; 3D viewers; `cad/`: the build123d source that makes them |
| [firmware/](firmware/) | ESP32-S3 code (PlatformIO). `rover`: tracks, servos, arm base, orders over UDP. `hwtest`: wiring self-test |
| [phone/](phone/) | Runs on the phone in Termux: camera, microphone and body pipes, the IMU reader, the face, the hotspot, the arm controller; `setup/`; `vision/`: the object follower, running on the phone alone |
| [host/](host/) | Runs on the laptop: `pet.py` (the robot program), `mapper.py`, `mind.py` (the talking mind), `arm_learn.py` (trains the arm's policy), `setup.sh`; `omnivla/`: a learned driving model, an optional experiment |
| [sim/](sim/) | MuJoCo environment, PPO training, filming; the trained policy is included |
| [skills/](skills/) | `robot-hardware-playbook`: a Claude skill with the wiring, power-up, printing, fit and simulation rules learned building Pixel, and `printcheck.py`, an STL checker for overhangs, floating regions and weak spots |
| [media/](media/) | Photos and diagrams |
| [docs/phone-example/](docs/phone-example/) | The exact phone setup Pixel was built on (unlock, LineageOS, Magisk, restore to stock), with every download checksummed |

## Claude skill: what building it taught

[skills/robot-hardware-playbook](skills/robot-hardware-playbook/) holds the rules this build paid for: wire by printed
pin names and power up in stages, design prints that need no supports, check that a part is held (not just that
nothing collides), torque budgets for servo arms, MuJoCo sim-to-real notes, and the incidents behind each rule. It
includes `printcheck.py`, which finds overhangs, floating regions, long bridges and thin necks in an STL before it is
printed. Install it for Claude Code:

```
mkdir -p ~/.claude/skills && curl -sL https://github.com/Rajneesh100/pixel/archive/refs/heads/main.tar.gz | tar -xz -C ~/.claude/skills --strip-components=2 pixel-main/skills/robot-hardware-playbook
```

## Measured on the real robot

| what | value |
|---|---|
| turn, closed on the IMU | lands within 3–4° of the target; 54°/s at 0.92 power, in 0.55 s bursts |
| forward speed, from floor odometry | 24.5 cm/s at 0.85 power (24.6 and 24.4 cm in two 1 s runs) |
| odometry, one step | 13.8 cm between two frames, 281 floor points agreeing |
| camera | 226 mm above the floor, 53.7° across |
| ESP32 safety stop | both tracks stop 0.4 s after the last order |
| arm-base gearbox | 12 → 30, 12 → 38 teeth: 7.9 : 1 |
| arm | 162 mm reach, 117 g moving; shoulder load 0.90 kg·cm, arm straight out and empty (50 % of MG90S stall at 4.8 V) |
| simulation | PPO, 8 environments: 95 % success at 82k steps, 100 % at 1.5M |

## Safety

- Wire the motor driver by the names printed on your own board, never by positions in a picture. Do the staged check
  in [docs/3-wiring.md](docs/3-wiring.md) before the battery first meets the driver.
- The firmware stops the tracks 0.4 s after the last order, and moves servos at no more than about 5° a second.
- The models can be wrong about what is ahead: keep the robot away from stairs and table edges.

## Credits

Design inspired by Phone Bot. Built on scrcpy (camera and microphone), Qwen3-VL, Depth Anything V2, faster-whisper,
Kokoro, Dolphin 3 (through Ollama), MuJoCo and Stable-Baselines3. The models are downloaded during setup and keep
their own licenses.

## License

MIT, see [LICENSE](LICENSE). Third-party models and tools keep their own licenses.
