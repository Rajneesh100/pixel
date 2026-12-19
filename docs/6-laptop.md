# 6. The laptop: models, then run the robot

The laptop runs the models and the robot program, [host/pet.py](../host/pet.py). It reaches the phone with ssh over
Tailscale ([5-phone.md](5-phone.md)).

## What runs where

| model | job | where |
|---|---|---|
| Qwen3-VL 4B (4-bit, MLX) | looks: describes the view, points at a named thing | laptop (Apple Silicon) |
| Depth Anything V2 (small, metric indoor) | the reflex: keeps it off obstacles while it drives | laptop |
| faster-whisper `small.en` | hears: speech to text | laptop |
| Kokoro v1.0 | speaks: text to speech, played on the phone | laptop |
| Dolphin 3 (8B) in Ollama | the talking mind: what to say, and up to four body steps | laptop, or any machine on your Tailscale network |
| Gemma 3 270M (optional) | small chat on the phone itself | phone, via `~/llm_server.sh` |

## Set up, once

Install [uv](https://docs.astral.sh/uv/) and [Ollama](https://ollama.com), then:

```
cd host
sh setup.sh
```

It makes `.venv` (Python 3.12) with the packages in `requirements.txt`, fetches the Kokoro voice into `models/`
(SHA-256 checked) and pulls `dolphin3:8b` into Ollama. Qwen3-VL, Depth Anything V2 and Whisper download themselves
from Hugging Face on the first run.

## Run it

```
.venv/bin/python pet.py --calm --mins 30
```

Its page is at http://localhost:8096: what it sees, what it is doing, the map, a box to type an order, and **STOP**.
The camera picture can carry a floor grid (a checkbox under it): lines across the floor at 20, 30, 50, 100 and 200 cm,
lines along it every 10 cm to each side, and a height ruler (10, 20, 30 cm) at each distance, worked out from the
camera's height. Beside it, an activity list, newest on top: what it heard, what went into the talking mind and what
came out (reply and planned steps), each step as it starts, each order to the tracks, and each line from the arm.
At start it puts its face on the phone's screen. Talk to it by name ("Pixel, ...") or after a greeting; or type in
the page's box.

| option | does |
|---|---|
| `--calm` | stays where it is, looks and listens, moves only when told (good for a demo in a small space) |
| (none) | explores on its own, the depth reflex steering, and pauses every `--listen-every` seconds (12) to listen |
| `--voice-only` | the tracks never move: talking, face and eyes only |
| `--no-tracks` | for arm testing: the tracks never move (the phone caps their power at 0 and refuses turns and gestures; every track order is also dropped on the laptop), while the arm, face, voice and mind work as usual |
| `--flipped` | the phone stands upside down in its holder: the camera is then at its bottom edge, 10.3 cm up, and sees the floor from 15 cm ahead (34 cm the right way up). The picture is turned the right way up, floor distances use that height, and the face page turns itself over |
| `--still` | turns and gestures, never forward or back |
| `--mins N` | ends by itself after N minutes (default 5) |
| `--cruise-max 0.85` | the most track power while driving |
| `--always-answer` | answers everything it hears, without a greeting or its name first |
| `--mind-model NAME` | the Ollama model for the talking mind (default `dolphin3:8b`) |
| `--quiet`, `--deaf` | no voice; no microphone |

Things to say: "come here", "turn around", "turn left 30 degrees", "go forward a bit", "find the bottle and hit it",
"remember this spot as the kitchen", "go to the kitchen", "go back", "explore", "stop".

The arm (each task runs as `~/body/arm.py` on the phone, through its safety gate, and ends folded at rest):

| say | the arm does |
|---|---|
| "wave", "bye bye" | stands up, sways twice, lies back down (about 1.5 min) |
| "raise your hand", "high five" | the learned policy lifts the claws high, holds 4 s, folds back |
| "point", "show me your arm" | reaches up toward the front, holds, folds back |
| "put your arm down" | folds back to rest from wherever it is |
| "touch the yellow vase" | finds its box in the picture, turns and drives until it is about 7.5 cm in front of the phone, then the claws creep forward into it (base turned 27° in, claws 15 cm up). A thing right in front is touched without driving. Needs `--flipped` |
| "take this pen" (or hold a pen out to it) | reaches out in front of the camera with the claws open; when the picture shows the pen between them (twice in a row) they close to its width less 2 mm; it holds it until "let go" or "give it back" |
| "stop" | stops the tracks and freezes the arm where it is, still held; "put your arm down" then folds it |

It notices a thing held out to it on its own: when a look sees a person or a hand, the vision model is asked whether a
hand is holding something out; seen twice in a row, the talking mind is told, and it decides (usually to take it). The
claws open about 2 cm: things under 2 cm thick, held upright, fit.

## Settings

| environment variable | default | what |
|---|---|---|
| `PIXEL_PHONE` | `phone` | the phone's ssh name (a `Host` in `~/.ssh/config`) |
| `PIXEL_OLLAMA` | `http://127.0.0.1:11434` | where Ollama answers. To use a bigger machine: run `OLLAMA_HOST=0.0.0.0 ollama serve` there and set this to `http://<its 100.x address>:11434` |
| `PIXEL_MIND_MODEL` | `dolphin3:8b` | the talking mind's model |

The talking mind's character is in [host/persona.txt](../host/persona.txt): plain text, edit it freely. Try the mind
alone, without the robot: `.venv/bin/python mind.py "come here and then turn left"`.

## The arm's policy (optional)

`arm.py` on the phone brings the claws to a goal with a small network, `phone/arm_policy.json`, trained here by
[host/arm_learn.py](../host/arm_learn.py): PPO in a simulator built from `arm.py`'s own model of the arm, so what is
learned is what runs. It needs the simulation's packages (`sim/requirements.txt`):

```
python arm_learn.py            # default 600,000 steps, a few minutes; writes ../phone/arm_policy.json
python arm_learn.py --base     # the four-joint policy: the base's turn is a fourth joint; ../phone/arm_policy4.json
```

The four-joint simulator keeps the arm clear of the robot's full 3D shape, a table of distances made from the CAD by
[host/arm_world.py](../host/arm_world.py) (`phone/arm_world.npz`; run it with the CAD's environment,
`hardware/cad/rover/.venv/bin/python arm_world.py`). On the phone, `arm.py` checks every real step against the same
table, at the base's measured angle. Then copy the files to the phone's `~/body/`. Nothing here moves the real arm.

`camview.py` shows the phone camera alone in a browser (http://localhost:8097), when `pet.py` is not running.

## A learned driving model (optional experiment)

[host/omnivla/](../host/omnivla/README.md): OmniVLA-edge, which drives from the camera toward a named thing. Tried and
measured; not used by `pet.py`, because it did not avoid obstacles in this house.

## What it keeps

`host/memory/` (git-ignored): `map.json` (the places it was told to remember) and `talk.jsonl` (the conversation, so it
keeps the thread between runs). Delete them to start fresh.

## Safety

Every move is short and bounded, turns are closed on the IMU, the depth reflex stops it in front of obstacles, and the
ESP32 stops the tracks 0.4 s after the last order. STOP on the page or Ctrl-C ends a run. The models can be wrong
about what is ahead: keep it away from stairs and table edges.
