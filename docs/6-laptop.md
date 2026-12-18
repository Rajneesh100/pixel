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
At start it puts its face on the phone's screen. Talk to it by name ("Pixel, ...") or after a greeting; or type in
the page's box.

| option | does |
|---|---|
| `--calm` | stays where it is, looks and listens, moves only when told (good for a demo in a small space) |
| (none) | explores on its own, the depth reflex steering, and pauses every `--listen-every` seconds (12) to listen |
| `--voice-only` | the tracks never move: talking, face and eyes only |
| `--still` | turns and gestures, never forward or back |
| `--mins N` | ends by itself after N minutes (default 5) |
| `--cruise-max 0.85` | the most track power while driving |
| `--always-answer` | answers everything it hears, without a greeting or its name first |
| `--mind-model NAME` | the Ollama model for the talking mind (default `dolphin3:8b`) |
| `--quiet`, `--deaf` | no voice; no microphone |

Things to say: "come here", "turn around", "turn left 30 degrees", "go forward a bit", "find the bottle and hit it",
"remember this spot as the kitchen", "go to the kitchen", "go back", "explore", "stop".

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
```

Then copy `arm_policy.json` to the phone's `~/body/`. Nothing here moves the real arm.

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
