# OmniVLA-edge: a learned driving model (optional experiment)

A vision-language-action model that takes the last camera pictures and a task in words ("go to the blue trash bin")
and answers a path to drive. Tried on Pixel as a driver; the main program (`host/pet.py`) uses the depth reflex
instead, because this model did not avoid the furniture in this house. Kept here to try and compare.

```
sh get-omnivla.sh                 # once: model code (pinned commit), weights (434 MB, SHA-256 checked), .venv
.venv/bin/python watch.py         # watch only: the phone's camera, the path the model wants, on http://localhost:8095
.venv/bin/python drive.py         # the same page with Drive 5 s / Drive 15 s / STOP: the model drives in timed runs
.venv/bin/python driver.py        # how fast the model answers on this machine
```

| file | what it is |
|---|---|
| `get-omnivla.sh` | fetches OmniVLA-edge (code from github.com/NHirose/OmniVLA at one fixed commit, MIT licence; weights from Hugging Face) into `third_party/` and `models/`, and builds `.venv` |
| `driver.py` | the model: the last 6 pictures (1/3 s apart) + the task in words → 8 path points, and the speed and turn the authors' controller picks from them |
| `watch.py` | reads the phone's camera over ssh (`phone/cam_pipe.py`), runs the model up to 10 times a second, serves the page |
| `drive.py` | the page with drive buttons: the model's speed and turn become track power (capped by `--max`, default 0.8), sent through `phone/drive_pipe.py`; the tracks stop when a run ends, the picture stops or orders stop |

## The model

OmniVLA-edge (Hirose, Glossop, Shah, Levine, 2025): about 50 million weights, trained on about 9,500 hours of ground
robots driving from a front camera. It takes the goal as words, as a photo of the goal, or as a position.

## What we measured (Apple M5, phone reached over Tailscale)

- 37 ms per answer on the GPU back to back (324 ms on the CPU cores alone); 60 to 70 ms inside the live page, capped
  at 10 answers a second. Each answer is a path for the next 2.4 s.
- The phone delivers 29 to 30 pictures a second at 640 × 480, costing it about one of its eight cores.
- `driver.py` gives the same path as the authors' published example for their sample picture.
- The model steers toward **named things**; it does not take driving orders: "turn left", "turn right" and "stop" gave
  nearly the same path.
- In this house, names ("person", "bottle", "phone") did not steer it, and it drove into furniture: hence the depth
  reflex in `pet.py`.

Things that differ from the robots it learned on: the phone's camera is narrow (53.7° across; theirs were mostly
fisheye) and upright (480 × 640). `watch.py` and `drive.py` stop by themselves after 20 minutes (`--mins`).
