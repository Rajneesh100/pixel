# 7. Simulation: a search policy trained in MuJoCo (optional)

A planar model of the robot in MuJoCo, with the real camera's field of view (54°) and the real track speeds. A policy
trained with PPO learns to search for a target by turning, then line up and drive into it, using only the two track
speeds.

| | |
|---|---|
| observation (9 numbers) | whether the target is in view, its bearing (sin, cos) and distance while in view, where it was last seen, time since then, the previous action |
| action | the two track speeds |
| reward | 4 × progress towards the target − 0.01 a step, + 5 for a hit (the target moved more than 5 cm or tipped) |
| training | PPO (Stable-Baselines3), 8 environments in parallel, a 64 × 64 network |
| result | 95 % success after 82k steps, 100 % at 1.5M (`curve.csv`) |

## Run it

```
cd sim
uv venv -p 3.12 .venv && uv pip install -p .venv/bin/python -r requirements.txt
.venv/bin/python train_seek.py                 # writes out/ppo_seek.zip and out/curve.csv
.venv/bin/python film_seek.py seek.mp4         # films three episodes, 1920 x 1080 (needs ffmpeg)
```

`film_seek.py` uses your own `out/ppo_seek.zip` if there is one, else the trained policy shipped here
(`ppo_seek.zip`). The trained policy runs in the simulation only; on the real robot, `pet.py` does the search and
approach with the vision model and the IMU.
