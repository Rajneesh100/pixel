"""film_seek.py OUT.mp4: the trained seek-and-hit policy, filmed in MuJoCo at 1920 x 1080, 30 fps.
A few episodes with the bottle behind or beside the rover; the rover's own camera in the corner."""
import math, os, subprocess, sys
import numpy as np
from stable_baselines3 import PPO
from seek_env import SeekEnv, CTRL_DT

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = sys.argv[1]
W, H, FPS = 1920, 1080, 30
TRAINED = os.path.join(HERE, "out", "ppo_seek.zip")                 # your own run of train_seek.py
model = PPO.load(TRAINED if os.path.exists(TRAINED) else os.path.join(HERE, "ppo_seek.zip"))   # else the shipped one
env = SeekEnv(render_size=(W, H), camera="chase")
import mujoco
eye = mujoco.Renderer(env.m, 360, 480)
cam = mujoco.MjvCamera()                    # a free camera that always frames the rover and the bottle
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.azimuth, cam.elevation = 210.0, -32.0
enc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "%dx%d" % (W, H),
                        "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", "16", "-pix_fmt", "yuv420p", OUT],
                       stdin=subprocess.PIPE)
per_step = int(round(CTRL_DT * FPS))          # 3 film frames per decision
episodes = [(7, math.pi), (11, 2.3), (5, -2.0)]   # (seed, where the bottle starts relative to the rover's heading)
for seed, rel in episodes:
    obs, _ = env.reset(seed=seed)
    # put the bottle where we want it: behind or beside, 0.9-1.2 m away
    x, y, th = env._pose()
    r_ = 1.0 + 0.1 * (seed % 3)
    env.d.qpos[3:6] = [x + r_ * math.cos(th + rel), y + r_ * math.sin(th + rel), 0.111]
    env.d.qpos[6:10] = [1, 0, 0, 0]
    mujoco.mj_forward(env.m, env.d)
    env.b0 = env.d.xpos[env.bid].copy()
    obs = env._obs()
    tail = 0
    for k in range(260):
        act, _ = model.predict(obs, deterministic=True)
        obs, r, done, trunc, info = env.step(act)
        for _ in range(per_step):
            rx, ry = env.d.qpos[0], env.d.qpos[1]
            bx, by = env.d.xpos[env.bid][:2]
            cam.lookat[:] = [(rx + bx) / 2, (ry + by) / 2, 0.08]
            cam.distance = max(1.5, 1.7 * math.hypot(bx - rx, by - ry))
            cam.azimuth += 0.25                                     # a slow drift around the scene
            env.renderer.update_scene(env.d, camera=cam)
            frame = env.renderer.render().copy()
            eye.update_scene(env.d, camera="eye")
            inset = eye.render()
            frame[40:400, W - 520:W - 40] = inset                  # the rover's view, top right
            frame[38:40, W - 522:W - 38] = 255; frame[400:402, W - 522:W - 38] = 255
            frame[38:402, W - 522:W - 520] = 255; frame[38:402, W - 40:W - 38] = 255
            enc.stdin.write(frame.tobytes())
        if done or trunc:
            tail += 1
        if tail and tail > 12:                                     # let the bottle fall for a moment
            break
        if (done or trunc) and tail == 0:
            tail = 1
    print("episode seed %d: %s after %d decisions" % (seed, "hit" if info.get("hit") else "no hit", k + 1), flush=True)
enc.stdin.close()
enc.wait()
print("wrote", OUT)
