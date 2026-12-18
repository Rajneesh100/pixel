"""train_seek.py [STEPS]: trains the seek-and-hit policy with PPO (stable-baselines3) on 8 copies of SeekEnv.
Writes sim/out/ppo_seek.zip and sim/out/curve.csv (env steps, mean episode reward, success rate)."""
import csv, os, sys, time
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from seek_env import SeekEnv

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
STEPS = int(sys.argv[1]) if len(sys.argv) > 1 else 1_500_000


class Curve(BaseCallback):
    def __init__(self):
        super().__init__()
        self.rows, self.hits, self.rets = [], [], []
        self.f = open(os.path.join(OUT, "curve.csv"), "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["steps", "mean_reward", "success_rate", "seconds"])
        self.t0 = time.time()

    def _on_step(self):
        for info, done in zip(self.locals["infos"], self.locals["dones"]):
            if done:
                self.hits.append(1.0 if info.get("hit") else 0.0)
                if "episode" in info:
                    self.rets.append(info["episode"]["r"])
        return True

    def _on_rollout_end(self):
        if self.hits:
            row = [self.num_timesteps, float(np.mean(self.rets[-200:])) if self.rets else 0.0,
                   float(np.mean(self.hits[-200:])), round(time.time() - self.t0)]
            self.w.writerow(row)
            self.f.flush()
            print("steps %8d  reward %6.2f  success %.2f  %4d s" % tuple(row), flush=True)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    env = VecMonitor(SubprocVecEnv([lambda: SeekEnv() for _ in range(8)]))
    model = PPO("MlpPolicy", env, n_steps=512, batch_size=1024, n_epochs=8, gamma=0.99, gae_lambda=0.95,
                learning_rate=3e-4, ent_coef=0.005, clip_range=0.2, policy_kwargs=dict(net_arch=[64, 64]), verbose=0, seed=1)
    model.learn(STEPS, callback=Curve())
    model.save(os.path.join(OUT, "ppo_seek"))
    print("saved", os.path.join(OUT, "ppo_seek.zip"))
