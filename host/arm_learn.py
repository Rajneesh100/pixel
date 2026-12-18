"""arm_learn.py: teaches the arm's model (a small network) to bring the claws to a goal, by trial and error (PPO
reinforcement learning) in a simulator of the real arm, then writes it for the phone as phone/arm_policy.json.

    python arm_learn.py [STEPS]   (needs the sim's packages: sim/requirements.txt)     # default 600000, a few minutes on the Mac

The simulator is phone/arm.py's own model, so what is learned is what runs: the same joint numbers in, the same
safe ranges, the same rover parts to keep clear of. Each decision the network sees where the joints are and where the
claws should go (arm.observe) and answers a small step for each joint (at most 55 microseconds, 5 degrees, one second
of the board's slow walk). A step that would leave a safe range is cut at its edge; a step that would touch the rover
or the floor is refused and costs points, as the real gate would refuse it. Nothing here moves the real arm.
"""
import json, math, os, random, sys, time

import gymnasium as gym
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecMonitor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "phone"))
import arm as A  # noqa: E402

OUT_ZIP = os.path.join(HERE, "models", "arm_ppo")
OUT_JSON = os.path.join(HERE, "..", "phone", "arm_policy.json")
STEPS = int(sys.argv[1]) if len(sys.argv) > 1 else 600_000
MAX_STEPS = 80


def random_pose(plane, rng):
    for _ in range(200):
        p = {n: rng.uniform(*A.SAFE[n]) for n in A.JOINTS}
        if not A.touches(p, plane):
            return p
    return dict(A.STAND)


class ArmEnv(gym.Env):
    observation_space = gym.spaces.Box(-2.0, 2.0, (14,), np.float32)
    action_space = gym.spaces.Box(-1.0, 1.0, (3,), np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        rng = random.Random(int(self.np_random.integers(1 << 30)))
        self.plane = rng.choice(["rest", "out"])
        r = rng.random()
        self.p = dict(A.REST) if r < 0.15 and self.plane == "rest" else dict(A.STAND) if r < 0.3 else random_pose(self.plane, rng)
        g = random_pose(self.plane, rng)
        c = A.points(g)["claws"]
        self.goal = (c[0], c[1], A.angles(g)[2])
        self.d, self.a = A.miss(self.p, self.goal)
        self.n = 0
        return self._obs(), {}

    def _obs(self):
        return np.array(A.observe(self.p, self.goal, self.plane), np.float32)

    def step(self, act):
        self.n += 1
        t = A.apply_action(self.p, [float(x) for x in act])
        mid = {k: (self.p[k] + t[k]) / 2 for k in t}
        reward, refused = -0.05, False
        if A.touches(t, self.plane) or A.touches(mid, self.plane):
            reward -= 0.5
            refused = True
        else:
            self.p = t
        d, a = A.miss(self.p, self.goal)
        reward += (self.d - d) / 10 + (self.a - a) / 30
        self.d, self.a = d, a
        done = d < 6 and a < 12
        if done:
            reward += 10
        return self._obs(), reward, done, self.n >= MAX_STEPS, {"refused": refused, "hit": done}


def export(model):
    pn = model.policy.mlp_extractor.policy_net
    lin = [m for m in pn if hasattr(m, "weight")] + [model.policy.action_net]
    layers = [[m.weight.detach().cpu().numpy().round(6).tolist(), m.bias.detach().cpu().numpy().round(6).tolist()]
              for m in lin]
    with open(OUT_JSON, "w") as f:
        json.dump({"what": "arm reach policy, PPO in host/arm_learn.py; input arm.observe(), output arm.apply_action()",
                   "steps": STEPS, "layers": layers}, f)


def evaluate(n=300, seed=123):
    """Runs the exported network (the phone's own code path, arm.Policy) on n new goals."""
    pol = A.Policy(OUT_JSON)
    env = ArmEnv()
    hits, steps, refused = 0, [], 0
    for k in range(n):
        env.reset(seed=seed + k)
        for s in range(MAX_STEPS):
            act = pol(A.observe(env.p, env.goal, env.plane))
            _, _, done, _, info = env.step(np.array(act, np.float32))
            refused += info["refused"]
            if done:
                hits += 1
                steps.append(s + 1)
                break
    return hits / n, (sum(steps) / len(steps) if steps else 0), refused


if __name__ == "__main__":
    os.makedirs(os.path.dirname(OUT_ZIP), exist_ok=True)
    env = VecMonitor(DummyVecEnv([ArmEnv for _ in range(8)]))
    model = PPO("MlpPolicy", env, n_steps=512, batch_size=1024, n_epochs=8, gamma=0.98, gae_lambda=0.95,
                learning_rate=3e-4, ent_coef=0.002, clip_range=0.2, policy_kwargs=dict(net_arch=[64, 64]),
                verbose=0, seed=1, device="cpu")
    t0, done = time.time(), 0
    while done < STEPS:
        model.learn(min(100_000, STEPS - done), reset_num_timesteps=False)
        done = model.num_timesteps
        export(model)
        rate, mean, refused = evaluate(100)
        print(f"steps {done:7d}  reaches the goal {rate:4.0%}  in {mean:4.1f} steps  refused steps {refused:3d}"
              f"  {time.time() - t0:4.0f} s", flush=True)
    model.save(OUT_ZIP)
    rate, mean, refused = evaluate(300, seed=9000)
    print(f"final, 300 new goals: reaches {rate:.0%} in {mean:.1f} steps on average; refused steps {refused}")
