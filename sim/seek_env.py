"""seek_env.py: the rover in MuJoCo, learning to find a bottle and hit it with its two tracks.

The robot is the real one's size and speed: 18 x 16 cm, forward up to 0.24 m/s, turning up to 1 rad/s (measured on
the real floor: 24.5 cm/s at power 0.85, 54 deg/s spinning). Actions are the two track speeds, -1..1, turned into
forward speed and turn rate the way a tracked base moves (velocity servos on a planar base). The bottle is a free
body, 7 cm wide, 22 cm tall, 50 g: hit it and it moves or falls.

What the policy gets is what the real phone camera could give: whether the bottle is inside the camera's 54-degree
view, and if so its direction and distance; plus where it was last seen and how long ago, and its last action.
So when the bottle is behind it, it has to learn to turn and look.

Reward: progress towards the bottle, a small cost per step, a bonus when the bottle is knocked (moved 5 cm or tipped).
"""
import math
import gymnasium as gym
import mujoco
import numpy as np

XML = """
<mujoco model="rover_seek">
  <option timestep="0.005" gravity="0 0 -9.81" integrator="implicitfast"/>
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/>
    <headlight ambient="0.35 0.35 0.38" diffuse="0.5 0.5 0.5" specular="0.1 0.1 0.1"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.12 0.13 0.15" rgb2="0.15 0.16 0.19" width="512" height="512"/>
    <material name="floor" texture="grid" texrepeat="16 16" reflectance="0.15"/>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.06 0.06 0.08" rgb2="0.02 0.02 0.03" width="256" height="256"/>
  </asset>
  <worldbody>
    <light pos="0 -1 3" dir="0 0.3 -1" diffuse="0.8 0.8 0.8" castshadow="true"/>
    <geom name="floor" type="plane" size="6 6 0.1" material="floor" friction="0.6 0.005 0.0001" contype="1" conaffinity="1"/>
    <body name="rover" pos="0 0 0.045">
      <!-- the base glides on its joints; its geoms touch the bottle (2) but not the floor (1) -->
      <joint name="x" type="slide" axis="1 0 0" damping="2"/>
      <joint name="y" type="slide" axis="0 1 0" damping="2"/>
      <joint name="yaw" type="hinge" axis="0 0 1" damping="0.2"/>
      <geom name="chassis" type="box" size="0.07 0.055 0.03" rgba="0.42 0.45 0.49 1" mass="0.8" contype="2" conaffinity="2"/>
      <geom type="box" pos="0 0.075 -0.012" size="0.09 0.018 0.033" rgba="0.08 0.08 0.09 1" mass="0.2" contype="2" conaffinity="2"/>
      <geom type="box" pos="0 -0.075 -0.012" size="0.09 0.018 0.033" rgba="0.08 0.08 0.09 1" mass="0.2" contype="2" conaffinity="2"/>
      <geom type="box" pos="0 0 0.034" size="0.075 0.065 0.004" rgba="0.91 0.35 0.05 1" mass="0.05" contype="2" conaffinity="2"/>
      <geom type="box" pos="0.06 0 0.11" size="0.005 0.036 0.075" rgba="0.03 0.04 0.05 1" mass="0.17" contype="2" conaffinity="2"/>
      <geom type="box" pos="0.066 0 0.13" size="0.001 0.03 0.05" rgba="0.2 0.75 0.9 1" contype="0" conaffinity="0"/>
      <geom type="box" pos="-0.03 0.05 0.07" size="0.014 0.014 0.035" rgba="0.95 0.75 0.1 1" mass="0.03" contype="0" conaffinity="0"/>
      <camera name="eye" pos="0.07 0 0.15" xyaxes="0 -1 0 0 0 1" fovy="70"/>
    </body>
    <body name="bottle" pos="1 0 0.111">
      <freejoint/>
      <geom name="bottle" type="cylinder" size="0.035 0.11" rgba="0.45 0.35 0.95 0.9" mass="0.05" friction="0.5 0.005 0.0001" contype="3" conaffinity="3"/>
      <geom type="cylinder" pos="0 0 0.125" size="0.014 0.016" rgba="0.45 0.35 0.95 0.9" mass="0.005" contype="3" conaffinity="3"/>
    </body>
    <camera name="chase" mode="trackcom" pos="-0.9 -1.3 1.1" xyaxes="0.82 -0.57 0 0.3 0.43 0.85" fovy="45"/>
    <camera name="top" pos="0 0 3.2" xyaxes="1 0 0 0 1 0" fovy="50"/>
  </worldbody>
  <actuator>
    <velocity name="vx" joint="x" kv="60"/>
    <velocity name="vy" joint="y" kv="60"/>
    <velocity name="wz" joint="yaw" kv="6"/>
  </actuator>
</mujoco>
"""

VMAX, WMAX, TRACK = 0.24, 1.0, 0.15         # m/s, rad/s, m between track centres
FOV = math.radians(54) / 2
CTRL_DT, SUB = 0.1, 20                      # 10 decisions a second, 20 physics steps each
MAX_STEPS = 200


class SeekEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"]}

    def __init__(self, render_size=None, camera="chase"):
        self.m = mujoco.MjModel.from_xml_string(XML)
        self.d = mujoco.MjData(self.m)
        self.bid = self.m.body("bottle").id
        self.observation_space = gym.spaces.Box(-1, 1, (9,), np.float32)
        self.action_space = gym.spaces.Box(-1, 1, (2,), np.float32)
        self.renderer = mujoco.Renderer(self.m, render_size[1], render_size[0]) if render_size else None
        self.camera = camera
        self.rng = np.random.default_rng()

    # -------------------------------------------------------------- helpers
    def _pose(self):
        return self.d.qpos[0], self.d.qpos[1], self.d.qpos[2]

    def _target(self):
        bx, by = self.d.xpos[self.bid][:2]
        x, y, th = self._pose()
        dist = math.hypot(bx - x, by - y)
        bearing = (math.atan2(by - y, bx - x) - th + math.pi) % (2 * math.pi) - math.pi
        return dist, bearing

    def _obs(self):
        dist, bearing = self._target()
        vis = abs(bearing) < FOV and dist < 3.0
        if vis:
            self.last = (math.sin(bearing), math.cos(bearing))
            self.since = 0.0
        o = [1.0 if vis else 0.0,
             math.sin(bearing) if vis else 0.0, math.cos(bearing) if vis else 0.0, min(dist, 2.0) / 2.0 if vis else 0.0,
             self.last[0], self.last[1], min(self.since, 5.0) / 5.0, self.prev[0], self.prev[1]]
        return np.array(o, np.float32)

    # -------------------------------------------------------------- gym
    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[2] = self.rng.uniform(-math.pi, math.pi)
        r, a = self.rng.uniform(0.6, 1.6), self.rng.uniform(-math.pi, math.pi)
        self.d.qpos[3:6] = [r * math.cos(a), r * math.sin(a), 0.111]
        mujoco.mj_forward(self.m, self.d)
        self.b0 = self.d.xpos[self.bid].copy()
        self.prev, self.last, self.since, self.t = (0.0, 0.0), (0.0, 0.0), 5.0, 0
        self.dist0 = self._target()[0]
        return self._obs(), {}

    def step(self, action):
        a = np.clip(action, -1, 1)
        left, right = float(a[0]) * VMAX, float(a[1]) * VMAX
        v = (left + right) / 2
        w = float(np.clip((right - left) / TRACK, -WMAX, WMAX))
        d_before = self._target()[0]
        for _ in range(SUB):
            th = self.d.qpos[2]
            self.d.ctrl[:] = [v * math.cos(th), v * math.sin(th), w]
            mujoco.mj_step(self.m, self.d)
        self.t += 1
        self.since += CTRL_DT
        self.prev = (float(a[0]), float(a[1]))
        d_after = self._target()[0]
        moved = np.linalg.norm(self.d.xpos[self.bid][:2] - self.b0[:2])
        tipped = self.d.xquat[self.bid][0] < 0.97
        hit = moved > 0.05 or tipped
        reward = 4.0 * (d_before - d_after) - 0.01
        if hit:
            reward += 5.0
        done = hit
        trunc = self.t >= MAX_STEPS
        return self._obs(), reward, done, trunc, {"hit": hit}

    def render(self):
        self.renderer.update_scene(self.d, camera=self.camera)
        return self.renderer.render()
