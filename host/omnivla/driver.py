"""driver.py: the driver model. Camera pictures + a task in words -> the path it wants to drive.

The model is OmniVLA-edge (Hirose, Glossop, Shah, Levine 2025; MIT licence), fetched by get-omnivla.sh. It was
trained on ground robots driving from a front camera and takes its goal as words, here through CLIP's text
encoder. This file only computes: it holds no motor code.

    d = Driver()                       # loads the weights (about 2 s)
    d.set_task("go to the bottle")
    path = d.step(frames)              # frames: the last 6 pictures, about 1/3 s apart, oldest first
    path.xy                            # 8 points, metres, x ahead and y to the left (scale is approximate)
    path.speed, path.turn              # m/s and rad/s (left is positive), as the authors' controller picks them
"""
import math, os, sys, time
from dataclasses import dataclass

import numpy as np
import torch
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "third_party", "OmniVLA", "inference"))
import clip  # noqa: E402
from model_omnivla_edge import OmniVLA_edge  # noqa: E402

WEIGHTS = os.path.join(HERE, "models", "omnivla-edge.pth")
CONTEXT = 5                 # past pictures the model looks at, besides the current one
FRAME_GAP_S = 1 / 3         # the spacing of those pictures in its training data
SMALL, LARGE = 96, 224      # picture sizes the model takes
WAYPOINT_M = 0.1            # the authors' scale: one model unit = 0.1 m on their robots
LANGUAGE_ONLY = 7           # which goal the model listens to: 7 = the words alone
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


@dataclass
class Path:
    xy: np.ndarray          # (8, 2) metres: x ahead, y left
    heading: np.ndarray     # (8,) rad, the direction it wants to face at each point
    speed: float            # m/s
    turn: float             # rad/s, left positive
    ms: float               # how long the model took


def _tensor(img, size):
    """PIL picture -> normalised (1, 3, size, size) tensor."""
    a = np.asarray(img.convert("RGB").resize((size, size)), np.float32) / 255.0
    return torch.from_numpy(((a - MEAN) / STD).transpose(2, 0, 1)).unsqueeze(0)


def velocity(xy, heading, pick=4, dt=1 / 3, maxv=0.3, maxw=0.3):
    """The authors' controller (run_omnivla_edge.py): aim at the 5th point, then keep inside the speed limits."""
    dx, dy = xy[pick]
    eps = 1e-8
    if abs(dx) < eps and abs(dy) < eps:
        v, w = 0.0, heading[pick] / dt
    elif abs(dx) < eps:
        v, w = 0.0, math.copysign(math.pi / (2 * dt), dy)
    else:
        v, w = dx / dt, math.atan(dy / dx) / dt
    v, w = min(max(v, 0.0), 0.5), min(max(w, -1.0), 1.0)
    if abs(v) <= maxv and abs(w) <= maxw:
        return v, w
    if abs(w) <= 0.001:
        return math.copysign(maxv, v), 0.0
    r = abs(v / w)          # turning radius: keep it, scale both down
    if r >= maxv / maxw:
        return math.copysign(maxv, v), math.copysign(maxv / r, w)
    return math.copysign(maxw * r, v), math.copysign(maxw, w)


class Driver:
    def __init__(self, device=None):
        if device is None:
            device = "mps" if torch.backends.mps.is_available() else "cpu"
        self.device = torch.device(device)
        model = OmniVLA_edge(context_size=CONTEXT, len_traj_pred=8, learn_angle=True, obs_encoder="efficientnet-b0",
                             obs_encoding_size=1024, late_fusion=False, mha_num_attention_heads=4,
                             mha_num_attention_layers=4, mha_ff_dim_factor=4)
        # weights_only: the file is read as plain numbers, never run as code
        model.load_state_dict(torch.load(WEIGHTS, map_location="cpu", weights_only=True), strict=True)
        self.model = model.to(self.device).eval()
        self.clip, _ = clip.load("ViT-B/32", device="cpu")
        self.clip = self.clip.float().eval()
        black = _tensor(Image.new("RGB", (SMALL, SMALL)), SMALL)        # no satellite map: the model masks it out
        self.no_map = torch.cat([black, black], 1).to(self.device)
        self.no_pose = torch.tensor([[0.0, 0.0, 1.0, 0.0]], device=self.device)
        self.mode = torch.tensor([LANGUAGE_ONLY], device=self.device)
        self.task, self.text = "", None
        self.set_task("move forward")

    def set_task(self, task):
        task = " ".join(task.split())
        if task and task != self.task:
            with torch.no_grad():
                self.text = self.clip.encode_text(clip.tokenize(task, truncate=True)).float().to(self.device)
            self.task = task

    @torch.no_grad()
    def step(self, frames):
        """frames: PIL pictures, oldest first; fewer than 6 are padded with the oldest."""
        t = time.perf_counter()
        frames = [frames[0]] * (CONTEXT + 1 - len(frames)) + list(frames[-(CONTEXT + 1):])
        obs = torch.cat([_tensor(f, SMALL) for f in frames], 1).to(self.device)
        cur = obs[:, -3:]
        out, _, _ = self.model(obs, self.no_pose, torch.cat([self.no_map, cur], 1), cur, self.mode, self.text,
                               _tensor(frames[-1], LARGE).to(self.device))
        out = out[0].float().cpu().numpy()
        xy = out[:, :2] * WAYPOINT_M
        heading = np.arctan2(out[:, 3], out[:, 2])
        v, w = velocity(xy, heading)
        return Path(xy, heading, float(v), float(w), (time.perf_counter() - t) * 1000)


if __name__ == "__main__":
    # How fast the model answers on this machine, on each processor, and whether both give the same path.
    img = Image.open(sys.argv[1]) if len(sys.argv) > 1 else Image.fromarray(
        np.random.default_rng(0).integers(0, 255, (360, 480, 3), dtype=np.uint8))
    paths = {}
    for dev in ["cpu"] + (["mps"] if torch.backends.mps.is_available() else []):
        t = time.perf_counter()
        d = Driver(dev)
        load = time.perf_counter() - t
        d.set_task("go to the chair")
        for _ in range(5):
            d.step([img])
        ms = sorted(d.step([img]).ms for _ in range(30))
        paths[dev] = d.step([img]).xy
        print("%s: loaded in %.1f s, one answer in %.1f ms (median of 30; slowest %.1f)" % (dev, load, ms[15], ms[-1]))
    if len(paths) == 2:
        print("largest difference between the two paths: %.4f m" % np.abs(paths["cpu"] - paths["mps"]).max())
    print("path (m, x ahead / y left):", np.round(paths["cpu"], 2).tolist())
