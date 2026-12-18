# How fast can this phone run small object detectors on CPU?
# Usage: python3 bench_photos.py <model.tflite> <labels.txt> <image.jpg> [image2.jpg ...]
import sys, time
import numpy as np
from PIL import Image
from tflite_runtime.interpreter import Interpreter

model, labels_path, images = sys.argv[1], sys.argv[2], sys.argv[3:]
labels = [l.strip() for l in open(labels_path)]

for threads in (1, 4, 8):
    it = Interpreter(model_path=model, num_threads=threads)
    it.allocate_tensors()
    inp = it.get_input_details()[0]
    _, h, w, _ = inp["shape"]
    outs = it.get_output_details()
    for path in images:
        img = Image.open(path).convert("RGB")
        img.thumbnail((640, 640))
        x = np.expand_dims(np.asarray(img.resize((w, h))), 0).astype(inp["dtype"])
        it.set_tensor(inp["index"], x)
        it.invoke()
        n, t0 = 10, time.perf_counter()
        for _ in range(n):
            it.invoke()
        ms = (time.perf_counter() - t0) / n * 1000
        res = [it.get_tensor(o["index"])[0] for o in outs]
        boxes = next(r for r in res if r.ndim == 2 and r.shape[-1] == 4)
        flat = [r for r in res if r.ndim == 1]
        scores = next(r for r in flat if r.max() <= 1.0 and r.dtype == np.float32 and not np.allclose(r, r.astype(int)))
        classes = next(r for r in flat if r is not scores)
        found = [(labels[int(c) + (1 if labels[0] == "???" else 0)], round(float(s), 2))
                 for c, s in zip(classes, scores) if s >= 0.4]
        print(f"{model.split('/')[-1]:28s} {w}x{h} threads={threads}: {ms:6.1f} ms  ({1000/ms:4.1f} FPS)  {path}: {found[:6]}")
