# Small object detectors + obstacle steering for the phone.
import os, time
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))

COCO80 = ("person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant stop_sign "
          "parking_meter bench bird cat dog horse sheep cow elephant bear zebra giraffe backpack umbrella handbag "
          "tie suitcase frisbee skis snowboard sports_ball kite baseball_bat baseball_glove skateboard surfboard "
          "tennis_racket bottle wine_glass cup fork knife spoon bowl banana apple sandwich orange broccoli carrot "
          "hot_dog pizza donut cake chair couch potted_plant bed dining_table toilet tv laptop mouse remote keyboard "
          "cell_phone microwave oven toaster sink refrigerator book clock vase scissors teddy_bear hair_drier "
          "toothbrush").split()


class SSDMobileNet:
    """Google's quantized SSD MobileNet v1 (TFLite, 300x300, NMS built in)."""
    name = "ssd_mobilenet_v1"

    def __init__(self, model=os.path.join(HERE, "detect.tflite"), labels=os.path.join(HERE, "labelmap.txt"), threads=4):
        from tflite_runtime.interpreter import Interpreter
        self.it = Interpreter(model_path=model, num_threads=threads)
        self.it.allocate_tensors()
        self.inp = self.it.get_input_details()[0]
        self.out = [o["index"] for o in self.it.get_output_details()]
        self.labels = [l.strip() for l in open(labels)][1:]

    def detect(self, img, conf=0.4):
        _, h, w, _ = self.inp["shape"]
        self.it.set_tensor(self.inp["index"], np.asarray(img.resize((w, h), Image.BILINEAR))[None])
        self.it.invoke()
        boxes, classes, scores, n = (self.it.get_tensor(i)[0] for i in self.out)
        return [(self.labels[int(c)], float(s), (b[1], b[0], b[3], b[2]))
                for b, c, s in zip(boxes[:int(n)], classes, scores) if s >= conf]


class YOLO:
    """Ultralytics YOLO nano as ONNX (float) or TFLite (int8) (letterboxed input, NMS done here)."""

    def __init__(self, model=os.path.join(HERE, "yolo11n.onnx"), threads=4, provider="CPUExecutionProvider"):
        self.name = os.path.basename(model).rsplit(".", 1)[0]
        self.conf = 0.4
        if model.endswith(".tflite"):
            self.conf = 0.3  # int8 scores ~30% lower for the same objects
            from tflite_runtime.interpreter import Interpreter
            self.it = Interpreter(model_path=model, num_threads=threads)
            self.it.allocate_tensors()
            self.inp, self.out = self.it.get_input_details()[0]["index"], self.it.get_output_details()[0]["index"]
            self.size = self.it.get_input_details()[0]["shape"][2]
            return
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        so.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.it = None
        self.sess = ort.InferenceSession(model, so, providers=[provider])
        self.input = self.sess.get_inputs()[0].name
        self.size = self.sess.get_inputs()[0].shape[2]

    def _run(self, x):
        if self.it is None:
            return self.sess.run(None, {self.input: x})[0][0].T
        self.it.set_tensor(self.inp, x)
        self.it.invoke()
        p = self.it.get_tensor(self.out)[0].T.copy()
        p[:, :4] *= self.size  # TFLite export gives boxes as 0-1
        return p

    def detect(self, img, conf=None, iou=0.5):
        conf = conf or self.conf
        s, (W, H) = self.size, img.size
        r = s / max(W, H)
        nw, nh = int(W * r), int(H * r)
        canvas = Image.new("RGB", (s, s), (114, 114, 114))
        px, py = (s - nw) // 2, (s - nh) // 2
        canvas.paste(img.resize((nw, nh), Image.BILINEAR), (px, py))
        x = (np.asarray(canvas, np.float32) / 255).transpose(2, 0, 1)[None]
        p = self._run(x)
        cls = p[:, 4:].argmax(1)
        sc = p[np.arange(len(p)), 4 + cls]
        keep = sc >= conf
        p, cls, sc = p[keep], cls[keep], sc[keep]
        cx, cy, bw, bh = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
        xyxy = np.stack([(cx - bw / 2 - px) / (nw), (cy - bh / 2 - py) / (nh),
                         (cx + bw / 2 - px) / (nw), (cy + bh / 2 - py) / (nh)], 1).clip(0, 1)
        out = []
        for i in _nms(xyxy, sc, iou):
            out.append((COCO80[cls[i]], float(sc[i]), tuple(xyxy[i])))
        return out


def _nms(b, s, iou):
    order, keep = s.argsort()[::-1], []
    while len(order):
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(b[i, 0], b[order[1:], 0]); yy1 = np.maximum(b[i, 1], b[order[1:], 1])
        xx2 = np.minimum(b[i, 2], b[order[1:], 2]); yy2 = np.minimum(b[i, 3], b[order[1:], 3])
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        area = lambda k: (b[k, 2] - b[k, 0]) * (b[k, 3] - b[k, 1])
        order = order[1:][inter / (area(i) + area(order[1:]) - inter + 1e-9) < iou]
    return keep


def steer(dets):
    """Split the view into left / centre / right and score how blocked each is.
    Bigger and lower boxes count as closer. Returns (command, zone scores)."""
    zones = np.zeros(3)
    for _, score, (x1, y1, x2, y2) in dets:
        weight = (x2 - x1) * (y2 - y1) * (0.5 + y2)
        for z in range(3):
            lo, hi = z / 3, (z + 1) / 3
            zones[z] += weight * max(0.0, min(x2, hi) - max(x1, lo)) * 3
    left, centre, right = zones
    if centre < 0.05:
        cmd = "FORWARD"
    elif min(left, right) > 0.15:
        cmd = "REVERSE"
    else:
        cmd = "TURN_LEFT" if left <= right else "TURN_RIGHT"
    return cmd, zones


def annotate(img, dets, cmd, zones, info=""):
    img = img.copy()
    d, (W, H) = ImageDraw.Draw(img), img.size
    font = ImageFont.load_default(size=max(14, W // 40))
    for x in (W // 3, 2 * W // 3) if zones is not None else ():
        d.line([(x, 0), (x, H)], fill=(255, 255, 0), width=max(1, W // 400))
    for label, score, (x1, y1, x2, y2) in dets:
        d.rectangle([x1 * W, y1 * H, x2 * W, y2 * H], outline=(0, 255, 0), width=max(2, W // 200))
        d.text((x1 * W + 4, y1 * H + 2), f"{label} {score:.2f}", fill=(0, 255, 0), font=font)
    colour = (0, 220, 0) if cmd == "FORWARD" or cmd.startswith("TRACKING") else (255, 80, 0)
    d.rectangle([0, H - font.size * 2 - 10, W, H], fill=(0, 0, 0))
    zone_text = f"   zones L/C/R = {zones[0]:.2f} / {zones[1]:.2f} / {zones[2]:.2f}" if zones is not None else ""
    d.text((8, H - font.size * 2 - 6), cmd + zone_text, fill=colour, font=font)
    d.text((8, H - font.size - 4), info, fill=(200, 200, 200), font=font)
    return img


def timed(detector, img, n=1):
    detector.detect(img)
    t = time.perf_counter()
    for _ in range(n):
        dets = detector.detect(img)
    return dets, (time.perf_counter() - t) / n * 1000
