# Each detector alone (no other runtimes loaded), per backend.
import sys, warnings; warnings.filterwarnings("ignore")
from PIL import Image
import vision
img = Image.open("t1-cam0.jpg").convert("RGB"); img.thumbnail((960, 960))
which = sys.argv[1]
if which == "ssd":
    for t in (4, 8):
        _, ms = vision.timed(vision.SSDMobileNet(threads=t), img, n=10); print(f"ssd_mobilenet_v1 tflite threads={t}: {ms:.0f} ms ({1000/ms:.1f} FPS)")
else:
    for prov in ("CPUExecutionProvider", "XnnpackExecutionProvider", "NnapiExecutionProvider"):
        try:
            d = vision.YOLO(which, threads=8, provider=prov)
            dets, ms = vision.timed(d, img, n=5)
            print(f"{which} {prov}: {ms:.0f} ms ({1000/ms:.1f} FPS) {[(l, round(s,2)) for l,s,_ in dets]}")
        except Exception as e:
            print(f"{which} {prov}: FAILED {str(e)[:120]}")
