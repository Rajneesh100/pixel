# Take a photo, run every detector on it, save annotated copies.
# Usage: python3 snap.py <camera 0=back 1=front> [tag]
import subprocess, sys
from PIL import Image
import vision

cam = sys.argv[1]
tag = sys.argv[2] if len(sys.argv) > 2 else "snap"
photo = f"{tag}-cam{cam}.jpg"
subprocess.run(["termux-camera-photo", "-c", cam, photo], check=True)
img = Image.open(photo)
img = img.rotate(-90 if cam == "0" else 90, expand=True) if img.width > img.height else img
img.thumbnail((960, 960))
img = img.convert("RGB")

detectors = [vision.SSDMobileNet(), vision.YOLO("yolo11n.onnx"), vision.YOLO("yolov8n.onnx")]
for det in detectors:
    dets, ms = vision.timed(det, img, n=5)
    cmd, zones = vision.steer(dets)
    print(f"{det.name:18s} {ms:6.0f} ms  {cmd:10s} {[(l, round(s, 2)) for l, s, _ in dets]}")
    vision.annotate(img, dets, cmd, zones, f"{det.name}  {ms:.0f} ms/frame  camera {'back' if cam == '0' else 'front'}") \
        .save(f"{tag}-cam{cam}-{det.name}.jpg", quality=85)
