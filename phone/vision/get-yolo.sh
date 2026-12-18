#!/bin/sh
# Optional, on the laptop: export YOLO11n and YOLOv8n to ONNX (320 x 320) and copy them to the phone's ~/vision.
# The follower uses SSD MobileNet by default; YOLO is for the benchmarks and snap.py. Needs uv. Ultralytics models
# are AGPL-3.0 licensed.   sh get-yolo.sh [ssh name of the phone, default $PIXEL_PHONE or "phone"]
set -e
H=${1:-${PIXEL_PHONE:-phone}}
cd "$(dirname "$0")"
mkdir -p models && cd models
[ -d ../.venv-yolo ] || { uv venv -p 3.12 ../.venv-yolo && uv pip install -q -p ../.venv-yolo/bin/python ultralytics onnx onnxslim; }
for m in yolo11n yolov8n; do
  [ -f $m.onnx ] || ../.venv-yolo/bin/yolo export model=$m.pt format=onnx imgsz=320 opset=17 simplify=True
done
scp -q yolo11n.onnx yolov8n.onnx "$H":vision/
echo "copied to $H:~/vision"
