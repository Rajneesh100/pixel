#!/data/data/com.termux/files/usr/bin/sh
# Run in Termux on the phone, after setup/install.sh, from the repo's phone/ folder:   sh vision/install.sh
# Installs the object follower in ~/vision: its packages, its code, and the SSD MobileNet v1 detector (COCO, 8-bit,
# SHA-256 checked). The scrcpy server is already in ~/vision from setup/install.sh.
set -e
cd "$(dirname "$0")"
pkg install -y python-numpy python-pillow python-tflite-runtime python-onnxruntime ffmpeg
mkdir -p ~/vision ~/vision/results
cp *.py *.sh live.html ~/vision/ && rm -f ~/vision/install.sh ~/vision/get-yolo.sh
cp start_watch.sh start_drive.sh stop_follow.sh ~/ && chmod +x ~/vision/*.sh ~/*.sh
cd ~/vision
if [ ! -f detect.tflite ]; then
  curl -fL -o ssd.zip https://storage.googleapis.com/download.tensorflow.org/models/tflite/coco_ssd_mobilenet_v1_1.0_quant_2018_06_29.zip
  unzip -oq ssd.zip detect.tflite labelmap.txt && rm ssd.zip
fi
echo "e4b118e5e4531945de2e659742c7c590f7536f8d0ed26d135abcfe83b4779d13  detect.tflite" | sha256sum -c -
echo "c7e79c855f73cbba9f33d649d60e1676eb0a974021a41696d1ac0d4b7f7e0211  labelmap.txt" | sha256sum -c -
[ -f scrcpy-server.jar ] || echo "WARNING: ~/vision/scrcpy-server.jar missing: run setup/install.sh first"
echo "follower installed in ~/vision.  Try:  sh ~/start_watch.sh   (view only)   then   sh ~/stop_follow.sh"
