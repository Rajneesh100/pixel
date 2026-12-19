#!/data/data/com.termux/files/usr/bin/sh
# Run in Termux on the phone, from the repo's phone/ folder:   sh setup/install.sh
# Puts the robot's phone programs in ~/body, the face and hotspot starters in ~, fetches the scrcpy server (it gives
# the camera and the microphone) and checks its SHA-256, and installs the prebuilt IMU reader.
# Needs root (Magisk) for the camera, microphone, IMU and screen, and these Termux packages (installed here):
# python, pulseaudio (paplay plays the voice), termux-api (wake lock; also install the Termux:API app), openssh, curl.
set -e
cd "$(dirname "$0")/.."
pkg install -y python pulseaudio termux-api openssh curl
mkdir -p ~/body ~/vision
cp pet_pipe.py rover.py cam_pipe.py mic_pipe.py turn.py body.py face.html orient.c arm.py arm_policy.json arm_policy4.json \
   arm_world.npz base_slow.py drive_pipe.py ~/body/
cp rover.py ~/                  # the follower and the turn tool import it from home too
cp bin/orient ~/body/orient && chmod 755 ~/body/orient
cp face_only.sh face_off.sh hotspot.sh llm_server.sh ~/
V=5.0.1
SUM=764eb6f79811d5211fe9df341120882ba9994c7a61b897d7bf3fb662e53bc536
J=~/vision/scrcpy-server.jar
if [ ! -f "$J" ] || [ "$(sha256sum "$J" | cut -d' ' -f1)" != "$SUM" ]; then
  curl -fL -o "$J.part" "https://github.com/Genymobile/scrcpy/releases/download/v$V/scrcpy-server-v$V"
  [ "$(sha256sum "$J.part" | cut -d' ' -f1)" = "$SUM" ] || { echo "scrcpy server: checksum mismatch, not installed"; rm -f "$J.part"; exit 1; }
  mv "$J.part" "$J"
fi
su -c id > /dev/null 2>&1 && echo "root: ok" || echo "WARNING: no root. In Magisk, Superuser: allow Termux."
echo "phone side installed: ~/body, ~/face_only.sh, ~/hotspot.sh, ~/vision/scrcpy-server.jar"
