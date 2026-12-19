# 5. The phone

The phone is the robot's camera, IMU, microphone, speaker and face. The laptop reaches it over ssh (through
Tailscale); the phone reaches the ESP32 over its own Wi-Fi hotspot.

## 1. Unlock, install LineageOS (recommended), root with Magisk

The exact steps on the phone Pixel was built on are in [phone-example/](phone-example/). For another phone, they
depend on its maker; follow your model's page on the
[LineageOS wiki](https://wiki.lineageos.org/devices/) for the unlock and the install, and the
[Magisk guide](https://topjohnwu.github.io/Magisk/install.html) for root. In short:

1. **Unlock the bootloader.** Xiaomi: the Mi Unlock tool. Many others: Developer options → OEM unlocking, then
   `fastboot flashing unlock`. Unlocking wipes the phone.
2. **Install LineageOS** through its recovery (`adb sideload`). Not strictly needed, but it gives a clean, current
   Android with no vendor apps killing background programs.
3. **Root:** install the Magisk app, patch the ROM's `boot.img` in it, and `fastboot flash boot <patched image>`.

Tested on a Snapdragon 435 phone: LineageOS 23.2 (Android 16) and Magisk 31.

## 2. Termux

Install **Termux** and **Termux:API** from F-Droid (not the Play Store versions). Open Termux once, then in Magisk →
Superuser allow Termux (and *Shell*, for adb). Check with `su -c id` in Termux: it must print `uid=0(root)`.

## 3. ssh, so the laptop can reach the phone

Simplest, in Termux:

```
pkg install openssh
mkdir -p ~/.ssh && echo "<your laptop's public key line>" >> ~/.ssh/authorized_keys
sshd                         # listens on port 8022
```

To have ssh (and adb over Wi-Fi) start by itself after every reboot, key-only, run
[phone/setup/ssh-setup.sh](../phone/setup/ssh-setup.sh) once as root from adb, as its header says.

## 4. Tailscale

Tailscale puts the laptop and the phone on one private network that works over any Wi-Fi. Either:

- **the Tailscale app** (simplest): install it, sign in on the phone and on the laptop with the same account; or
- **headless and on demand**, lighter on a small phone: [phone/setup/tailscale-setup.sh](../phone/setup/tailscale-setup.sh)
  installs the official arm64 binaries and `ts-on` / `ts-off` commands (run as root; see its header).

Then on the laptop, add the phone to `~/.ssh/config` under the name the robot program uses (`phone`):

```
Host phone
    HostName 100.x.y.z          # the phone's Tailscale address
    Port 8022
    IdentityFile ~/.ssh/id_ed25519
```

`ssh phone` must now open a Termux shell. (A different name works too: set `PIXEL_PHONE` on the laptop.)

## 5. The phone programs

In Termux on the phone:

```
pkg install git
git clone https://github.com/Rajneesh100/pixel
sh pixel/phone/setup/install.sh
```

It installs the packages the programs need (python, pulseaudio, termux-api, openssh, curl), copies the programs to
`~/body`, the face and hotspot starters to `~`, puts the prebuilt IMU reader in place, and fetches the scrcpy server
(it gives the camera and the microphone), checking its SHA-256.

| on the phone | what it does |
|---|---|
| `~/body/pet_pipe.py` | the body: orders from the laptop as JSON lines → the ESP32 (tracks, measured turns, gestures), the face, the voice |
| `~/body/cam_pipe.py` | the front camera as H.264 video on stdout, for the laptop |
| `~/body/mic_pipe.py` | the microphone as raw audio on stdout |
| `~/body/orient` | the IMU reader: the game rotation vector, read natively as root (source: `orient.c`) |
| `~/body/turn.py` | turn on the spot by an angle, measured by the IMU: `python ~/body/turn.py 90` |
| `~/body/rover.py` | talks to the ESP32 directly ([4-firmware.md](4-firmware.md)) |
| `~/body/body.py`, `face.html` | the face server (port 8090) and the face page |
| `~/face_only.sh`, `~/face_off.sh` | put the face on the phone's screen, full screen, with the screen kept on; take it down (this first parks the arm, so the board knows its joints at the next switch-on) |
| `~/hotspot.sh` | start the hotspot for the ESP32 |
| `~/body/arm.py` | the arm: tasks given as goals (`wave`, `dance`, `up`, `point`, `touch`, `ready` / `close MM` / `open`, `park`, `reach OUT UP`, `where`; `--dry` to check without moving), each step checked by a safety gate against the robot's 3D shape (`arm_world.npz`) at the base's measured angle; uses `arm_policy.json` and `arm_policy4.json` |
| `~/body/base_slow.py` | turn the arm base by an angle measured by its sensor, at gentle power: `python ~/body/base_slow.py -10`. Smaller sensor numbers turn the arm inward, toward the front of the phone; the arm's tasks keep it within 30° either way of its resting direction |
| `~/body/drive_pipe.py` | plain track orders over ssh (for `host/omnivla/drive.py`) |
| `~/llm_server.sh` | optional: a small model served on the phone itself (llama.cpp, built by `setup/llama-cpp.sh`; the model: `setup/small-model.sh`) |

The face opens in LineageOS's browser. With another browser set `PIXEL_BROWSER` to its package (Chrome:
`com.android.chrome`), and `PIXEL_TAP` if your screen is not 720 × 1280 (a spot on the far left edge, outside the
eyes, that the browser needs a tap on before it goes full screen).

The IMU reader is prebuilt for arm64 Android 7.0 and newer. To build it yourself with the Android NDK:
`clang --target=aarch64-linux-android26 -O2 -o orient orient.c -landroid`.

## 6. The hotspot for the ESP32

Many home routers stop 2.4 GHz devices from talking to each other, so the ESP32 joins the phone's own hotspot while
the phone stays on your home Wi-Fi (and on Tailscale).

```
echo pixel-link > ~/.hotspot_name                  # the same name and password as firmware/rover/wifi_secret.h
echo 'your-password' > ~/.hotspot_pass
echo 192.168.1.1 > ~/.home_router                  # your router's address: if the phone loses home Wi-Fi, the hotspot stops
su -c "sh ~/hotspot.sh"
```

Android turns a hotspot off after 10 minutes with nothing connected; with the ESP32 on it stays up. Check the link
with `python ~/body/rover.py find`, then `python ~/body/rover.py status`.

## 7. The object follower (optional, phone only)

```
sh pixel/phone/vision/install.sh
sh ~/start_watch.sh          # view only: page on port 8080
sh ~/stop_follow.sh
```

Details: [phone/vision/README.md](../phone/vision/README.md).

## 8. A small model on the phone itself (optional)

```
bash pixel/phone/setup/llama-cpp.sh     # builds llama.cpp in Termux (takes a while)
sh pixel/phone/setup/small-model.sh     # Gemma 3 270M, 292 MB, checksummed
sh ~/llm_server.sh                      # serves it on 127.0.0.1:8092; the face server sends it chat
```

## 9. A first test, on the phone alone

With the robot on a stand (tracks in the air):

```
python ~/body/rover.py drive 0.7 0.7       # both tracks for 1 s
python ~/body/turn.py 90                   # on the floor: a quarter turn left, measured by the IMU
sh ~/face_only.sh                          # the face, full screen
```
