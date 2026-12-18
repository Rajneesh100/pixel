# The object follower (on the phone)

Runs entirely on the phone: the front camera (through the scrcpy server, as root) → an object detector 10 times a
second → [follow.py](follow.py) turns the target's box into a speed and a turn → track orders to the ESP32. A live page
shows the camera, the boxes and what it is doing, on the phone's screen and on the laptop over Tailscale (never on the
Wi-Fi address).

It is separate from the laptop program (`host/pet.py`), which finds things by name with the vision-language model.
This one needs no laptop at all.

## Install (on the phone, after `phone/setup/install.sh`)

```
sh pixel/phone/vision/install.sh
```

It installs numpy, Pillow, the TFLite and ONNX runtimes and ffmpeg in Termux, copies the code to `~/vision`, and
downloads the SSD MobileNet v1 detector (COCO classes, 8-bit, SHA-256 checked). YOLO11n / YOLOv8n are optional, for
the benchmarks and `snap.py`: export them on the laptop with `get-yolo.sh`.

## Run

```
sh ~/start_watch.sh          # view only: follows a bottle with the eyes, the tracks never move. Page on port 8080
sh ~/start_drive.sh          # drives to the bottle, ends by itself after 40 s
sh ~/stop_follow.sh          # ALWAYS end with this: stops it, frees the camera, stops the tracks
```

Or directly, any COCO object:

```
cd ~/vision
python3 live.py --follow cup                       # view only until the page's Follow button
python3 live.py --follow bottle --drive --secs 30  # drive at once
python3 live.py --follow toaster --width 0.25      # an object follow.py has no width for: give it in metres
curl 'http://127.0.0.1:8080/set?target=cup'        # switch the object while it runs
```

The page shows `TRACKING +0.35 m/s -0.12 rad/s` and `bottle 1.40 m at +3 deg` (right is +); `/status` has the drive
command, the state, the distance and the bearing. Every frame is logged to `results/follow-*.jsonl`.

## How it works

- Frames are decoded at 300 × 400, because the SSD detector takes 300 × 300 anyway.
- Detection runs at a fixed 10 per second, the rate the follower was tuned at in simulation.
- [follow.py](follow.py) picks the surest box of the target, estimates its distance from the object's known width and
  the camera's field of view, and turns bearing and distance into a speed and a turn; it stops 0.3 m away
  (`--stop`).
- Orders go to the ESP32 through `~/rover.py`, over the phone's hotspot.

## Measured (Snapdragon 435 phone, screen off)

- 10.0 results a second (90 % of periods within 101 ms). Detection takes 72 ms; a result is about 107 ms behind its
  frame.
- About 250 % CPU; the phone reached 52 °C after 25 s.
- SSD alone on a still image: 47–72 ms, depending on the threads (58 ms with 4 threads on the fast cores).

## Other files

| file | what it does |
|---|---|
| `vision.py` | the detectors (`SSDMobileNet` via TFLite, `YOLO` via ONNX Runtime), steering and drawing |
| `camstream.py` | the camera through the scrcpy server → ffmpeg → numpy frames |
| `live.sh`, `robot-mode.sh` | `live.sh start` (page on the phone's screen), `robot` (apps stopped, CPU at max, screen off), `stop` (restores everything), `status` |
| `snap.py` | one photo, annotated by each detector |
| `bench_photos.py`, `bench_backends.py`, `peak.sh`, `cpuprof.py` | the speed measurements above |
