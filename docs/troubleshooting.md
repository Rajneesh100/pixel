# Troubleshooting

The traps we hit, and what fixed them.

## Phone

| symptom | cause | fix |
|---|---|---|
| `termux-sensor` returns `{}` | Android treats Termux as idle and cuts its sensor access | the robot reads the IMU with its own native program (`~/body/orient`, as root); `termux-wake-lock` keeps Termux's service running |
| the sensor stops every few seconds | the low-memory killer kills the Termux:API helper; a changed priority is ignored | same: the native reader, which the robot uses by default |
| the ESP32 cannot be found | many home routers stop 2.4 GHz devices from reaching each other | the ESP32 joins the phone's own hotspot (`~/hotspot.sh`) |
| the hotspot is gone after a while | Android turns a hotspot off after 10 minutes with nothing connected | start it again with `~/hotspot.sh` once the ESP32 is powered |
| the phone drops off Tailscale (headless install) | Android wipes the copied internet route on every Wi-Fi reconnect | `ts-on` starts `route-keep.sh`, which puts the route back within 20 s |
| the face shows a blank tab or not full screen | the browser opens to the front first, and allows full screen only after a tap | `face_only.sh` opens it twice and taps the far left edge; set `PIXEL_TAP` for another screen size |
| `ssh phone` times out the first time | Wi-Fi power saving | run it again |

## Tracks and turns

| symptom | cause | fix |
|---|---|---|
| tracks only jiggle at low power | the L298N loses about 2 V | the robot drives at 0.63 to 0.95 power; turns come in short bursts |
| a short turn does not move it | bursts under about 0.35 s do not get the robot going | turns run as 0.55 s bursts with 0.40 s pauses, closed on the IMU |
| a track runs backwards | the motor's wires are the other way round | `python ~/body/rover.py flip L` (or `flip R`); remembered on the board |
| it drifts sideways on long drives | one track is a little faster | about 4 cm in 25 cm here; the depth reflex and the steering correct it |

## Power

| symptom | cause | fix |
|---|---|---|
| the ESP32 restarts when the tracks start | the 5 V dipped (`why` says brownout) | a 470 µF capacitor across the driver's power, short thick power wires, a charged battery |
| the motor driver gets hot with nothing running | a wire on the wrong pin | pull the battery plug; redo the staged check in [3-wiring.md](3-wiring.md) |
| odd behaviour with USB plugged in | the ESP32 fed from two places | unplug the 5 V converter's output before plugging USB in |

## The talking mind

| symptom | cause | fix |
|---|---|---|
| "Ollama is not running" | the Ollama service is off | `ollama serve` (or start the Ollama app) |
| "does not have dolphin3:8b yet" | the model is not pulled | `ollama pull dolphin3:8b` |
| it answers itself | it heard its own voice | built in: it ignores what it just said; keep the phone's volume moderate |
