# 1. Parts

Plain names first, then how each part looks, so you can find it in a box of loose parts.

## The phone

| need | why |
|---|---|
| Android, arm64 | the IMU reader in `phone/bin/` is built for arm64 Android 7.0 (API 24) and newer |
| a bootloader you can unlock, and root (Magisk) | the camera, microphone, IMU reader, screen and hotspot are driven as root |
| a front camera | the robot looks through it; the phone stands upright facing forward |
| at most 71 mm wide and 10 mm thick | the printed holder is 71.8 mm wide and 10.0 mm deep |

**Qualcomm Snapdragon phones are the easiest:** most have LineageOS builds and Magisk works on them. Tested on a
Snapdragon 435 phone with 2 GB RAM, LineageOS 23.2 (Android 16) and Magisk. 2 GB was enough for the camera, microphone,
face and IMU together; a small model on the phone too (Gemma 3 270M) fits, but only one at a time.

## The laptop

An **Apple Silicon Mac** (tested on an M5 with 24 GB). The vision-language model runs through MLX, which needs Apple
Silicon. The other models (depth, speech, voice, the talking mind) run on most machines; the talking mind can also run
on another computer on your Tailscale network.

## Electronics

| part | how it looks | count | notes |
|---|---|---|---|
| ESP32-S3 board | black, a silver block marked ESP32-S3, two USB-C sockets (marked USB and COM), 20 pins down each side | 1 | 16 MB flash, 8 MB PSRAM (the firmware is set up for this) |
| L298N motor driver | red board, big black heat sink, blue screw terminals | 1 | drives the two tracks; loses about 2 V |
| small motor driver for the arm base | any two-input H-bridge board (IN1, IN2) | 1 | the firmware puts PWM on IN1 and the direction on IN2, enable jumper on |
| 5 V converter | tiny adjustable buck board with a small brass screw | 1 | set it to 5.0 V before connecting anything |
| battery | 12 V Li-ion pack, 1800 mAh (3 cells) | 1 | |
| charger board for the battery | small board with a USB-C socket and pads marked BAT and GND | 1 | the battery goes to the robot or to the charger, never both |
| capacitors | one 470 µF can; three small 100 nF discs (marked 104) | 4 | 470 µF across the driver's power; one 100 nF across each motor |
| resistors (optional battery gauge) | 100 kΩ (brown, black, yellow) and 22 kΩ (red, red, orange) | 1 each | |
| inline fuse and holder | | 1 | between battery + and the motor driver |
| wire, heat-shrink, zip ties | | | point to point, no breadboard |

## Motors and the arm

| part | how it looks | count | notes |
|---|---|---|---|
| track motors | 12 V metal gear motors with a 25 mm round gearbox | 2 | the frame's cradle is 25.2 mm; the D-shaped shaft must stick out 11.5 to 15 mm from the gearbox face |
| arm base motor | yellow plastic "TT" / BO gear motor | 1 | in the printed 7.9 : 1 gearbox |
| servos | MG90S, metal gears | 4 | shoulder, elbow, wrist, gripper |
| angle sensor | AS5600 board (small square board, one black chip) and its diametric magnet | 1 | reads the arm base's angle in 0.09° steps |
| 5 V supply for the servos | separate from the ESP32's 5 V; together the servos can pull several amps | 1 | grounds joined with the ESP32 |

## Fasteners

M3 × 6 and M3 × 20 screws and M3 brass heat-set inserts; no nuts. The idler pins and the track links are printed and
need no screws. Counts are in [2-print.md](2-print.md).

## Printer and filament

Every part prints in PLA without supports, at 0.2 mm layers. They were printed on a Bambu A1 mini (180 mm bed).
