# 3. Wiring

Point to point, no breadboard. Pin numbers are the ESP32-S3 board's printed numbers, and they match the firmware
([firmware/pins.h](../firmware/pins.h), [firmware/rover/main.cpp](../firmware/rover/main.cpp)).

> **Wire every module by the names printed on your own board, never by the positions in a drawing.** Pin orders
> differ between batches of the same red board. The first motor driver on this robot burned out on its first
> power-up because its wires followed a drawing's positions. Do the staged check at the end before the battery first
> meets the motor driver.

## Before anything is connected

- Set the 5 V converter to **5.0 V**: battery on its input, multimeter on its output, turn the brass screw until it
  reads 5.0 V. Nothing on its output while you do this.
- Find which battery wire is + with the multimeter.

## Power

| from | to |
|---|---|
| battery + | inline fuse, then the L298N's `+12V` screw terminal |
| battery − | the L298N's `GND` screw terminal |
| 470 µF capacitor | across the L298N's `+12V` and `GND`, stripe side on `GND` |
| battery + and − | the 5 V converter's input |
| 5 V converter output + | ESP32 `5V` pin |
| 5 V converter output − | ESP32 `GND` |
| L298N `+5V` screw terminal | nothing: leave it empty |

There is no power switch: plugging the battery in turns the robot on. **The ESP32 takes power from one place at a
time:** the 5 V converter or a USB cable, never both. Unplug the converter's output before plugging USB in.

## Tracks: ESP32 → L298N → motors

Take the jumper caps off the L298N's `ENA` and `ENB` pins, so the ESP32 sets the speed.

| ESP32 pin | L298N | does |
|---|---|---|
| `47` | `ENA` | left track, speed (PWM) |
| `21` | `IN1` | left track, direction |
| `14` | `IN2` | left track, direction |
| `40` | `ENB` | right track, speed (PWM) |
| `2` | `IN3` | right track, direction |
| `3` | `IN4` | right track, direction |
| `GND` | `GND` | a ground wire between the boards |

| L298N | to |
|---|---|
| `OUT1`, `OUT2` | the left motor's two tabs |
| `OUT3`, `OUT4` | the right motor's two tabs |
| a 100 nF capacitor | across each motor's two tabs |

Left and right are the robot's own, looking the way the phone's screen faces. A track that runs backwards needs no
rewiring: the firmware's `flip L` / `flip R` turn it round and remember it, and `swap` exchanges left and right.

## Arm servos

| ESP32 pin | servo signal wire |
|---|---|
| `9` | 1, shoulder |
| `10` | 2, elbow |
| `11` | 3, wrist |
| `12` | 4, gripper |

Only the signal wires go to the ESP32. Power the servos from their own 5 V supply and join its ground to the ESP32's.
Do not use pins 4, 5, 38 or 39 for servos: the board holds them high, so a servo there would twitch at every restart.

## Arm base: motor and angle sensor

| from | to |
|---|---|
| ESP32 `16` | the small motor driver's `IN1` (the firmware sends PWM here) |
| ESP32 `17` | the small motor driver's `IN2` (direction) |
| small motor driver outputs | the yellow arm-base motor |
| small motor driver enable jumper | leave it on |
| AS5600 `VCC` | ESP32 `3V3` (never `5V`) |
| AS5600 `SDA` | ESP32 `41` |
| AS5600 `SCL` | ESP32 `42` |
| AS5600 `GND` | ESP32 `GND` |
| AS5600 `DIR` | AS5600 `GND` (a short link on the sensor board) |

The firmware caps the base motor at 60 % duty.

## Battery gauge (optional)

A 100 kΩ resistor from battery + to the middle, a 22 kΩ resistor and a 100 nF capacitor side by side from the middle
to ground, and the middle to ESP32 pin `1`. A full battery (12.6 V) gives 2.27 V at pin `1`.

## The phone

No cable: the phone talks to the ESP32 over the phone's own Wi-Fi hotspot ([5-phone.md](5-phone.md)). A USB cable
from the phone to the ESP32's `USB` socket is only for the wiring test below (`hwtest`).

## Staged check, before the battery reaches the motor driver

Stages 1 and 2 run with the ESP32 on a USB cable and the battery unplugged.

1. **The six control wires.** Flash the `rover` firmware ([4-firmware.md](4-firmware.md)), open the serial monitor
   and type `pins`: every line must end in "fine at the board". Then type `high`: the board holds the six control pins
   at 3.3 V for two minutes. With a multimeter (black probe on the L298N's `GND`), `ENA`, `IN1`, `IN2`, `ENB`, `IN3`
   and `IN4` must each read 3.3 V. One that reads 0 has its wire on the wrong pin.
2. **The power pins, still without the battery.** Multimeter on beep: `+12V` to `GND` must not beep; `+12V` to the
   battery's + wire (through the fuse) must beep; `GND` to the battery's − wire must beep; `+12V` to the battery's −
   wire must not.
3. **Battery on, tracks in the air, a finger near the driver's heat sink.** Measure 12 V at `+12V` and 5.0 V at the
   ESP32's `5V` pin. If anything warms up while nothing runs, pull the battery plug at once.
4. **Tracks, still in the air:** with the `hwtest` firmware, `m L 0.3` and `m R 0.3` run each track for 2 s; `stop`.
   Or with the `rover` firmware, from the phone: `python ~/body/rover.py drive 0.7 0.7`.

The L298N loses about 2 V, so below about 60 % power the tracks only jiggle. That is expected.
