# 4. Firmware (ESP32-S3)

Two programs in [firmware/](../firmware/), built with PlatformIO (`pip install platformio`, or run it through
`uvx platformio`):

| program | what it does |
|---|---|
| `rover` | The robot's firmware. Joins the phone's hotspot, announces itself, and takes orders over UDP: track duties, the four arm servos, the arm-base motor and its angle sensor. Stops the tracks 0.4 s after the last order. |
| `hwtest` | A wiring self-test over USB: run each track, read the battery voltage, read the angle sensor, find a pin you touch. |

## Wi-Fi

Copy `firmware/rover/wifi_secret.example.h` to `firmware/rover/wifi_secret.h` and fill in the hotspot's name and
password, the same ones you give the phone in [5-phone.md](5-phone.md). The file is git-ignored. The network must be
2.4 GHz: the ESP32 cannot use 5 GHz.

## Flash it

Plug a USB cable into the board's **COM** socket (unplug the 5 V converter's output first), then from `firmware/`:

```
pio run -e rover -t upload
pio device monitor              # typed checks, at 115200
```

Typed checks (in the monitor, on either USB socket): `pins`, `allpins`, `high`, `scan`, `cal`, `flip L`, `flip R`,
`swap`, `why` (why it last restarted).

## Orders over Wi-Fi

One text order per UDP packet to port **4210**; the board announces itself on port **4211**. The phone's
[rover.py](../phone/rover.py) speaks this for you:

```
python ~/body/rover.py find                 # wait for the board's announcement; prints its address
python ~/body/rover.py status               # battery, track duties, Wi-Fi signal, round-trip time
python ~/body/rover.py drive 0.7 0.7        # both tracks for 1 s, then stop (duties -1..1)
python ~/body/rover.py sv 1 1500            # servo 1 (shoulder) to a 1500 µs pulse, slowly
python ~/body/rover.py sv rest              # let the arm go without a drop
python ~/body/rover.py base 0.3 --secs 1    # arm-base motor for 1 s (capped at 0.6)
python ~/body/rover.py enc                  # arm-base angle, and whether the magnet is seen
```

The main orders, as the board takes them (the full list is at the top of
[firmware/rover/main.cpp](../firmware/rover/main.cpp)):

| order | does |
|---|---|
| `d LEFT RIGHT` | each track's duty, -1..1. Send it again at least every 0.4 s, or the tracks stop |
| `stop` | both tracks and the arm-base motor off |
| `sv N US` | servo N (1 shoulder, 2 elbow, 3 wrist, 4 gripper) to a pulse of US µs (500–2500), travelling at about 5° a second |
| `sv rest` | each joint that has a resting place goes there slowly, then every signal stops |
| `sv lim N LO HI` | a servo's travel limits, saved on the board |
| `sv at N US` | tell the board where a servo sits while it is off (nothing moves): after a restart, or after the arm was moved by hand |
| `b DUTY` | the arm-base motor, -1..1, capped at 0.6; resend at least every 0.4 s |
| `enc` | the arm-base angle in degrees and the magnet's state |
| `flip L`, `flip R`, `swap` | turn a track round, or exchange left and right; remembered |

When a `sv rest` finishes, the board saves where every joint is and its `sv` answer ends in `parked`; after a restart
(or a power cut) it knows those places again, so the next move is slow too. The first order that moves a joint clears
it. An order for a joint whose place the board does not know is refused (a first pulse would yank it at the servo's
full speed): tell it with `sv at` first. If the power fails while the arm is moving, put the arm in its resting pose
by hand and tell the board with `sv at`.

## Updating over Wi-Fi (no cable)

Build on the laptop, copy the firmware to the phone, and send it from the phone with the ESP32 core's `espota.py`
(in PlatformIO's `framework-arduinoespressif32/tools/`):

```
pio run -e rover                                                       # on the laptop
scp .pio/build/rover/firmware.bin phone:                               # to the phone
python espota.py -i BOARD_IP -I PHONE_HOTSPOT_IP -f firmware.bin -r    # on the phone; the tracks stop during an update
```
