# Electronics: wiring, power, actuators, firmware

Contents: identifying parts and pins · staged first power-up · power · motor drivers · servos · sensors ·
firmware safety patterns · Wi-Fi and over-the-air updates · driving hardware from an agent session

## Identifying parts and pins

- Boards that look the same are not the same. Pin order, labels (sometimes only on the underside) and jumper
  positions change between batches and sellers. Wire by the **names printed on the board**, never by positions in a
  drawing, unless that drawing was made from a photo of this exact board.
- When parts arrive, photograph both sides of every module and keep the photos with the project. They are the only
  safe source for a pin layout.
- Keep one pin file (e.g. `pins.h`) as the single source of truth, and check wiring docs and pictures against it.
  One project generated `pins.h` from the KiCad netlist, with a test that fails when the header is stale.
- Labels in wiring docs, in this order: plain name, how it looks, then the shop's bag code if there is one. The code
  is usually only on the bag, so a diagram labelled only with codes is useless once parts are out of their bags.
  Chip names alone ("TB6612") mean nothing to many builders.

### Choosing microcontroller pins (ESP32-S3 shown; look up the same classes for other chips)

| avoid or take care with | why |
|---|---|
| strapping pins (S3: 0, 3, 45, 46) | their level at reset picks the boot mode; fine for a direction pin, wrong for anything that must not twitch at boot |
| pins a particular board holds high at boot | a servo there jumps on every restart. On one S3 board, 4, 5, 38 and 39 read high: find them by measuring or with a firmware pin scan |
| flash/PSRAM pins (octal-PSRAM modules: 35–37) | the board crashes |
| native USB (19, 20), UART0 (43, 44) | you lose flashing or the console |
| camera pins, if a camera module is fitted | conflicts |
| ADC2 channels | unusable while Wi-Fi is on, so put battery sensing on ADC1 |

- I2C: two sensors with the same fixed address (two AS5600 at 0x36) need two buses or a multiplexer. Use 4.7 kΩ
  pull-ups on each bus.
- Power 3.3 V sensors from 3V3, never 5V. Some breakout boards need a jumper bridged to run at 3.3 V; read the
  module's notes.

## Staged first power-up (full procedure)

Do this before the battery first meets a motor driver. Stages 1–2 run with the microcontroller on USB and the
battery unplugged.

1. **Control wires.** Flash firmware with a pin-test command that prints the configured pins and can hold every
   control pin at 3.3 V for a couple of minutes. With a multimeter (black probe on the driver's GND), each control
   pin at the driver must read 3.3 V. A pin that reads 0 V has its wire on the wrong pin. On the board that burned,
   the two control pins measured 0 V: the warning signs were there before it died.
2. **Power pins, no battery.** Multimeter on continuity: V+ to GND must **not** beep; V+ to the battery's + lead
   (through the fuse) must beep; GND to the battery's − lead must beep; V+ to battery − must not.
3. **Battery on, actuators off the ground, a finger near the driver chip or heat sink.** Measure the motor supply
   and the 5 V rail. Anything warm while idle: unplug at once.
4. **One actuator at a time**, low duty, about 2 s: for example `m L 0.3`, then `m R 0.3`, then `stop`.

Signs of a wrong wire seen before a driver burned out: the chip was hot while idle, no motor moved, the control pins
read 0 V, and the battery drained fast. Any one of them means stop. **Do not** run more motor tests on a part that
heats while idle, even when the builder asks to try again. Find the cause first.

## Power

- Battery + → inline fuse → motor driver supply. Put a 470 µF electrolytic across the driver's supply (stripe to
  GND) and a 100 nF ceramic across each motor's tabs.
- Buck converter: put the battery on its input and a multimeter on its output, and turn the trimmer to 5.0 V with
  nothing connected. Then connect the load.
- **Feed the microcontroller from one place at a time:** the buck or a USB cable, never both. A phone or PC cable
  with its VBUS (red) wire intact backfeeds. Unplug the buck's output (or the battery) before plugging USB in, or cut
  VBUS in a dedicated cable.
- **Servos get their own 5–6 V supply**, sized for several servos stalling at once, with a common ground. Servos on
  the same small buck as the microcontroller reset it on every move. A 470 µF cap helped once, then the battery sagged
  and the resets came back; a second buck fixed it.
- If the board resets when motors start, read its reset reason (ESP32: `esp_reset_reason()`, worth exposing as a
  `why` command). For a brownout: bulk capacitance, short thick power wires, a charged battery, separate supplies.
- **Status lights on but no Wi-Fi or serial** means the firmware is hung or in a brownout loop, not "no power". Ask
  for one restart. Don't keep telling the builder it's unpowered.
- Battery gauge: 100 kΩ from battery + to the middle node, 22 kΩ plus 100 nF from the middle to GND, middle to an
  ADC1 pin. 12.6 V reads 2.27 V. If the sense wire isn't connected, the reading is noise (one robot read 0.5 V for
  days while driving fine), so label it and ignore it.
- No power switch means plugging in the battery turns the robot on. Plan connector order with that in mind.

## Motor drivers

- **L298N** (red board, big black heat sink, blue screw terminals): a bipolar bridge that loses about 2 V. Below
  about 60 % duty the tracks only jiggled; a spin on tile needed about 0.92. Take the ENA/ENB jumper caps off so the
  microcontroller sets the speed by PWM. Leave its +5V terminal empty when the logic is powered elsewhere. Simple to
  wire and hard to kill.
- **TB6612FNG** (small red board): efficient, 1.2 A per channel continuous, and easy to kill with a wiring slip.
  Current-limit in firmware (see the motor model in simulation.md). Drive STBY (or any enable pin) from a GPIO
  that is held low through boot and flashing, so the driver stays off until the firmware is running; tie it to
  3.3 V only when pins are short.
- **Small DC gear motors (yellow "TT"/"BO", 25 mm metal gearmotors)** don't match their listing. One sold as 300 rpm
  ran 475 rpm at 5 V. Measure free speed and current at your voltage before using listing numbers in a torque or
  speed calculation.
- **Deadband and stiction are real.** Pulses shorter than about 0.35 s didn't move the rover. Turning left needed
  more power than turning right. Slow, accurate turns work as bursts (0.55 s on, 0.40 s off, a longer burst when it
  doesn't move) closed on an IMU heading: 13–25°/s on average, within 3° of the target.
- A motor running backwards is a firmware flag, not a rewire: store `flip L` / `flip R` / `swap` in flash.

## Servos (hobby PWM, e.g. MG90S)

- Signal wire to the microcontroller; power from the servo supply; grounds joined.
- **End stops:** the real mechanical end is short of the nominal 500/2500 µs. A new servo told to sit at 2500 hit
  its end stop. Find each end with small steps, then save per-servo limits on the board (`sv lim N LO HI`)
  and stay about 10° inside them.
- **Speed:** ramp in firmware. Full-speed moves slip printed gears and strip servo gears. About 20°/s suited an arm
  with printed links. A gripper servo run end to end at full speed for a minute afterwards made noise but didn't turn.
- **The first pulse is a full-speed jump** to wherever it says. So:
  - when a rest finishes, save each joint's place in flash, restore it at boot, and mark the arm "parked";
  - add a command that tells the board where a joint is without moving it (`sv at N US`), for after a restart or a
    move by hand;
  - **refuse orders for a joint whose place is unknown** instead of yanking it there.
  Never guess a joint's position from a photo and then command a move from that guess.
- **Hold versus release:** a powered servo holds; a released one under load falls to its stop, and the next order
  yanks it back at full speed. Video of a "release after every move" scheme showed the hand flopping over and being
  snapped back on each order. What worked: hold through a whole sequence, finish with a slow `rest` to a pose where
  nothing can fall, then stop the pulses. An automatic rest after a long idle (this robot used 10 minutes) moves
  the arm with nobody watching: add it only if the builder agrees. On an explicit "stop", cut everything
  immediately.
- **Don't fight a stall:** never re-send orders in a loop to push a stuck joint, and never leave a script re-sending
  a pose to "keep it there". Holding against an obstacle heats the servo and browns out the board.
- **Grippers:** close to the object's width (a pen: about 10 mm), never past it. "Tighter" means a few millimetres
  more at a time. Limit the opening in firmware so the claws can't run off their gear.
- **Uncommanded motion while released** points to a loose signal jumper picking up noise. Secure the connectors;
  servos with position feedback are the real fix.
- Signs of a damaged servo: it buzzes but doesn't turn under load, or snaps at one end. Swap it before blaming code.

## Sensors

- **Magnetic angle sensor (AS5600):** needs a **diametrically** magnetised magnet, centred, 1–2 mm from the chip. Two
  small discs stacked give an axial field it can't read; two discs side by side with opposite poles up works. Read the
  raw angle register (0x0C): the filtered register showed a dead band at the 359°→0° wrap that looked like a
  mechanical fault. Check the magnet-detected flag and the AGC value (a strong field is a low AGC). Wrap angle
  differences to ±π when you compute speed.
- **Magnets:** ask which magnet before drawing its pocket. One pocket was drawn for a magnet the builder didn't have;
  the next was drawn from an eyeball size and came out 25 % too small.
- **IMU:** map the chip's axes into the robot frame for how the board is mounted, then check every sign by hand:
  tilt forward and see the pitch sign, roll each wheel forward and see its speed sign.
- **A phone as a sensor:** Android throttles background apps. Termux's sensor reader returned `{}` whenever the
  Termux app itself wasn't running, and the low-memory killer kept killing the helper process. Keep the service in
  the foreground, or use a native reader running as root.

## Firmware safety patterns

- **Dead-man timer:** stop the motors if no command arrives within about 0.4 s. The sender repeats commands faster
  than that.
- **Time comparisons:** use signed differences, `(int32_t)(now - last) > TIMEOUT`. An unsigned comparison cancelled
  every order the instant it arrived; it hid until the first real drive. A later version of the same bug started a
  "rest" in the middle of a dance.
- **Caps in the board itself:** duty limits, servo speed limits and joint limits live in the firmware and are saved
  on the board, so no script or model above can exceed them.
- **Typed self-tests over serial:** `pins` (print the map), `high` (hold all control pins at 3.3 V for measuring),
  `scan` (I2C), `enc` (angle sensor), `m L 0.3` (one motor, 2 s), `why` (last reset reason). These turn wiring
  debugging into a checklist.
- Save calibration (flips, limits, park pose) in flash (ESP32: Preferences/NVS).

## Wi-Fi and over-the-air updates (ESP32)

- ESP32s join 2.4 GHz only. Many home routers isolate 2.4 GHz clients from each other with no switch to turn it off.
  A dedicated access point fixes it; a phone hotspot worked, but Android turns an idle hotspot off after about 10
  minutes and may pick a new subnet after a restart.
- **Find the board by a UDP broadcast beacon, not a fixed IP.** Every script with a hard-coded address broke the day
  the hotspot came back on a new subnet.
- ESP32 Arduino core 2.x auto-reconnect retries a missing AP but gives up for good after a wrong-password failure.
  Add your own retry. When changing Wi-Fi credentials: board online → new credentials in firmware → OTA → only then
  change the access point.
- After an OTA update the ESP32 may boot from the second app slot, so a later cable flash to 0x10000 doesn't take
  effect. Erase otadata too (`esptool.py erase_region 0xe000 0x2000`).
- Keep Wi-Fi secrets in a git-ignored header with an example file next to it.

## Driving hardware from an agent session (Claude or scripts)

- Before any command that moves something, check what else is driving that board: autonomous loops, other scripts,
  another session. Two sessions drove the same arm one night, and a manual "close" collided with an autonomous
  "release". Stop the other driver, or send the order through it.
- Stop your own processes by PID. `pkill -f NAME` inside `ssh host '... NAME ...'` matches the ssh shell's own
  command line and kills it; bracket a letter (`[N]AME`) or run the kill in a separate call.
- Clean up after each session: a vision loop left running for an hour took a phone to 74 °C, and audio daemons
  leaked one copy per run for days. List processes, stop leftovers by PID, restore any setting you changed (screen
  timeout etc.).
- Know what a "stop" script does before using it to clean up: one "stop everything" script parked the arm first,
  which moves servos.
- Hardware that sits in someone's room: say what you are about to move, and when.
