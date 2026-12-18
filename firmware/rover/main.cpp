// Rover drive firmware. The brain board joins the home Wi-Fi and takes track orders from the phone over UDP.
//
// Orders, one per UDP packet to port 4210, as text:
//   d LEFT RIGHT   each track's duty, -1..1 (cut to +-MAX_DUTY). Send it again at least every 0.4 s.
//   stop           both tracks off
//   ?              no change, just report
//   flip L, flip R turn that track's direction round and remember it (for a motor wired the other way round)
//   swap           exchange left and right and remember it (for motors plugged into each other's outputs)
//   cal            show those three settings
// Orders are answered with:  s VBAT LEFT RIGHT AGE_MS RSSI      and flip, swap, cal with:  cal flipL=0 flipR=0 swap=0
//   VBAT battery volts, LEFT RIGHT the duties applied right now, AGE_MS since the last order, RSSI Wi-Fi signal (dBm).
// Arm servos, signal wire only (their power is separate):  1 shoulder = brain-board pin 9, 2 elbow = 10, 3 wrist = 11,
// 4 gripper = 12. While a servo is off its pin is held low. These four were measured bare on 2026-12-12 (probe: nothing
// pulls them either way; they are the unused camera socket's). Not for servos: 4, 5, 38, 39, which the board itself
// holds high, so a servo on them would see a never-ending pulse each time the board restarts.
//   sv N US        servo N to a pulse of US microseconds (500..2500; 1500 is the middle). It travels there slowly and
//                  then STAYS POWERED, holding the joint. (2026-12-12 the rule was "never held": pulses stopped 0.6 s
//                  after arriving. A video on 2026-12-13 showed the cost: the hand drops over at the wrist the moment
//                  it is let go, and the next order yanks it back at the servo's own full speed. The user then
//                  allowed holding: "if it want to hold that is also okey".) Letting go is "sv rest", below.
//   sv rest        the way to let go without anything dropping: each joint that has a resting place (the place it
//                  would fall to anyway) travels there slowly, and once all have arrived every signal stops. The
//                  board does this by itself after SV_IDLE_MS without any sv order, so a forgotten arm is not
//                  held all night.   sv rest N US   sets and saves joint N's resting place (0 = none: it is let
//                  go where it stands).   Any new "sv N US" order cancels a rest that is under way.
//                  An order beyond a servo's own limits stops at the limit (sv lim shows them, sv lim N LO HI sets
//                  and saves a pair; the gripper's upper limit keeps the claws on their gear).
//                  The next order starts from the place the servo was left at, so it is slow too. An order for the
//                  place it was already left at does nothing (sending the same order again must not power it again).
//                  PARKED (2026-12-19, the user's: "bring the arm to resting place before shutting down so when next
//                  time it switches on it knows where the arms are"): when a rest has finished, every joint's place
//                  is saved on the board and the arm counts as parked ("parked" at the end of the sv answer). After
//                  a restart a parked arm's places are known again, so the first order is slow like any other. The
//                  first order that moves a joint clears it; a restart in the middle of a move leaves the places
//                  unknown. An order for a joint whose place is unknown is REFUSED (it used to jump there at the
//                  servo's own full speed): "sv at" (below) tells the board where it is first.
//   sv speed US    how fast the servos travel, in microseconds of pulse a second (20..55; 11 = one degree). Saved on
//                  the board. 55, about 5 degrees a second, is both the default and the most any order can ask for
//                  (the user's, 2026-12-13: "max 5 per second only"; before that 55 and then 20 degrees a second
//                  were "too fast, that will slip the gears"). "sv speed" alone shows it.
//   sv at N US     servo N is sitting at US right now (it is off): no pulses, the board only notes the place, so the
//                  next order travels slowly from there. For after a restart or after a joint was re-clipped.
//   sv N off       stop that servo's pulses at once, even on the way. Where it had got to is kept.
//   sv off         all four at once
//   sv             no change, just report
//   b DUTY         the arm base's motor, -1..1 (cut to +-BASE_MAX). Like d: send it again at least every 0.4 s, or it stops.
//                  Answered with:  b DUTY_NOW ANGLE   (ANGLE from the sensor, or -1). Second motor driver: IN1 = pin 16,
//                  IN2 = pin 17, its ENA jumper left on. "stop" stops it too.
//   why            why the board last restarted, and how often:  why brownout boots 7 (brownout 5 poweron 1 other 1) up 12 s
//                  brownout = the 5 V dipped; poweron = power was lost altogether (the counts start again then);
//                  panic/wdt = the program itself crashed; software = a restart asked for (an update).
//   enc            the arm base's angle sensor (on pins 41 SDA, 42 SCL):  enc 123.4 magnet ok agc 5   or   enc none
//                  magnet: ok, weak, strong, none (chip answers but sees no magnet). The bus is started by the first enc.
//   probe 4 5 6    what is on any unused pins: f nothing, H held high, L held low, x not to be touched
//   svpins         each servo pin: the pulse measured on it (pulse-1500) if that servo is on, otherwise what the pin
//                  reads when the board leaves it alone (free, held-high, held-low)
// sv orders are answered with:  sv 1:1500 2:off 3:1200>1800 4:off@1744
//   1200>1800 on the way (pulse now > where it is heading), 1500 just arrived (pulses stop in a moment),
//   off@1744 no pulses, left at 1744,  off no pulses and the place is not known (nothing ordered since the restart)
// Safety: when no order has arrived for CMD_TIMEOUT_MS (Wi-Fi dropped, phone program stopped), both tracks stop.
// Finding it: every 2 s it broadcasts "rover IP VBAT" to UDP port 4211, so the phone needs no address written down.
// The same orders work on both USB sockets as typed lines, plus: ip, vbat, help.
// Wi-Fi name and password: rover/wifi_secret.h (git-ignored; copy rover/wifi_secret.example.h).
// Updates over Wi-Fi (no cable): espota.py -i BOARD_IP -f firmware.bin from the phone; both tracks stop when one starts.
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "esp_system.h"
#include "soc/gpio_periph.h"
#include "soc/io_mux_reg.h"
#include "pins.h"
#include "wifi_secret.h"

static const uint16_t CMD_PORT = 4210, BEACON_PORT = 4211;
static const uint32_t CMD_TIMEOUT_MS = 400;  // no order for this long: both tracks stop
static const float MAX_DUTY = 1.0f;          // the L298N board loses ~2 V: below ~0.6 the tracks barely move
static const float RAMP_PER_S = 3.0f;        // a track's duty changes no faster than this, so a start is not a kick
static const float VBAT_SCALE = (100.0f + 22.0f) / 22.0f;
static const int PWM_HZ = 20000, PWM_BITS = 10, CH_A = 0, CH_B = 1;
static const int LED_PIN = 48;

// Arm servos. Their pins are not in pins.h (that file is generated from the balancer's schematic). PWM channels 0 and 1
// (timer 0) are the tracks; the servos' 2..5 use timers 1 and 2, so nothing of the tracks' is shared.
static const int SV_N = 4;
static const int SV_PIN[SV_N] = {9, 10, 11, 12}, SV_CH[SV_N] = {2, 3, 4, 5};  // shoulder, elbow, wrist, gripper
static const int SV_HZ = 50, SV_BITS = 14;         // a pulse every 20 ms, in steps of 1.2 microseconds
static const int SV_MIN_US = 500, SV_MAX_US = 2500;
// Each servo's own travel limits: an order beyond them stops at the limit. The gripper's upper one keeps the claws on
// their gear (the user's, 2026-12-12: open no further than 60 % of the way from closed 620 to fully open 2376).
// "sv lim N LO HI" changes a pair and saves it on the board.
static int sv_lo[4] = {500, 500, 500, 500}, sv_hi[4] = {2500, 2500, 2500, 1674};
static const int SV_SPEED_MIN = 20, SV_SPEED_MAX = 55;  // no order, from any program, moves a servo faster than MAX
static float sv_speed = SV_SPEED_MAX;              // travel speed in microseconds a second: about 5 degrees a second.
                                                   // "sv speed US" changes and saves it, within MIN..MAX.
static const uint32_t SV_REST_MS = 600;            // "sv rest": pulses stop this long after the last pulse reached its
                                                   // resting place (time for the servo itself to get there).
static const uint32_t SV_IDLE_MS = 10UL * 60 * 1000;  // no sv order for this long while holding: rest by itself
static int sv_rest[4] = {0, 0, 2400, 0};           // resting places; 0 = none. Wrist: folded over, where the hand falls
                                                   // to when the arm stands up (seen in the user's video, 2026-12-13)
static bool sv_resting;                            // a "sv rest" is under way
static bool sv_parked;                             // the last rest finished and nothing has moved since; saved
static uint32_t sv_order_ms;                       // when the last sv order came
static float sv_us[SV_N], sv_goal[SV_N];
static bool sv_on[SV_N], sv_known[SV_N];           // known: sv_us is where this servo was last left
static uint32_t sv_there_ms[SV_N];                 // when its pulse reached the goal
// Arm base motor, on a second motor driver whose enable jumper stays on: IN2 sets the direction and IN1 carries the
// pulses (turned upside down when going backwards), so one PWM channel is enough. Both low = off.
static const int BASE_IN1 = 16, BASE_IN2 = 17, CH_BASE = 6;  // PWM channel 6 = timer 3: nothing shared with tracks or servos
static const float BASE_MAX = 0.6f;
static float base_goal = 0, base_duty = 0;
static uint32_t base_last_ms = 0;
static bool base_cmd = false;
// Restart counts, kept in memory that survives every restart except a loss of power.
RTC_NOINIT_ATTR static uint32_t boot_magic, boots, boots_brownout, boots_crash;
static const char *boot_why = "?";
static bool enc_up = false;  // the angle sensor's bus has been started (pins 41 and 42 are then its own)

static WiFiUDP udp;
static float target[2] = {0, 0}, duty[2] = {0, 0};  // 0 = the robot's left track, 1 = its right
static uint32_t last_cmd_ms = 0;
static bool have_cmd = false, udp_open = false;
static float vbat_v = 0;
static Preferences prefs;
static bool flip[2] = {false, false}, swapped = false;  // how the motors turned out to be wired; kept in the board's memory

static void say(const char *fmt, ...) {
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    Serial.print(buf);
    Serial0.print(buf);
}

// side: 0 = the robot's left track, 1 = its right. Positive duty = forwards, the way the phone's screen looks.
static void apply(int side, float d) {
    int ch = swapped ? 1 - side : side;  // which half of the motor driver this track's motor is on
    if (flip[side]) d = -d;
    int in1 = ch == 0 ? PIN_AIN1 : PIN_BIN1, in2 = ch == 0 ? PIN_AIN2 : PIN_BIN2;
    digitalWrite(in1, d > 0);
    digitalWrite(in2, d < 0);
    ledcWrite(ch == 0 ? CH_A : CH_B, (int)(fabsf(d) * ((1 << PWM_BITS) - 1)));
}

static void order(float left, float right) {
    target[0] = constrain(left, -MAX_DUTY, MAX_DUTY);
    target[1] = constrain(right, -MAX_DUTY, MAX_DUTY);
    last_cmd_ms = millis();
    have_cmd = true;
}

static void base_apply(float d) {
    const int full = (1 << PWM_BITS) - 1;
    int on = (int)(fabsf(d) * full);
    bool back = d < 0 && on > 0;
    digitalWrite(BASE_IN2, back);
    ledcWrite(CH_BASE, back ? full - on : on);
}

static void sv_write(int i) { ledcWrite(SV_CH[i], (uint32_t)(sv_us[i] * SV_HZ * (1 << SV_BITS) / 1e6f + 0.5f)); }

static void sv_off(int i) {
    if (!sv_on[i]) return;
    ledcWrite(SV_CH[i], 0);
    ledcDetachPin(SV_PIN[i]);
    pinMode(SV_PIN[i], OUTPUT);
    digitalWrite(SV_PIN[i], LOW);
    sv_on[i] = false;
}

static void sv_park(bool p) {  // saved only when it changes: a rest is rare, a move clears it once
    if (p == sv_parked) return;
    sv_parked = p;
    prefs.putBool("svpark", p);
    if (p) {
        char key[8];
        for (int j = 0; j < SV_N; j++)
            snprintf(key, sizeof key, "svat%d", j + 1), prefs.putInt(key, sv_known[j] ? (int)lroundf(sv_us[j]) : 0);
    }
}

// false: refused, because the board does not know where that servo is (a first pulse would yank it at full speed)
static bool sv_set(int i, int us) {
    if (!sv_known[i]) return false;
    us = constrain(us, sv_lo[i], sv_hi[i]);
    sv_order_ms = millis();
    if (us == (int)lroundf(sv_goal[i]) && sv_us[i] == sv_goal[i]) return true;  // already there: no new pulses
    sv_park(false);
    sv_goal[i] = us;
    sv_there_ms[i] = millis();
    if (sv_on[i]) return true;       // already running: the loop walks it there
    ledcSetup(SV_CH[i], SV_HZ, SV_BITS);
    ledcAttachPin(SV_PIN[i], SV_CH[i]);
    sv_write(i);
    sv_on[i] = true;
    return true;
}

// A running servo's pin: the pulse really on the pin, measured. An idle one: what it reads when the board only tugs it
// weakly down, then weakly up (a bare pin follows both tugs); then it is held low again.
static void sv_pins(char *out, size_t n) {
    int k = snprintf(out, n, "svpins");
    for (int i = 0; i < SV_N && k < (int)n; i++) {
        if (sv_on[i]) {
            PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[SV_PIN[i]]);  // attaching the pulse output switched the pin's read-back off
            k += snprintf(out + k, n - k, " %d:pulse-%lu", SV_PIN[i], pulseIn(SV_PIN[i], HIGH, 60000));
            continue;
        }
        pinMode(SV_PIN[i], INPUT_PULLDOWN);
        delay(3);
        int dn = digitalRead(SV_PIN[i]);
        pinMode(SV_PIN[i], INPUT_PULLUP);
        delay(3);
        int up = digitalRead(SV_PIN[i]);
        pinMode(SV_PIN[i], OUTPUT);
        digitalWrite(SV_PIN[i], LOW);
        k += snprintf(out + k, n - k, " %d:%s", SV_PIN[i], dn == 0 && up == 1 ? "free" : dn == 1 && up == 1 ? "held-high" :
                                                            dn == 0 && up == 0 ? "held-low" : "odd");
    }
}

// "probe 4 5 6": what each named pin reads when the board only tugs it weakly down, then weakly up, and then lets it be.
// f = follows both tugs (nothing on it), H = stays high, L = stays low, x = not a pin to touch: the rover's own wires
// (motor driver, battery gauge), the servo pins, and the board's own (USB, memory, serial).
static void probe(const char *a, char *out, size_t n) {
    int k = snprintf(out, n, "probe");
    for (char *e; k < (int)n - 8; a = e) {
        long p = strtol(a, &e, 10);
        if (e == a) break;
        bool mine = p == PIN_VBAT || p == PIN_AIN1 || p == PIN_AIN2 || p == PIN_BIN1 || p == PIN_BIN2 || p == PIN_PWMA || p == PIN_PWMB;
        for (int i = 0; i < SV_N; i++) mine |= p == SV_PIN[i];
        mine |= enc_up && (p == PIN_I2C0_SDA || p == PIN_I2C0_SCL);
        mine |= p == BASE_IN1 || p == BASE_IN2;
        if (mine || p < 1 || p > 47 || p == 19 || p == 20 || (p >= 22 && p <= 37) || p == 43 || p == 44) {
            k += snprintf(out + k, n - k, " %ld:x", p);
            continue;
        }
        pinMode(p, INPUT_PULLDOWN);
        delay(3);
        int dn = digitalRead(p);
        pinMode(p, INPUT_PULLUP);
        delay(3);
        int up = digitalRead(p);
        pinMode(p, INPUT);
        k += snprintf(out + k, n - k, " %ld:%s", p, dn == 0 && up == 1 ? "f" : dn == 1 && up == 1 ? "H" : dn == 0 && up == 0 ? "L" : "?");
    }
}

// The arm base's angle sensor (AS5600, address 0x36) on the first sensor bus. Raw angle (0x0C), as in hwtest.
static bool enc_rd(uint8_t reg, uint8_t *o, uint8_t k) {
    Wire.beginTransmission(0x36);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)0x36, k) != k) return false;
    for (uint8_t i = 0; i < k; i++) o[i] = Wire.read();
    return true;
}

static bool enc_swapped = false;  // the sensor answered with its two signal wires the other way round

static void enc_bus(bool swapped) {
    if (enc_up) Wire.end();
    Wire.begin(swapped ? PIN_I2C0_SCL : PIN_I2C0_SDA, swapped ? PIN_I2C0_SDA : PIN_I2C0_SCL, 100000);
    Wire.setTimeOut(20);
    delay(5);  // a read sent straight after the bus starts gets no answer (seen 2026-12-12)
    enc_up = true;
    enc_swapped = swapped;
}

// "encdbg": each step of a read, both ways round: address answer, register write with and without a stop, bytes read.
static void enc_debug(char *out, size_t n) {
    int k = snprintf(out, n, "encdbg");
    for (int sw = 0; sw < 2 && k < (int)n; sw++) {
        enc_bus(sw);
        delay(5);
        Wire.beginTransmission(0x36);
        int ack = Wire.endTransmission();
        Wire.beginTransmission(0x36);
        Wire.write(0x0B);
        int e1 = Wire.endTransmission(false);
        int n1 = Wire.requestFrom((uint8_t)0x36, (uint8_t)1);
        int v1 = n1 ? Wire.read() : -1;
        Wire.beginTransmission(0x36);
        Wire.write(0x0B);
        int e2 = Wire.endTransmission(true);
        int n2 = Wire.requestFrom((uint8_t)0x36, (uint8_t)1);
        int v2 = n2 ? Wire.read() : -1;
        k += snprintf(out + k, n - k, " %s ack%d ns:%d/%d/%d st:%d/%d/%d", sw ? "swapped" : "drawn", ack, e1, n1, v1, e2, n2, v2);
    }
    enc_bus(false);
}

// Tries the wires as drawn (SDA 41, SCL 42); if the chip does not answer, the other way round, and stays with what works.
static void enc_order(char *out, size_t n) {
    if (!enc_up) enc_bus(false);
    uint8_t st, a[2], agc;
    bool ok = enc_rd(0x0B, &st, 1);
    if (!ok) {
        enc_bus(!enc_swapped);
        ok = enc_rd(0x0B, &st, 1);
    }
    if (!ok || !enc_rd(0x0C, a, 2) || !enc_rd(0x1A, &agc, 1)) {
        int others = 0, first = 0;  // does any other chip answer on these two wires?
        for (int addr = 8; addr < 120; addr++) {
            Wire.beginTransmission(addr);
            if (Wire.endTransmission() == 0 && !others++) first = addr;
        }
        snprintf(out, n, "enc none (pins %d/%d, tried both ways round; other chips answering: %d%s)", PIN_I2C0_SDA, PIN_I2C0_SCL,
                 others, others ? (String(", first 0x") + String(first, HEX)).c_str() : "");
        return;
    }
    snprintf(out, n, "enc %.1f magnet %s agc %d%s", (((a[0] & 0x0F) << 8) | a[1]) * 360.0f / 4096.0f,
             !(st & 0x20) ? "none" : (st & 0x10) ? "weak" : (st & 0x08) ? "strong" : "ok", agc,
             enc_swapped ? " (wires swapped: SDA is on 42, SCL on 41)" : "");
}

// The text after "sv". Writes the answer into out.
static void sv_order(const char *a, char *out, size_t n) {
    int i, us;
    char w[8];
    while (*a == ' ') a++;
    if (!strncmp(a, "pins", 4)) {
        sv_pins(out, n);
        return;
    }
    if (!strncmp(a, "lim", 3)) {
        int lo, hi;
        if (sscanf(a + 3, "%d %d %d", &i, &lo, &hi) == 3) {
            if (i < 1 || i > SV_N || lo < SV_MIN_US || hi > SV_MAX_US || lo >= hi) {
                snprintf(out, n, "sv lim: say  sv lim N LO HI,  N 1..%d, %d <= LO < HI <= %d", SV_N, SV_MIN_US, SV_MAX_US);
                return;
            }
            char key[8];
            sv_lo[i - 1] = lo, sv_hi[i - 1] = hi;
            snprintf(key, sizeof key, "svlo%d", i), prefs.putInt(key, lo);
            snprintf(key, sizeof key, "svhi%d", i), prefs.putInt(key, hi);
        }
        int k = snprintf(out, n, "sv lim");
        for (int j = 0; j < SV_N && k < (int)n; j++) k += snprintf(out + k, n - k, " %d:%d-%d", j + 1, sv_lo[j], sv_hi[j]);
        return;
    }
    if (!strncmp(a, "speed", 5)) {
        if (sscanf(a + 5, "%d", &us) == 1) {
            sv_speed = constrain(us, SV_SPEED_MIN, SV_SPEED_MAX);
            prefs.putInt("svspd", (int)sv_speed);
        }
        snprintf(out, n, "sv speed %d (about %d degrees a second)", (int)sv_speed, (int)lroundf(sv_speed / 11.1f));
        return;
    }
    if (!strncmp(a, "rest", 4)) {
        if (sscanf(a + 4, "%d %d", &i, &us) == 2) {
            if (i < 1 || i > SV_N || (us != 0 && (us < SV_MIN_US || us > SV_MAX_US))) {
                snprintf(out, n, "sv rest: say  sv rest  or  sv rest N US,  N 1..%d, US %d..%d or 0 for none", SV_N, SV_MIN_US, SV_MAX_US);
                return;
            }
            char key[8];
            sv_rest[i - 1] = us;
            snprintf(key, sizeof key, "svrs%d", i), prefs.putInt(key, us);
            snprintf(out, n, "sv rest places 1:%d 2:%d 3:%d 4:%d", sv_rest[0], sv_rest[1], sv_rest[2], sv_rest[3]);
            return;
        }
        for (int j = 0; j < SV_N; j++)
            if (sv_rest[j] && sv_known[j]) sv_set(j, sv_rest[j]);  // a joint whose place is unknown is not moved
        sv_resting = true;
    } else if (!strncmp(a, "at", 2)) {
        if (sscanf(a + 2, "%d %d", &i, &us) != 2 || i < 1 || i > SV_N || us < SV_MIN_US || us > SV_MAX_US) {
            snprintf(out, n, "sv at: say  sv at N US,  N 1..%d, US %d..%d", SV_N, SV_MIN_US, SV_MAX_US);
            return;
        }
        if (!sv_on[i - 1]) {  // a running servo is left alone
            if (us != (int)lroundf(sv_us[i - 1]) || !sv_known[i - 1]) sv_park(false);  // the saved places are stale
            sv_us[i - 1] = sv_goal[i - 1] = us, sv_known[i - 1] = true;
        }
    } else if (!strncmp(a, "off", 3)) {
        for (int j = 0; j < SV_N; j++) sv_off(j);
        sv_resting = false;
    } else if (sscanf(a, "%d %d", &i, &us) == 2 || sscanf(a, "%d %7s", &i, w) == 2) {
        bool off = sscanf(a, "%d %d", &i, &us) != 2;
        if (i < 1 || i > SV_N || (off && strcmp(w, "off"))) {
            snprintf(out, n, "sv: say  sv N US  or  sv N off,  N 1..%d, US %d..%d", SV_N, SV_MIN_US, SV_MAX_US);
            return;
        }
        if (off) sv_off(i - 1);
        else if (sv_set(i - 1, us)) sv_resting = false;
        else {
            snprintf(out, n, "sv %d refused: its place is not known (sv at %d US first)", i, i);
            return;
        }
    }
    int k = snprintf(out, n, sv_resting ? "sv resting" : "sv");
    for (int j = 0; j < SV_N && k < (int)n; j++) {
        if (!sv_on[j] && sv_known[j]) k += snprintf(out + k, n - k, " %d:off@%d", j + 1, (int)lroundf(sv_us[j]));
        else if (!sv_on[j]) k += snprintf(out + k, n - k, " %d:off", j + 1);
        else if (fabsf(sv_goal[j] - sv_us[j]) < 0.5f) k += snprintf(out + k, n - k, " %d:%d", j + 1, (int)lroundf(sv_us[j]));
        else k += snprintf(out + k, n - k, " %d:%d>%d", j + 1, (int)lroundf(sv_us[j]), (int)lroundf(sv_goal[j]));
    }
    if (sv_parked && k < (int)n) snprintf(out + k, n - k, " parked");
}

static void report(char *out, size_t n) {
    uint32_t age = have_cmd ? millis() - last_cmd_ms : 0;
    snprintf(out, n, "s %.2f %.3f %.3f %lu %d", vbat_v, duty[0], duty[1], (unsigned long)age, (int)WiFi.RSSI());
}

// One line, from Wi-Fi or a USB socket. Writes the answer into out. Returns false for a word it does not know.
static bool handle(const char *line, char *out, size_t n) {
    float l, r;
    bool cal = !strncmp(line, "cal", 3), fl = !strncmp(line, "flip L", 6), fr = !strncmp(line, "flip R", 6),
         sw = !strncmp(line, "swap", 4);
    if (cal || fl || fr || sw) {
        if (!cal) {  // stop first, so nothing jumps when a setting changes under a running track
            order(0, 0);
            duty[0] = duty[1] = 0;
            apply(0, 0);
            apply(1, 0);
            if (fl) flip[0] = !flip[0];
            if (fr) flip[1] = !flip[1];
            if (sw) swapped = !swapped;
            prefs.putBool("flipL", flip[0]);
            prefs.putBool("flipR", flip[1]);
            prefs.putBool("swap", swapped);
        }
        snprintf(out, n, "cal flipL=%d flipR=%d swap=%d", flip[0], flip[1], swapped);
        return true;
    }
    float bd;
    if (sscanf(line, "b %f", &bd) == 1) {
        base_goal = constrain(bd, -BASE_MAX, BASE_MAX);
        base_last_ms = millis();
        base_cmd = true;
        uint8_t a[2];
        float deg = enc_up && enc_rd(0x0C, a, 2) ? (((a[0] & 0x0F) << 8) | a[1]) * 360.0f / 4096.0f : -1.0f;
        snprintf(out, n, "b %.3f %.1f", base_duty, deg);
        return true;
    }
    if (!strncmp(line, "why", 3)) {
        snprintf(out, n, "why %s boots %lu (brownout %lu crash %lu) up %lu s radio %.1f dBm", boot_why, (unsigned long)boots,
                 (unsigned long)boots_brownout, (unsigned long)boots_crash, (unsigned long)(millis() / 1000),
                 (int)WiFi.getTxPower() * 0.25f);
        return true;
    }
    if (!strncmp(line, "encdbg", 6)) {
        enc_debug(out, n);
        return true;
    }
    if (!strncmp(line, "enc", 3)) {
        enc_order(out, n);
        return true;
    }
    if (!strncmp(line, "probe", 5)) {
        probe(line + 5, out, n);
        return true;
    }
    if (!strncmp(line, "sv", 2)) {
        sv_order(line + 2, out, n);
        return true;
    }
    if (sscanf(line, "d %f %f", &l, &r) == 2) order(l, r);
    else if (!strncmp(line, "stop", 4)) {
        order(0, 0);
        base_goal = 0;
    }
    else if (line[0] != '?') return false;
    report(out, n);
    return true;
}

// Wiring check from the board's side: does each control pin really go high and low when the board drives it?
// One pin at a time, the others low, so the motor driver never switches a motor on.
static void pin_check() {
    static const struct { const char *name; int pin; } P[] = {{"PWMA", PIN_PWMA}, {"AIN1", PIN_AIN1}, {"AIN2", PIN_AIN2},
                                                              {"PWMB", PIN_PWMB}, {"BIN1", PIN_BIN1}, {"BIN2", PIN_BIN2}};
    order(0, 0);
    duty[0] = duty[1] = 0;
    ledcDetachPin(PIN_PWMA);
    ledcDetachPin(PIN_PWMB);
    for (auto &p : P) { pinMode(p.pin, OUTPUT); digitalWrite(p.pin, LOW); }
    for (auto &p : P) {
        digitalWrite(p.pin, HIGH);
        delay(3);
        int hi = digitalRead(p.pin);
        digitalWrite(p.pin, LOW);
        delay(3);
        int lo = digitalRead(p.pin);
        pinMode(p.pin, INPUT_PULLUP);
        delay(3);
        int pu = digitalRead(p.pin);
        pinMode(p.pin, OUTPUT);
        digitalWrite(p.pin, LOW);
        say("PIN %-4s brain board %-2d  driven high reads %d, driven low reads %d, left alone reads %d: %s\n", p.name, p.pin, hi,
            lo, pu, hi == 1 && lo == 0 ? (pu ? "fine at the board" : "weakly pulled down") : hi == 0 ? "HELD LOW" : "HELD HIGH");
    }
    ledcAttachPin(PIN_PWMA, CH_A);
    ledcAttachPin(PIN_PWMB, CH_B);
    apply(0, 0);
    apply(1, 0);
}

// Health check of the radio: how many Wi-Fi networks can the board hear, and is the home network one of them?
static void wifi_scan() {
    order(0, 0);
    say("SCAN listening for Wi-Fi networks, about 4 s...\n");
    int n = WiFi.scanNetworks();
    int home = -200;
    for (int i = 0; i < n; i++)
        if (WiFi.SSID(i) == WIFI_NAME && WiFi.RSSI(i) > home) home = WiFi.RSSI(i);
    if (n < 0) say("SCAN failed (%d)\n", n);
    else if (home > -200) say("SCAN heard %d networks; \"%s\" is one of them, signal %d dBm\n", n, WIFI_NAME, home);
    else say("SCAN heard %d networks, but not \"%s\"\n", n, WIFI_NAME);
    WiFi.scanDelete();
}

// Health check of the pins the rover uses or may use later (not the camera's pins, nor USB, serial, memory or LED):
// each is driven high and low in turn and read back.
static void spare_pin_check() {
    static const int P[] = {1, 2, 3, 14, 21, 38, 39, 40, 41, 42, 45, 46, 47};
    order(0, 0);
    duty[0] = duty[1] = 0;
    for (int i = 0; i < SV_N; i++) sv_off(i);  // this test drives the servo pins high: servos off first
    ledcDetachPin(PIN_PWMA);
    ledcDetachPin(PIN_PWMB);
    int bad = 0;
    for (int p : P) {
        pinMode(p, OUTPUT);
        digitalWrite(p, HIGH);
        delay(3);
        int hi = digitalRead(p);
        digitalWrite(p, LOW);
        delay(3);
        int lo = digitalRead(p);
        pinMode(p, INPUT);
        if (hi != 1 || lo != 0) {
            bad++;
            say("PIN %d BAD: driven high reads %d, driven low reads %d\n", p, hi, lo);
        }
    }
    for (int p : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    for (int p : SV_PIN) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    ledcAttachPin(PIN_PWMA, CH_A);
    ledcAttachPin(PIN_PWMB, CH_B);
    apply(0, 0);
    apply(1, 0);
    analogSetPinAttenuation(PIN_VBAT, ADC_11db);
    say("PINS %d of %d tested pins are fine%s\n", (int)(sizeof P / sizeof P[0]) - bad, (int)(sizeof P / sizeof P[0]),
        bad ? "" : " (1 2 3 14 21 38 39 40 41 42 45 46 47)");
}

// Holds all six control pins at 3.3 V, so each wire can be checked with a multimeter at the motor driver's end.
// With both direction pins of a motor high the driver brakes that motor, so nothing turns.
static void hold_high(int secs) {
    order(0, 0);
    duty[0] = duty[1] = 0;
    ledcDetachPin(PIN_PWMA);
    ledcDetachPin(PIN_PWMB);
    for (int p : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_PWMA, PIN_PWMB}) {  // direction pins first: brake, then speed
        pinMode(p, OUTPUT);
        digitalWrite(p, HIGH);
    }
    say("HIGH all six control pins at 3.3 V for %d s; any key ends it\n", secs);
    uint32_t start = millis();
    while (millis() - start < 1000UL * secs && !Serial.available() && !Serial0.available()) delay(20);
    for (int p : {PIN_PWMA, PIN_PWMB, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) digitalWrite(p, LOW);
    ledcAttachPin(PIN_PWMA, CH_A);
    ledcAttachPin(PIN_PWMB, CH_B);
    apply(0, 0);
    apply(1, 0);
    say("HIGH ended\n");
}

static void console(String line) {
    line.trim();
    if (!line.length()) return;
    char out[96];
    if (handle(line.c_str(), out, sizeof out)) {
        say("%s\n", out);
    } else if (line == "pins") {
        pin_check();
    } else if (line == "scan") {
        wifi_scan();
    } else if (line == "allpins") {
        spare_pin_check();
    } else if (line.startsWith("high")) {
        int secs = line.substring(4).toInt();
        hold_high(secs > 0 && secs <= 600 ? secs : 120);
    } else if (line == "ip") {
        if (WiFi.status() == WL_CONNECTED)
            say("WIFI joined \"%s\" as %s, signal %d dBm, orders on UDP port %u\n", WIFI_NAME, WiFi.localIP().toString().c_str(),
                (int)WiFi.RSSI(), CMD_PORT);
        else
            say("WIFI not joined to \"%s\" (state %d)%s\n", WIFI_NAME, (int)WiFi.status(),
                strlen(WIFI_PASSWORD) ? "" : ": no password in wifi_secret.h");
    } else if (line == "vbat") {
        say("VBAT %.2f V\n", vbat_v);
    } else {
        say("orders: d LEFT RIGHT (-1..1, repeat every 0.4 s) | stop | ? | flip L | flip R | swap | cal | ip | vbat\n");
        say("arm servos: sv N US (N 1..4, US 500..2500; pulses stop by themselves once it is there, never held)"
            " | sv N off | sv off | sv | svpins\n");
    }
}

void setup() {
    esp_reset_reason_t why = esp_reset_reason();
    if (boot_magic != 0xB007C0DE || why == ESP_RST_POWERON) {
        boot_magic = 0xB007C0DE;
        boots = boots_brownout = boots_crash = 0;
    }
    boots++;
    boot_why = why == ESP_RST_BROWNOUT ? "brownout" : why == ESP_RST_POWERON ? "poweron" : why == ESP_RST_SW ? "software" :
               why == ESP_RST_PANIC ? "panic" : (why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT) ? "wdt" :
               why == ESP_RST_EXT ? "reset-pin" : "other";
    if (why == ESP_RST_BROWNOUT) boots_brownout++;
    if (why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT) boots_crash++;
    Serial.setTxTimeoutMs(0);  // don't stall when the native USB socket has no listener
    Serial.begin(115200);
    Serial0.begin(115200);
    for (int p : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) {
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    for (int p : SV_PIN) {  // servo signals idle low until an sv order
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }
    pinMode(BASE_IN2, OUTPUT);  // arm base motor off: both of its pins low
    digitalWrite(BASE_IN2, LOW);
    ledcSetup(CH_BASE, PWM_HZ, PWM_BITS);
    ledcAttachPin(BASE_IN1, CH_BASE);
    ledcWrite(CH_BASE, 0);
    ledcSetup(CH_A, PWM_HZ, PWM_BITS);
    ledcSetup(CH_B, PWM_HZ, PWM_BITS);
    ledcAttachPin(PIN_PWMA, CH_A);
    ledcAttachPin(PIN_PWMB, CH_B);
    prefs.begin("rover", false);
    flip[0] = prefs.getBool("flipL", false);
    flip[1] = prefs.getBool("flipR", false);
    swapped = prefs.getBool("swap", false);
    for (int i = 0; i < SV_N; i++) {
        char key[8];
        snprintf(key, sizeof key, "svlo%d", i + 1), sv_lo[i] = prefs.getInt(key, sv_lo[i]);
        snprintf(key, sizeof key, "svhi%d", i + 1), sv_hi[i] = prefs.getInt(key, sv_hi[i]);
        snprintf(key, sizeof key, "svrs%d", i + 1), sv_rest[i] = prefs.getInt(key, sv_rest[i]);
        sv_speed = constrain(prefs.getInt("svspd", (int)sv_speed), SV_SPEED_MIN, SV_SPEED_MAX);
    }
    sv_parked = prefs.getBool("svpark", false);
    for (int i = 0; sv_parked && i < SV_N; i++) {  // parked when it was switched off: every place it was left at is known
        char key[8];
        snprintf(key, sizeof key, "svat%d", i + 1);
        int at = prefs.getInt(key, 0);
        if (at >= SV_MIN_US && at <= SV_MAX_US) sv_us[i] = sv_goal[i] = at, sv_known[i] = true;
    }
    apply(0, 0);
    apply(1, 0);
    analogSetPinAttenuation(PIN_VBAT, ADC_11db);
    neopixelWrite(LED_PIN, 0, 0, 0);  // LED off
    vbat_v = analogReadMilliVolts(PIN_VBAT) * VBAT_SCALE / 1000.0f;
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("rover");
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);  // radio always listening: orders arrive within milliseconds
    // The phone rides on the rover, a hand's width from this board (signal about -15 dBm). Full transmit power is not
    // needed, and its current peaks were dipping the 5 V and restarting the board while it joined (2026-12-12).
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    if (strlen(WIFI_PASSWORD)) WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
    delay(300);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);  // again: the first call is ignored if the radio had not started yet
    say("ROVER drive firmware; Wi-Fi \"%s\"%s\n", WIFI_NAME, strlen(WIFI_PASSWORD) ? "" : ": no password in wifi_secret.h");
}

void loop() {
    static String line, line0;
    static uint32_t last_step = 0, last_slow = 0, last_beacon = 0;
    static bool was_up = false, ota_on = false;
    uint32_t now = millis();

    bool up = WiFi.status() == WL_CONNECTED;
    // Off the Wi-Fi for 10 s: ask to join again, and keep asking. The radio's own retry gives up for good after some
    // failures (a join cut short by a dip in the 5 V, a wrong password), and then only a battery replug brought it back.
    static uint32_t last_join_ms = 0;
    if (up) last_join_ms = now;
    else if (strlen(WIFI_PASSWORD) && now - last_join_ms > 10000) {
        last_join_ms = now;
        WiFi.disconnect();
        WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
        WiFi.setTxPower(WIFI_POWER_8_5dBm);
    }
    if (up != was_up) {
        was_up = up;
        if (udp_open) udp.stop();
        udp_open = up && udp.begin(CMD_PORT);
        if (up) WiFi.setTxPower(WIFI_POWER_8_5dBm);
        if (up) say("WIFI joined as %s, signal %d dBm\n", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
        else say("WIFI lost\n");
        if (up && !ota_on) {  // updates over Wi-Fi; the tracks stop before the first byte is written
            ArduinoOTA.setHostname("rover");
            ArduinoOTA.setMdnsEnabled(false);
            ArduinoOTA.onStart([]() {
                target[0] = target[1] = duty[0] = duty[1] = 0;
                apply(0, 0);
                apply(1, 0);
                base_goal = base_duty = 0;
                base_apply(0);
                say("OTA update starting, tracks stopped\n");
            });
            ArduinoOTA.onEnd([]() { say("OTA update written, restarting\n"); });
            ArduinoOTA.onError([](ota_error_t e) { say("OTA update failed (%d)\n", (int)e); });
            ArduinoOTA.begin();
            ota_on = true;
        }
    }
    if (ota_on) ArduinoOTA.handle();

    if (udp_open) {
        char buf[64], out[96];
        for (int n = udp.parsePacket(); n > 0; n = udp.parsePacket()) {
            int k = udp.read(buf, sizeof buf - 1);
            buf[k > 0 ? k : 0] = 0;
            if (!handle(buf, out, sizeof out)) continue;
            udp.beginPacket(udp.remoteIP(), udp.remotePort());
            udp.print(out);
            udp.endPacket();
        }
        if (now - last_beacon >= 2000) {
            last_beacon = now;
            udp.beginPacket(IPAddress(255, 255, 255, 255), BEACON_PORT);
            udp.printf("rover %s %.2f", WiFi.localIP().toString().c_str(), vbat_v);
            udp.endPacket();
        }
    }

    for (int c; Serial.available() && (c = Serial.read()) >= 0;) {
        if (c == '\n' || c == '\r') { console(line); line = ""; }
        else if (line.length() < 64) line += (char)c;
    }
    for (int c; Serial0.available() && (c = Serial0.read()) >= 0;) {
        if (c == '\n' || c == '\r') { console(line0); line0 = ""; }
        else if (line0.length() < 64) line0 += (char)c;
    }

    // millis(), not `now`: an order taken during this pass is newer than `now`, and the unsigned difference would wrap
    if (have_cmd && millis() - last_cmd_ms > CMD_TIMEOUT_MS) {  // the order went stale: stop
        target[0] = target[1] = 0;
        have_cmd = false;
    }
    if (base_cmd && millis() - base_last_ms > CMD_TIMEOUT_MS) {  // the base's order went stale: stop
        base_goal = 0;
        base_cmd = false;
    }
    if (now - last_step >= 5) {  // 200 times a second: move each track's duty towards its order
        float dt = (now - last_step) / 1000.0f, step = RAMP_PER_S * dt;
        last_step = now;
        if (base_duty != base_goal) {
            base_duty += constrain(base_goal - base_duty, -step, step);
            base_apply(base_duty);
        }
        // Signed differences below: an order can arrive after this pass took its clock reading ("now"), and unsigned
        // "now - later" is 49 days, which made the arm rest in the middle of a dance (2026-12-13).
        bool any_on = false, all_there = true;
        for (int i = 0; i < SV_N; i++) {  // walk each running servo towards where it was told to go; there it is held
            if (!sv_on[i]) continue;
            any_on = true;
            if (sv_us[i] == sv_goal[i]) {
                all_there &= (int32_t)(now - sv_there_ms[i]) >= (int32_t)SV_REST_MS;
                continue;
            }
            all_there = false;
            sv_us[i] += constrain(sv_goal[i] - sv_us[i], -sv_speed * dt, sv_speed * dt);
            sv_write(i);
            sv_there_ms[i] = now;
        }
        if (sv_resting && all_there) {  // every joint is in its resting place: now, and only now, the signals stop
            for (int i = 0; i < SV_N; i++) sv_off(i);
            sv_resting = false;
            sv_park(true);              // every place saved: the next start-up knows where the arm is
        } else if (any_on && !sv_resting && (int32_t)(now - sv_order_ms) >= (int32_t)SV_IDLE_MS) {  // signed: see below  // forgotten: rest, do not hold all night
            for (int i = 0; i < SV_N; i++)
                if (sv_rest[i] && sv_known[i]) sv_set(i, sv_rest[i]);
            sv_resting = true;
        }
        for (int s = 0; s < 2; s++) {
            duty[s] += constrain(target[s] - duty[s], -step, step);
            apply(s, duty[s]);
        }
    }
    if (now - last_slow >= 100) {  // 10 times a second: battery voltage, smoothed
        last_slow = now;
        float v = analogReadMilliVolts(PIN_VBAT) * VBAT_SCALE / 1000.0f;
        vbat_v += 0.2f * (v - vbat_v);
    }
    delay(1);
}
