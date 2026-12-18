// Wiring self-test. Talks on both USB ports (native USB for the phone, COM/UART for a laptop).
// On boot and on "check" it reports PASS/FAIL per part; the RGB LED turns green when all pass.
// Commands: check, scan, imu, enc, vbat, watch, find, m L|R DUTY (-1..1, stops after 2 s), stop, help
#include <Arduino.h>
#include <Wire.h>
#include "pins.h"

static const int LED_PIN = 48, LED_DIM = 0;  // RGB LED level 0-255: off (the user finds it annoying)
static const uint8_t AS5600 = 0x36;
static uint8_t BMI160 = 0x68;  // gyro (bag R26388); check() switches to 0x69 if SAO is unconnected
static const float VBAT_SCALE = (100.0f + 22.0f) / 22.0f;
static const int PWM_HZ = 20000, PWM_BITS = 10, CH_A = 0, CH_B = 1;

static TwoWire &bus0 = Wire, &bus1 = Wire1;
static uint32_t motor_until = 0;

static void say(const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    Serial.print(buf);
    Serial0.print(buf);
}

static bool rd(TwoWire &w, uint8_t addr, uint8_t reg, uint8_t *out, size_t n) {
    w.beginTransmission(addr);
    w.write(reg);
    if (w.endTransmission(false) != 0) return false;
    if (w.requestFrom(addr, (uint8_t)n) != n) return false;
    for (size_t i = 0; i < n; i++) out[i] = w.read();
    return true;
}

static bool wr(TwoWire &w, uint8_t addr, uint8_t reg, uint8_t v) {
    w.beginTransmission(addr);
    w.write(reg);
    w.write(v);
    return w.endTransmission() == 0;
}

static bool present(TwoWire &w, uint8_t addr) {
    w.beginTransmission(addr);
    return w.endTransmission() == 0;
}

// With the internal pull-down on, a pin reads high only if an external pull-up (4.7-10k) is wired to it.
static bool has_pullup(int pin) {
    pinMode(pin, INPUT_PULLDOWN);
    delay(2);
    bool high = digitalRead(pin);
    pinMode(pin, INPUT);
    return high;
}

static bool bmi_up = false;

static bool bmi_start() {
    if (!wr(bus0, BMI160, 0x7E, 0x11)) return false;  // accelerometer normal mode
    delay(5);
    if (!wr(bus0, BMI160, 0x7E, 0x15)) return false;  // gyro normal mode
    delay(85);
    return true;
}

static bool bmi_read(float acc_g[3], float gyro_dps[3]) {
    uint8_t b[12];
    if (!rd(bus0, BMI160, 0x0C, b, 12)) return false;
    for (int i = 0; i < 3; i++) {
        gyro_dps[i] = (int16_t)(b[2 * i] | b[2 * i + 1] << 8) / 16.4f;   // +-2000 dps default
        acc_g[i] = (int16_t)(b[6 + 2 * i] | b[7 + 2 * i] << 8) / 16384.0f;  // +-2 g default
    }
    return true;
}

struct Enc { bool ok; float deg; bool magnet, weak, strong; int agc; };

static Enc enc_read(TwoWire &w) {
    Enc e{};
    uint8_t st, a[2], agc;
    // 0x0C is the raw angle. The filtered one at 0x0E holds still for about 1 deg where 360 wraps to 0 (the chip's own
    // dead band there), which showed as a slow spot once a turn on the arm gearbox bench.
    if (!rd(w, AS5600, 0x0B, &st, 1) || !rd(w, AS5600, 0x0C, a, 2) || !rd(w, AS5600, 0x1A, &agc, 1)) return e;
    e.ok = true;
    e.magnet = st & 0x20;
    e.weak = st & 0x10;
    e.strong = st & 0x08;
    e.deg = ((a[0] & 0x0F) << 8 | a[1]) * 360.0f / 4096.0f;
    e.agc = agc;
    return e;
}

static float vbat() { return analogReadMilliVolts(PIN_VBAT) * VBAT_SCALE / 1000.0f; }

static void motor(char side, float duty) {
    duty = constrain(duty, -1.0f, 1.0f);
    int in1 = side == 'L' ? PIN_AIN1 : PIN_BIN1, in2 = side == 'L' ? PIN_AIN2 : PIN_BIN2;
    digitalWrite(in1, duty > 0);
    digitalWrite(in2, duty < 0);
    ledcWrite(side == 'L' ? CH_A : CH_B, (int)(fabsf(duty) * ((1 << PWM_BITS) - 1)));
}

static void stop_motors() {
    motor('L', 0);
    motor('R', 0);
    motor_until = 0;
}

static void scan() {
    TwoWire *buses[] = {&bus0, &bus1};
    for (int b = 0; b < 2; b++) {
        say("SCAN bus%d:", b);
        int n = 0;
        for (uint8_t a = 1; a < 127; a++)
            if (present(*buses[b], a)) { say(" 0x%02X", a); n++; }
        say(n ? "\n" : " nothing\n");
    }
}

static int check() {
    int fails = 0;
    auto res = [&](bool ok, const char *part, const char *detail) {
        say("%s %-18s %s\n", ok ? "PASS" : "FAIL", part, detail);
        fails += !ok;
    };
    char d[96];

    // Pull-ups have to be measured before the I2C driver takes the pins.
    bus0.end();
    bus1.end();
    bool p0 = has_pullup(PIN_I2C0_SDA) && has_pullup(PIN_I2C0_SCL);
    bool p1 = has_pullup(PIN_I2C1_SDA) && has_pullup(PIN_I2C1_SCL);
    bus0.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, 400000);
    bus1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);
    res(p0, "pull-ups bus0", p0 ? "SDA/SCL pulled to 3.3 V" : "missing: 4.7k from IO41 and IO42 to 3.3 V");
    res(p1, "pull-ups bus1", p1 ? "SDA/SCL pulled to 3.3 V" : "missing: 4.7k from IO38 and IO39 to 3.3 V");

    uint8_t id = 0;
    bool bmi = false;
    for (uint8_t addr : {(uint8_t)0x68, (uint8_t)0x69})  // 0x69 when SAO is left unconnected
        if (!bmi && rd(bus0, addr, 0x00, &id, 1) && id == 0xD1) {
            if (addr != BMI160) bmi_up = false;
            BMI160 = addr;
            bmi = true;
        }
    if (bmi && !bmi_up) bmi_up = bmi_start();
    float acc[3], gyro[3];
    if (bmi && bmi_up && bmi_read(acc, gyro)) {
        float g = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        snprintf(d, sizeof d, "0x%02X, |acc| %.2f g (expect ~1.00 lying still)", BMI160, g);
        res(g > 0.8f && g < 1.2f, "R26388 (bus0)", d);
    } else {
        snprintf(d, sizeof d, id ? "wrong chip id 0x%02X" : "no answer: check 3V3, GND, SDA=IO41, SCL=IO42", id);
        res(false, "R26388 (bus0)", d);
    }

    TwoWire *buses[] = {&bus0, &bus1};
    const char *names[] = {"R175153 left (bus0)", "R175153 right (bus1)"};
    for (int b = 0; b < 2; b++) {
        Enc e = enc_read(*buses[b]);
        if (!e.ok)
            snprintf(d, sizeof d, "no answer: check VCC=3V3, GND, SDA=IO%d, SCL=IO%d", b ? PIN_I2C1_SDA : PIN_I2C0_SDA,
                     b ? PIN_I2C1_SCL : PIN_I2C0_SCL);
        else if (!e.magnet)
            snprintf(d, sizeof d, "chip OK, no magnet yet (normal until the wheel hub is on)");
        else
            snprintf(d, sizeof d, "magnet %s, angle %.1f deg, agc %d", e.weak ? "TOO WEAK" : e.strong ? "TOO STRONG" : "OK",
                     e.deg, e.agc);
        res(e.ok, names[b], d);
    }

    float v = vbat();
    snprintf(d, sizeof d, v < 1 ? "%.2f V (no battery yet, or divider not wired)" : "%.2f V (full 12.6, empty ~9.6)", v);
    res(v < 1 || (v > 9 && v < 13), "battery sense IO1", d);
    neopixelWrite(LED_PIN, fails ? LED_DIM : 0, fails ? 0 : LED_DIM, 0);
    say("RESULT %s (%d failed)\n", fails ? "FAIL" : "PASS", fails);
    return fails;
}

static void imu() {
    float a[3], g[3];
    if (!bmi_up) bmi_up = bmi_start();
    if (bmi_read(a, g)) say("IMU acc_g %.3f %.3f %.3f gyro_dps %.2f %.2f %.2f\n", a[0], a[1], a[2], g[0], g[1], g[2]);
    else say("IMU no answer\n");
}

static void enc() {
    TwoWire *buses[] = {&bus0, &bus1};
    for (int b = 0; b < 2; b++) {
        Enc e = enc_read(*buses[b]);
        if (e.ok) say("ENC %c angle %.1f magnet %d weak %d strong %d agc %d\n", "LR"[b], e.deg, e.magnet, e.weak, e.strong, e.agc);
        else say("ENC %c no answer\n", "LR"[b]);
    }
}

static String line;

static int read_char() {
    if (Serial.available()) return Serial.read();
    if (Serial0.available()) return Serial0.read();
    return -1;
}

static void watch() {
    say("WATCH 10 Hz, send any key to stop\n");
    while (read_char() < 0) {
        float a[3] = {}, g[3] = {};
        if (!bmi_up) bmi_up = bmi_start();
        bmi_read(a, g);
        Enc l = enc_read(bus0), r = enc_read(bus1);
        float pitch = atan2f(a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 57.2958f;
        say("acc %.2f %.2f %.2f  gyro %.1f %.1f %.1f  tilt %.1f  encL %.1f encR %.1f  vbat %.2f\n", a[0], a[1], a[2],
            g[0], g[1], g[2], pitch, l.deg, r.deg, vbat());
        delay(100);
    }
}

// Pin finder: every free header GPIO gets its pull-up; touching one to GND (through a resistor) reports its name.
// Skips PSRAM (IO35-37), USB (IO19/20), UART0 (IO43/44) and the LED (IO48). Restarts the board when done.
static void find_pins() {
    static const int P[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 45, 46, 47};
    const int n = sizeof P / sizeof P[0];
    bool low[n];
    bus0.end();
    bus1.end();
    stop_motors();
    ledcDetachPin(PIN_PWMA);
    ledcDetachPin(PIN_PWMB);
    for (int i = 0; i < n; i++) pinMode(P[i], INPUT_PULLUP);
    delay(50);
    say("FIND touch pins to GND through a 4.7k resistor; send any key to stop (the board restarts)\n");
    for (int i = 0; i < n; i++)
        if ((low[i] = !digitalRead(P[i]))) say("FIND IO%d is already low\n", P[i]);
    neopixelWrite(LED_PIN, 0, 0, LED_DIM);
    while (read_char() < 0) {
        for (int i = 0; i < n; i++) {
            bool now = !digitalRead(P[i]);
            if (now == low[i]) continue;
            delay(20);
            if (now != !digitalRead(P[i])) continue;
            low[i] = now;
            say(now ? "TOUCH IO%d\n" : "release IO%d\n", P[i]);
            neopixelWrite(LED_PIN, 0, now ? LED_DIM : 0, now ? 0 : LED_DIM);
        }
        delay(5);
    }
    say("FIND done, restarting\n");
    delay(100);
    ESP.restart();
}

// Free header GPIOs (no PSRAM IO35-37, native USB IO19/20, UART0 IO43/44, LED IO48).
static const int FREE[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 45, 46, 47};
static const int NFREE = sizeof FREE / sizeof FREE[0];

// probe/i2cfind leave the motor pins as inputs and the PWM detached; put everything back as setup() had it.
static void restore_pins() {
    for (int p : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    ledcAttachPin(PIN_PWMA, CH_A);
    ledcAttachPin(PIN_PWMB, CH_B);
    stop_motors();
    bus0.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, 400000);
    bus1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);
}

static void free_pins() {
    bus0.end();
    bus1.end();
    stop_motors();
    ledcDetachPin(PIN_PWMA);
    ledcDetachPin(PIN_PWMB);
}

// Which free pins are wired to something: pulled up (an I2C line, 3.3 V) or held low (GND).
static void probe() {
    free_pins();
    say("PROBE");
    int n = 0;
    for (int i = 0; i < NFREE; i++) {
        int p = FREE[i];
        pinMode(p, INPUT_PULLDOWN);
        delay(2);
        bool up = digitalRead(p);
        pinMode(p, INPUT_PULLUP);
        delay(2);
        bool down = !digitalRead(p);
        pinMode(p, INPUT);
        if (up) { say(" IO%d=pulled-up", p); n++; }
        if (down) { say(" IO%d=grounded", p); n++; }
    }
    say(n ? "\n" : " nothing wired to any free pin\n");
    restore_pins();
}

// Try every pin pair as SDA/SCL and report where the sensors answer.
static void i2c_find() {
    free_pins();
    say("I2CFIND trying %d pin pairs...\n", NFREE * (NFREE - 1));
    int hits = 0;
    for (int a = 0; a < NFREE; a++)
        for (int b = 0; b < NFREE; b++) {
            if (a == b) continue;
            bus0.begin(FREE[a], FREE[b], 100000);
            bus0.setTimeOut(5);
            for (uint8_t addr : {(uint8_t)0x68, (uint8_t)0x69, AS5600})
                if (present(bus0, addr)) {
                    say("FOUND 0x%02X (%s) SDA=IO%d SCL=IO%d\n", addr, addr == AS5600 ? "R175153" : "R26388", FREE[a], FREE[b]);
                    hits++;
                }
            bus0.end();
        }
    say("I2CFIND done, %d found\n", hits);
    restore_pins();
}

// Arm gearbox bench: the angle sensor on the first bus, 100 times a second for `secs` seconds, one line each:
//   L  ms  angle  total  agc  magnet      total = degrees turned since the start (it counts through 360);
//   magnet: 1 good, 2 too weak, 3 too strong, 0 none seen, -1 the sensor did not answer.
static void arm_log(int secs) {
    secs = constrain(secs, 1, 120);
    say("LOG %d s, 100 a second: ms angle total agc magnet (send any key to stop)\n", secs);
    uint32_t t0 = millis(), next = t0;
    float last = -1, total = 0;
    while (millis() - t0 < (uint32_t)secs * 1000 && read_char() < 0) {
        Enc e = enc_read(bus0);
        if (e.ok) {
            if (last >= 0) {
                float d = e.deg - last;
                if (d > 180) d -= 360;
                if (d < -180) d += 360;
                total += d;
            }
            last = e.deg;
        }
        say("L %lu %.2f %.2f %d %d\n", (unsigned long)(millis() - t0), e.ok ? e.deg : -1.0f, total, e.ok ? e.agc : -1,
            !e.ok ? -1 : !e.magnet ? 0 : e.weak ? 2 : e.strong ? 3 : 1);
        next += 10;
        int32_t wait = (int32_t)(next - millis());
        if (wait > 0) delay(wait);
    }
    say("LOG done, total %.1f deg\n", total);
}

static void run(String cmd) {
    cmd.trim();
    if (cmd == "check") check();
    else if (cmd == "find") find_pins();
    else if (cmd == "probe") probe();
    else if (cmd == "i2cfind") i2c_find();
    else if (cmd == "scan") scan();
    else if (cmd == "imu") imu();
    else if (cmd == "enc") enc();
    else if (cmd == "vbat") say("VBAT %.2f V\n", vbat());
    else if (cmd == "watch") watch();
    else if (cmd.startsWith("log")) arm_log(cmd.length() > 4 ? cmd.substring(4).toInt() : 10);
    else if (cmd == "stop") { stop_motors(); say("MOTOR stopped\n"); }
    else if ((cmd.startsWith("m ") || cmd.startsWith("k ")) && cmd.length() > 4 && (cmd[2] == 'L' || cmd[2] == 'R')) {
        // m: runs 2 s then stops by itself. k (keep): stays on until "stop", for meter checks without a motor.
        float duty = cmd.substring(4).toFloat();
        bool keep = cmd[0] == 'k';
        motor(cmd[2], duty);
        motor_until = keep ? 0 : millis() + 2000;
        say(keep ? "MOTOR %c %.2f kept on until stop\n" : "MOTOR %c %.2f for 2 s\n", cmd[2], constrain(duty, -1.0f, 1.0f));
    } else if (cmd.length()) say("commands: check scan imu enc vbat watch log 10 find probe i2cfind | m L 0.3 (2 s) | k R -0.3 (keep) | stop\n");
}

void setup() {
    Serial.setTxTimeoutMs(0);  // don't stall when the native USB port has no listener
    Serial.begin(115200);
    Serial0.begin(115200);
    for (int p : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    ledcSetup(CH_A, PWM_HZ, PWM_BITS);
    ledcSetup(CH_B, PWM_HZ, PWM_BITS);
    ledcAttachPin(PIN_PWMA, CH_A);
    ledcAttachPin(PIN_PWMB, CH_B);
    stop_motors();
    analogSetPinAttenuation(PIN_VBAT, ADC_11db);
    bus0.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, 400000);
    bus1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);
    delay(1500);
    say("HWTEST balancer wiring self-test\n");
    check();
}

void loop() {
    int c;
    while ((c = read_char()) >= 0) {
        if (c == '\n' || c == '\r') { run(line); line = ""; }
        else if (line.length() < 64) line += (char)c;
    }
    if (motor_until && millis() > motor_until) { stop_motors(); say("MOTOR auto-stop\n"); }
    delay(2);
}
