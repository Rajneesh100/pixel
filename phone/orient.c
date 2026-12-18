/* orient.c: the phone's orientation (Game Rotation Vector) as one JSON line per reading, on stdout.

   Reads the sensor directly through Android's native sensor library, so it needs no helper app. The helper app
   (Termux:API, behind termux-sensor) was killed again and again by Android's low-memory killer while the camera,
   microphone and face ran (2026-12-18); this is a plain program and is not. Same output format as termux-sensor:
       {"Game Rotation Vector": {"values": [x, y, z, w]}}
   Build on the phone:  clang --target=aarch64-linux-android26 -O2 -o ~/body/orient ~/body/orient.c -landroid
   Run:                 ~/body/orient [period_ms]        (default 20 ms; ends when the reader goes away) */
#include <android/looper.h>
#include <android/sensor.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
    int period_us = (argc > 1 ? atoi(argv[1]) : 20) * 1000;
    signal(SIGPIPE, SIG_DFL);                       /* stop as soon as nobody reads */
    ASensorManager *sm = ASensorManager_getInstanceForPackage("com.termux");
    const ASensor *s = ASensorManager_getDefaultSensor(sm, ASENSOR_TYPE_GAME_ROTATION_VECTOR);
    if (!s) { fprintf(stderr, "no orientation sensor\n"); return 1; }
    ALooper *looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    ASensorEventQueue *q = ASensorManager_createEventQueue(sm, looper, 1, NULL, NULL);
    if (!q || ASensorEventQueue_registerSensor(q, s, period_us, 0) < 0) { fprintf(stderr, "could not start the sensor\n"); return 1; }
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (;;) {
        ALooper_pollOnce(1000, NULL, NULL, NULL);
        ASensorEvent ev;
        while (ASensorEventQueue_getEvents(q, &ev, 1) > 0) {
            if (ev.type == ASENSOR_TYPE_GAME_ROTATION_VECTOR)
                printf("{\"Game Rotation Vector\": {\"values\": [%.6f, %.6f, %.6f, %.6f]}}\n",
                       ev.data[0], ev.data[1], ev.data[2], ev.data[3]);
        }
    }
}
