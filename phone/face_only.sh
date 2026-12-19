#!/data/data/com.termux/files/usr/bin/sh
# The robot's face on the phone's own screen: starts body.py (face page, port 8090) if it is not running and opens the
# page fullscreen in the browser, with the screen kept on. The robot program on the laptop runs this at start.
#   PIXEL_BROWSER  the browser's package (default: LineageOS's Jelly). Chrome: com.android.chrome
#   PIXEL_TAP      where to tap so the browser allows fullscreen: a spot on the screen's far left edge, outside the eyes
#                  (default "20 500", for a 720 x 1280 screen)
B=${PIXEL_BROWSER:-org.lineageos.jelly}
TAP=${PIXEL_TAP:-20 500}
cd ~/body
curl -s -o /dev/null 127.0.0.1:8090/state || { setsid nohup python body.py > body.log 2>&1 < /dev/null & }
# The browser ignores the page's own wake-lock request, so the screen timeout goes to never while the face runs. The
# previous timeout is saved once (a second start must not save "never").
[ -f ~/body/screen_timeout.saved ] || su -c "settings get system screen_off_timeout" > ~/body/screen_timeout.saved
# One root shell for the screen (each su call pops up a Magisk notice): screen on, lock screen and notification shade
# away, the face opened twice (the first open after the browser was in the background only brings it to the front),
# then a tap on the far left edge until the browser has gone fullscreen. Never tap the eyes: a tap changes their look.
T=$(date +%s)     # a fresh address each start: a browser tab left from before would keep the old page code
su > /dev/null 2>&1 <<SH
settings put system screen_off_timeout 2147483647
face() { am start -a android.intent.action.VIEW -d "http://127.0.0.1:8090/?t=$T" -p $B; }
front() { dumpsys window | grep mFocusedApp | grep -q $B; }
full() { dumpsys window windows | grep -A12 "$B" | grep -q "non-default-visibility types:.*statusBars"; }
input keyevent KEYCODE_WAKEUP; sleep 1; wm dismiss-keyguard; cmd statusbar collapse
face; sleep 2; face
for i in 1 2 3 4 5 6 7 8; do sleep 2; full && break; front && input tap $TAP; done
SH
