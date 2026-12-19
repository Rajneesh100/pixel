#!/data/data/com.termux/files/usr/bin/sh
# Takes the face down: parks the arm, stops body.py, gives the screen back its own timeout, and leaves the browser if it is in front.
B=${PIXEL_BROWSER:-org.lineageos.jelly}
# First the arm: a clear way to its resting pose, then the board saves where every joint is, so after the next
# switch-on it knows them. Nothing moves if it already rests; refused (and left held) if its places are unknown.
[ -f ~/body/arm.py ] && timeout 150 python ~/body/arm.py park
pkill -f "python [b]ody.py" && echo "face stopped"
if [ -f ~/body/screen_timeout.saved ]; then
  t=$(cat ~/body/screen_timeout.saved)
  case "$t" in ''|*[!0-9]*) t=60000 ;; esac
  su -c "settings put system screen_off_timeout $t" && rm ~/body/screen_timeout.saved
fi
su -c "dumpsys window | grep mFocusedApp | grep -q $B && input keyevent KEYCODE_HOME" || true
