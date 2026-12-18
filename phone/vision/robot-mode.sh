#!/system/bin/sh
# robot: free RAM/CPU for the demo; phone: put everything back. Run as root via live.sh robot|stop.
# Never touches Termux, Termux:API, sshd or tailscaled. A reboot also restores everything.
STATE="$(cd "$(dirname "$0")" && pwd)/robot-mode.state"
PROTECTED="com.termux com.termux.api"
STOP="com.android.launcher3 com.android.settings com.android.inputmethod.latin com.topjohnwu.magisk
      com.google.android.gms org.lineageos.jelly org.lineageos.audiofx com.android.providers.media.module
      com.android.smspush android.ext.services org.lineageos.updater com.android.deskclock"
POLICIES="/sys/devices/system/cpu/cpufreq/policy0 /sys/devices/system/cpu/cpufreq/policy4"

mem() { grep MemAvailable /proc/meminfo | awk '{print int($2/1024) " MB available"}'; }

case "$1" in
  robot)
    [ -f $STATE ] && { echo "already in robot mode (run: phone)"; exit 1; }
    echo "before: $(mem)"
    {
      for p in $POLICIES; do echo "$p $(cat $p/scaling_governor) $(cat $p/scaling_min_freq)"; done
      dumpsys deviceidle | grep -q "mDeepEnabled=true" && echo "deviceidle enabled" || echo "deviceidle disabled"
    } > $STATE
    for pkg in $STOP; do
      case " $PROTECTED " in *" $pkg "*) echo "refusing to stop protected $pkg"; continue ;; esac
      am force-stop $pkg 2>/dev/null
    done
    am kill-all
    for pid in $(pidof com.android.systemui:screenshot); do kill $pid; done
    dumpsys deviceidle disable >/dev/null
    echo robot-mode > /sys/power/wake_lock
    for p in $POLICIES; do
      echo performance > $p/scaling_governor
      cat $p/scaling_max_freq > $p/scaling_min_freq
    done
    input keyevent KEYCODE_SLEEP
    sleep 3
    echo "after:  $(mem)"
    echo "robot mode ON (restore with: phone)"
    ;;
  phone)
    [ -f $STATE ] || { echo "not in robot mode"; exit 0; }
    while read p gov minf; do
      case "$p" in /sys/*) echo $gov > $p/scaling_governor; echo $minf > $p/scaling_min_freq ;; esac
    done < $STATE
    grep -q "deviceidle enabled" $STATE && dumpsys deviceidle enable >/dev/null
    echo robot-mode > /sys/power/wake_unlock
    rm $STATE
    input keyevent KEYCODE_WAKEUP
    am start -a android.intent.action.MAIN -c android.intent.category.HOME >/dev/null
    echo "phone mode restored: $(mem)"
    ;;
  status)
    [ -f $STATE ] && echo "robot mode" || echo "phone mode"
    for p in $POLICIES; do echo "$p $(cat $p/scaling_governor) min=$(cat $p/scaling_min_freq) cur=$(cat $p/scaling_cur_freq)"; done
    echo "$(mem)"
    ;;
  *) echo "usage: robot-mode.sh robot|phone|status" ;;
esac
