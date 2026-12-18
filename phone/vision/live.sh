#!/data/data/com.termux/files/usr/bin/sh
# live.sh start | robot | stop | status   [--no-screen] [--video all|local|none] [--follow NAME [--width M] [--drive [--max-duty D]] [--secs N]]   (see README.md)
D=$(cd "$(dirname "$0")" && pwd)
cd $D
CMD=$1; shift
SCREEN=1; ARGS=""
while [ $# -gt 0 ]; do
  case "$1" in
    --no-screen) SCREEN=0 ;;
    --video|--follow|--width|--stop|--max-duty|--secs) ARGS="$ARGS $1 $2"; shift ;;
    --drive) ARGS="$ARGS $1" ;;
  esac
  shift
done

run_demo() {
  if pgrep -f "python3 -W ignore [l]ive.py" >/dev/null; then echo "demo already running"; return; fi
  nohup python3 -W ignore live.py $ARGS > live.log 2>&1 &
  sleep 6
  grep "live page" live.log
}

stop_demo() {
  pkill -f "python3 -W ignore [l]ive.py"
  su -c "pkill -f '[c]om.genymobile.scrcpy.Server'"
  pkill -f "[f]fmpeg -loglevel error -threads 1"
  pkill -f "[t]ermux-sensor"
  termux-sensor -c >/dev/null 2>&1
  echo "demo stopped"
}

case "$CMD" in
  start)
    su -c "sh $D/robot-mode.sh phone" | grep -v "not in robot mode"
    run_demo
    if [ $SCREEN = 1 ]; then
      su -c "input keyevent KEYCODE_WAKEUP; am start -a android.intent.action.VIEW -d http://127.0.0.1:8080 org.lineageos.jelly" >/dev/null 2>&1
      echo "page open on the phone screen"
    fi
    ;;
  robot)
    su -c "sh $D/robot-mode.sh robot"
    run_demo
    echo "watch on the laptop: http://$(ip -4 addr | grep -o "inet 100\.[0-9.]*" | head -1 | cut -d" " -f2):8080"
    ;;
  stop)
    stop_demo
    su -c "sh $D/robot-mode.sh phone"
    ;;
  status)
    pgrep -f "python3 -W ignore [l]ive.py" >/dev/null && echo "demo running" || echo "demo stopped"
    su -c "sh $D/robot-mode.sh status"
    ;;
  *) echo "usage: live.sh start|robot|stop|status" ;;
esac
