#!/bin/sh
# Driving follow run: sends track power to the rover, cap 1.0, ends by itself after 40 s. Page on 127.0.0.1:8080 and the Tailscale IP.
cd ~/vision
if pgrep -f "python3 -W ignore [l]ive.py" > /dev/null; then echo "follow program already running: stop it first"; exit 0; fi
nohup python3 -W ignore live.py --video all --follow bottle --drive --max-duty 1.0 --secs 40 > live.log 2>&1 &
sleep 12
grep -E "live page|driving" live.log
