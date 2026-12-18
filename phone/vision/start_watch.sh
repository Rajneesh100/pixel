#!/bin/sh
# Watch-only follow page (no --drive: nothing is sent to the tracks). Page on 127.0.0.1:8080 and the Tailscale IP.
cd ~/vision
if pgrep -f "python3 -W ignore [l]ive.py" > /dev/null; then echo "follow page already running"; exit 0; fi
nohup python3 -W ignore live.py --video all --follow bottle > live.log 2>&1 &
sleep 12
grep -E "live page|driving" live.log
