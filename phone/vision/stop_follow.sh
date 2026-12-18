#!/bin/sh
# Stops the rover follow page (vision/live.py), its camera, and makes sure the tracks are stopped.
pkill -f "python3 -W ignore [l]ive.py"
sleep 1
su -c "pkill -f [c]om.genymobile.scrcpy.Server"
python ~/rover.py stop > /dev/null 2>&1
echo "follow page stopped, tracks stopped"
