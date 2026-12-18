#!/system/bin/sh
# Run as root (su -c "sh ~/hotspot.sh"). Starts the phone's own 2.4 GHz hotspot for the ESP32 while the phone stays
# on your home Wi-Fi (many home routers stop 2.4 GHz devices from reaching each other, so the board joins the phone).
#   ~/.hotspot_name   the hotspot's name (default pixel-link); must match WIFI_NAME in firmware/rover/wifi_secret.h
#   ~/.hotspot_pass   its password; must match WIFI_PASSWORD there. Never printed.
#   ~/.home_router    your router's address, e.g. 192.168.1.1: if the phone has lost the home Wi-Fi 25 s after the
#                     hotspot starts, the hotspot is stopped again, so the phone stays reachable over Tailscale.
H=/data/data/com.termux/files/home
LOG=$H/hotspot.log
N=$(cat $H/.hotspot_name 2>/dev/null || echo pixel-link)
P=$(cat $H/.hotspot_pass)
echo "$(date) starting hotspot $N" > $LOG
cmd wifi start-softap "$N" wpa2 "$P" -b 2 >> $LOG 2>&1
sleep 25
R=$(cat $H/.home_router 2>/dev/null)
if [ -z "$R" ] || ping -c 2 -W 3 "$R" > /dev/null 2>&1; then
  echo "$(date) hotspot on" >> $LOG
else
  cmd wifi stop-softap >> $LOG 2>&1
  echo "$(date) home Wi-Fi lost: hotspot stopped" >> $LOG
fi
