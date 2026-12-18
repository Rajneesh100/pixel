#!/system/bin/sh
# Tailscale without the app (run as root from adb). Installs the official arm64 binaries in /data/adb/tailscale
# and on/off switches: `ts-on` / `ts-off` in Termux, and "Tailscale ON/OFF" buttons for the Termux:Widget home-screen widget.
# Tailscale is NOT started at boot: it runs only between ts-on and ts-off, so it uses no RAM or CPU otherwise.
# Expects tailscale and tailscaled (from tailscale_<ver>_arm64.tgz) in /data/local/tmp; without them only the scripts are updated.
set -e
D=/data/adb/tailscale
T=/data/data/com.termux/files
TUID=$(stat -c %u $T)

mkdir -p $D/state
if [ -f /data/local/tmp/tailscaled ]; then
  cp /data/local/tmp/tailscale /data/local/tmp/tailscaled $D/
  chmod 755 $D/tailscale $D/tailscaled
  rm /data/local/tmp/tailscale /data/local/tmp/tailscaled
fi

cat > $D/ts-on.sh <<'EOF'
#!/system/bin/sh
# Starts tailscaled (real tailscale0 interface, so every app on the phone can use it) and joins the tailnet as "pixel".
D=/data/adb/tailscale
TS="$D/tailscale --socket=$D/tailscaled.sock"
# tailscaled sends its own traffic via the "main"/"default" routing tables, but Android keeps internet routes in
# per-network tables (wlan0, rmnet_data0), so copy the current one into "default". Android wipes that copy whenever
# Wi-Fi drops and reconnects or the network changes, so route-keep.sh puts it back every 20 s while tailscaled runs.
r=$(ip route get 1.1.1.1 | grep -o 'via [^ ]* dev [^ ]*')
[ -n "$r" ] && ip route replace default $r table default
r6=$(ip -6 route get 2001:4860:4860::8888 2>/dev/null | grep -o 'via [^ ]* dev [^ ]*')
[ -n "$r6" ] && ip -6 route replace default $r6 table default
if ! pgrep -x tailscaled >/dev/null; then
  setsid nohup $D/tailscaled --statedir=$D/state --socket=$D/tailscaled.sock --tun=tailscale0 >$D/tailscaled.log 2>&1 &
  i=0; until [ -S $D/tailscaled.sock ] || [ $i -ge 20 ]; do sleep 1; i=$((i+1)); done
fi
if ! pgrep -f "$D/route-keep.sh" >/dev/null; then
  setsid nohup sh $D/route-keep.sh >/dev/null 2>&1 &
fi
# The first run prints a login link: open it on any device and sign in.
$TS up --hostname=pixel --accept-dns=false --timeout=5m
echo "Tailscale ON: $($TS ip -4)"
EOF

cat > $D/ts-off.sh <<'EOF'
#!/system/bin/sh
# Stops tailscaled completely (frees its RAM). The login is kept, so ts-on reconnects without signing in.
D=/data/adb/tailscale
pkill -f "$D/route-keep.sh" || true
pkill -x tailscaled || true
sleep 2
$D/tailscaled --cleanup >/dev/null 2>&1
ip route flush table default
ip -6 route flush table default 2>/dev/null
rm -f $D/tailscaled.sock
echo "Tailscale OFF"
EOF
cat > $D/route-keep.sh <<'EOF'
#!/system/bin/sh
# Started by ts-on; ends by itself once tailscaled is gone. Keeps the route ts-on copied into the "default" table
# in step with the phone's current internet route (Android wipes it on every Wi-Fi reconnect or network change).
while pgrep -x tailscaled >/dev/null; do
  r=$(ip route get 1.1.1.1 2>/dev/null | grep -o 'via [^ ]* dev [^ ]*')
  [ -n "$r" ] && ! ip route show table default | grep -q "^default $r" && ip route replace default $r table default
  r6=$(ip -6 route get 2001:4860:4860::8888 2>/dev/null | grep -o 'via [^ ]* dev [^ ]*')
  [ -n "$r6" ] && ! ip -6 route show table default 2>/dev/null | grep -q "^default $r6" &&
    ip -6 route replace default $r6 table default
  sleep 20
done
EOF
chmod 755 $D/ts-on.sh $D/ts-off.sh $D/route-keep.sh

# Termux commands, and widget buttons that open a Termux window showing the result (and the login link on first use).
mkdir -p $T/home/.shortcuts
for n in on off; do
  printf '#!%s/usr/bin/sh\nsu -c %s/ts-%s.sh\n' $T $D $n > $T/usr/bin/ts-$n
done
cp $T/usr/bin/ts-on "$T/home/.shortcuts/Tailscale ON"
cp $T/usr/bin/ts-off "$T/home/.shortcuts/Tailscale OFF"
chmod 755 $T/usr/bin/ts-on $T/usr/bin/ts-off $T/home/.shortcuts/*
chown $TUID:$TUID $T/usr/bin/ts-on $T/usr/bin/ts-off
chown -R $TUID:$TUID $T/home/.shortcuts
restorecon $T/usr/bin/ts-on $T/usr/bin/ts-off
restorecon -R $T/home/.shortcuts
echo TAILSCALE_SETUP_DONE
