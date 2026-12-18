#!/system/bin/sh
# Remote access setup (run as root from adb). Installs OpenSSH in Termux with key-only login on port 8022,
# turns on adb over Wi-Fi (port 5555), and installs a Magisk boot script so both come back after a reboot.
# Expects the PC's public key at /data/local/tmp/authorized_keys.
set -e
T=/data/data/com.termux/files
TUID=$(stat -c %u $T)
ENV="export PREFIX=$T/usr HOME=$T/home TMPDIR=$T/usr/tmp LD_LIBRARY_PATH=$T/usr/lib PATH=$T/usr/bin:\$PATH DEBIAN_FRONTEND=noninteractive"
# Run as the Termux app user with its groups; without inet (3003) Android blocks DNS for the session.
SUT="su -g $TUID -G 3003 -G 9997 -G $((TUID+10000)) -G $((TUID+40000)) $TUID"

$SUT -c "$ENV; apt-get update && apt-get install -y -o Dpkg::Options::=--force-confnew openssh"

mkdir -p $T/home/.ssh
cp /data/local/tmp/authorized_keys $T/home/.ssh/authorized_keys
chown -R $TUID:$TUID $T/home/.ssh
chmod 700 $T/home/.ssh
chmod 600 $T/home/.ssh/authorized_keys
restorecon -R $T/home/.ssh

CFG=$T/usr/etc/ssh/sshd_config
sed -i '/^PasswordAuthentication/d; /^KbdInteractiveAuthentication/d' $CFG
printf 'PasswordAuthentication no\nKbdInteractiveAuthentication no\n' >> $CFG

cat > /data/adb/service.d/remote-access.sh <<EOF
#!/system/bin/sh
# Starts Termux sshd (port 8022) and adb over Wi-Fi (port 5555) at boot. Installed by ssh-setup.sh.
until [ "\$(getprop sys.boot_completed)" = 1 ]; do sleep 5; done
echo remote-access > /sys/power/wake_lock
setprop service.adb.tcp.port 5555
stop adbd; start adbd
# Termux lives in encrypted app storage, readable only once the phone is unlocked after boot.
until [ -x $T/usr/bin/sshd ]; do sleep 5; done
$SUT -c "$ENV; pgrep -x sshd >/dev/null || sshd"
EOF
chmod 755 /data/adb/service.d/remote-access.sh

# Start everything now without rebooting (adbd restart drops USB adb for a moment).
$SUT -c "$ENV; pkill -x sshd; sshd"
echo remote-access > /sys/power/wake_lock
setprop service.adb.tcp.port 5555
echo "IP: $(ip -4 addr show wlan0 | grep -o 'inet [0-9.]*' | cut -d' ' -f2)"
echo SSH_SETUP_DONE
stop adbd; start adbd
