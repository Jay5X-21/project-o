#!/usr/bin/env bash
# Sets up the child's Raspberry Pi Zero 2 W (Raspberry Pi OS Lite, Bookworm) from this folder:
#   - camera, JPEG and serial packages
#   - the full UART on GPIO14/15 for PX4: Bluetooth off, no login console on it
#   - Wi-Fi power save off
#   - /etc/opossum-child.env (an existing one is kept) and the two services, started at boot
#
#   sudo ./install.sh        then set GCS_IP in /etc/opossum-child.env and reboot
#
# The services run the scripts from this folder: after a git pull, restart them
#   sudo systemctl restart opossum-camera opossum-mavlink
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo "run it with sudo" >&2; exit 1; }
DIR="$(cd "$(dirname "$0")" && pwd)"

echo "== packages"
apt-get update
apt-get install -y --no-install-recommends python3-picamera2 python3-simplejpeg python3-numpy python3-serial iw

echo "== UART on GPIO14/15"
BOOT=/boot/firmware
[[ -f $BOOT/config.txt ]] || BOOT=/boot
[[ -f $BOOT/config.txt.opossum-backup ]] || cp $BOOT/config.txt $BOOT/config.txt.opossum-backup
[[ -f $BOOT/cmdline.txt.opossum-backup ]] || cp $BOOT/cmdline.txt $BOOT/cmdline.txt.opossum-backup
if ! grep -q '^dtoverlay=disable-bt' $BOOT/config.txt; then
    # disable-bt gives GPIO14/15 the PL011 UART, whose baud rate does not drift with the CPU clock.
    printf '\n[all]\n# opossum: PX4 on the full UART (GPIO14/15)\nenable_uart=1\ndtoverlay=disable-bt\n' >> $BOOT/config.txt
fi
sed -i -E 's/console=(serial0|ttyAMA0|ttyS0),[0-9]+ ?//g' $BOOT/cmdline.txt     # no login console on it
systemctl disable --now hciuart.service 2>/dev/null || true

echo "== Wi-Fi power save off"
if [[ -d /etc/NetworkManager/conf.d ]]; then
    printf '[connection]\nwifi.powersave = 2\n' > /etc/NetworkManager/conf.d/opossum-wifi-powersave.conf
fi
iw dev wlan0 set power_save off 2>/dev/null || true

echo "== services"
[[ -f /etc/opossum-child.env ]] || install -m 644 "$DIR/opossum-child.env" /etc/opossum-child.env
for svc in opossum-camera opossum-mavlink; do
    sed "s|@DIR@|$DIR|g" "$DIR/systemd/$svc.service" > /etc/systemd/system/$svc.service
done
systemctl daemon-reload
systemctl enable opossum-camera.service opossum-mavlink.service

echo
echo "Done. Set GCS_IP (and BAUD) in /etc/opossum-child.env, then: sudo reboot"
echo "Logs: journalctl -fu opossum-camera   journalctl -fu opossum-mavlink"
