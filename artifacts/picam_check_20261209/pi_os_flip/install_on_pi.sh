#!/bin/bash
# Run ON THE PI from the copied folder:  bash install_on_pi.sh      (asks for sudo password)
# Undo:  sudo rm /etc/udev/rules.d/99-p3-picam-flip.rules /usr/local/sbin/p3_picam_flip.py && sudo udevadm control --reload
set -e
cd "$(dirname "$0")"
sudo install -m 755 p3_picam_flip.py /usr/local/sbin/p3_picam_flip.py
sudo install -m 644 99-p3-picam-flip.rules /etc/udev/rules.d/99-p3-picam-flip.rules
sudo udevadm control --reload
sudo udevadm trigger --action=add --subsystem-match=video4linux --sysname-match='v4l-subdev*'
sleep 1
python3 /usr/local/sbin/p3_picam_flip.py /dev/v4l-subdev0
echo "OK: installed. Reboot later to confirm it applies at boot."
