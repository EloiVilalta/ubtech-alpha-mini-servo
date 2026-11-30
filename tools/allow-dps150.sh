#!/usr/bin/env bash
# Run with:  sudo bash ~/ubtech-servo-lab/tools/allow-dps150.sh
# Lets normal users open the FNIRSI DPS-150's USB serial port (2e3c:5740),
# and tells ModemManager not to probe it as if it were a modem.
set -euo pipefail

cat > /etc/udev/rules.d/99-dps150.rules <<'EOF'
ATTRS{idVendor}=="2e3c", ATTRS{idProduct}=="5740", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2e3c", ATTRS{idProduct}=="5740", MODE="0666"
EOF

udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
sleep 1
ls -l /dev/ttyACM*
