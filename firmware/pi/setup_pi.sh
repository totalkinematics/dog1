#!/usr/bin/env bash
# Set up the dog1 software on the Raspberry Pi 4 (Raspberry Pi OS Bookworm Lite,
# 64-bit). Run from the firmware/pi folder as a user with sudo. Reboot afterwards
# so the UART3 overlay loads. See docs/wiring.md and decisions D2, D25.
set -euo pipefail
if [ "$(id -u)" -eq 0 ]; then
  echo "Run setup_pi.sh as the login user, not with sudo: it calls sudo itself and installs User=\${USER} (D41)." >&2
  exit 1
fi
: "${USER:?run setup_pi.sh as the login user}"
cd "$(dirname "$0")"

CFG=/boot/firmware/config.txt
# UART3 on GPIO4 (TX, pin 7) / GPIO5 (RX, pin 29); Bluetooth keeps the primary UART.
grep -q '^dtoverlay=uart3' "$CFG" || echo 'dtoverlay=uart3' | sudo tee -a "$CFG" >/dev/null
# No serial login console on the UARTs.
sudo raspi-config nonint do_serial_cons 1

sudo apt-get update
sudo apt-get install -y python3-picamera2 python3-venv

# Bookworm ships websockets 10; the bridge needs 13 or newer. picamera2 comes
# from the system packages, so the venv sees them.
sudo install -d /opt/dog1
sudo python3 -m venv --system-site-packages /opt/dog1/venv
sudo /opt/dog1/venv/bin/pip install --upgrade 'websockets>=13,<18'
sudo rm -rf /opt/dog1/dog1_pi
sudo cp -r dog1_pi /opt/dog1/

# The app must send this token (decisions D41); without it anyone on the network can drive the robot.
if ! sudo test -s /opt/dog1/token; then
  (umask 077 && sudo install -m 600 -o "${USER}" /dev/null /opt/dog1/token && \
    head -c 16 /dev/urandom | od -An -tx1 | tr -d ' \n' | sudo tee /opt/dog1/token >/dev/null)
fi
sudo chown "${USER}" /opt/dog1/token
sudo chmod 600 /opt/dog1/token

sed "s/@USER@/${USER}/" dog1-pi.service | sudo tee /etc/systemd/system/dog1-pi.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable dog1-pi
echo "Installed. Reboot, then check: systemctl status dog1-pi"
echo "Token stored in /opt/dog1/token (mode 600). Read it locally when opening the app:"
echo "  ?robot=ws://$(hostname).local:8765&token=<contents of /opt/dog1/token>"
