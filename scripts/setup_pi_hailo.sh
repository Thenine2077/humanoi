#!/usr/bin/env bash
# Hailo-10H AI HAT on the Pi host (Raspberry Pi OS trixie): driver packages, card check, YOLO service — docs/PI_REBUILD.md step 8
# Run on the Pi, in a terminal (asks for your password once):  bash ~/Humanoi/scripts/setup_pi_hailo.sh
# Safe to run again. Typical use:
#   1st run: installs hailo-h10-all + hailo-models, then tells you to reboot (the driver loads at boot)
#   2nd run: the card is there (/dev/hailo0) -> installs and starts hailo-yolo-server, shows its status
# Doesn't edit /boot/firmware/config.txt (the old Pi forced PCIe Gen 3 with dtparam=pciex1_gen=3 — optional, see the doc)
set -euo pipefail

. /etc/os-release
if [ "$VERSION_CODENAME" != trixie ]; then
  echo "✗ expected Raspberry Pi OS trixie, this is $VERSION_CODENAME (bookworm has no Hailo-10H packages)"
  exit 1
fi
sudo -v

echo "=== packages"
just_installed=0
if dpkg -s hailo-h10-all >/dev/null 2>&1 && dpkg -s hailo-models >/dev/null 2>&1; then
  echo "✓ hailo-h10-all $(dpkg-query -W -f='${Version}' hailo-h10-all) and hailo-models are installed"
else
  sudo apt-get update
  sudo apt-get install -y hailo-h10-all hailo-models
  just_installed=1
fi

echo "=== card"
# The AI HAT sits on the Pi 5's PCIe connector — it has to show up there before any driver can use it
on_pcie=0
if lspci | grep -qi hailo; then
  on_pcie=1
  echo "✓ on PCIe: $(lspci | grep -i hailo)"
else
  echo "✗ no Hailo device on PCIe (lspci)"
fi
if [ -e /proc/device-tree/hat/product ]; then
  echo "✓ HAT EEPROM: $(tr -d '\0' < /proc/device-tree/hat/product)"
else
  echo "- no HAT EEPROM detected"
fi

if [ -e /dev/hailo0 ]; then
  echo "✓ /dev/hailo0"
  hailortcli fw-control identify 2>&1 | sed 's/^/    /' || true

  echo "=== model"
  hef=/usr/share/hailo-models/yolov11m_h10.hef   # DEFAULT_HEF in hailo_yolo_server.py
  if [ -f "$hef" ]; then echo "✓ $hef"; else echo "✗ $hef missing — H10 models here: $(ls /usr/share/hailo-models/ | grep -c h10)"; fi

  echo "=== hailo-yolo-server service"
  sudo cp ~/Humanoi/scripts/hailo-yolo-server.service /etc/systemd/system/
  sudo systemctl daemon-reload
  sudo systemctl reset-failed hailo-yolo-server 2>/dev/null || true
  sudo systemctl enable --now hailo-yolo-server
  sleep 8
  if systemctl is-active --quiet hailo-yolo-server; then
    echo "✓ running (starts at boot) — log: journalctl -u hailo-yolo-server -f"
  else
    echo "✗ not running:"
    journalctl -u hailo-yolo-server -n 15 --no-pager | sed 's/^/    /'
  fi
elif [ $just_installed = 1 ]; then
  echo
  echo "Packages installed. Reboot so the driver loads, then run this script again:"
  echo "  sudo reboot"
elif [ $on_pcie = 1 ]; then
  echo "✗ the card is on PCIe but /dev/hailo0 is missing — driver messages:"
  sudo dmesg | grep -i hailo | tail -10 | sed 's/^/    /'
  echo "Reboot once and run this again; if it stays like this, report the lines above."
else
  cat <<'EOF'

The Pi doesn't see the card at all, so this is hardware, not the driver:
  1. sudo shutdown -h now, wait for the green LED to stop, unplug the Pi's power
  2. Check the AI HAT: pressed fully onto the GPIO header, and the flat PCIe ribbon cable seated straight
     in both connectors with both latches closed
  3. Power on and run this script again
If the card still doesn't show, don't keep re-seating with power on — report it (the connector can be
enabled by hand in config.txt as a test, but ask first).
EOF
fi

echo "done"
