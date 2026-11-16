#!/usr/bin/env bash
# Host setup for the robot computer — the steps that need sudo
#   Raspberry Pi 5, Raspberry Pi OS trixie (docs/PI_REBUILD.md)
#   or a notebook/PC with Ubuntu 24.04 standing in for the Pi (docs/NOTEBOOK_HOST.md)
# Run on that machine, in a terminal (asks for your password once):  bash ~/Humanoi/scripts/setup_pi_host.sh
# Safe to run again: installs what's missing and skips what's done
#   1st run: packages (docker, docker compose v2, tmux, git), docker + dialout groups, the arm alias
#            Ubuntu only: removes brltty and stops ModemManager (both grab USB serial boards)
#   run again after the image is built (docker compose build): camera udev rules taken from the image
# Doesn't touch /boot/firmware/config.txt or the Hailo card (that's a separate, later step, Pi only)
set -euo pipefail

. /etc/os-release
case "$VERSION_CODENAME" in
  trixie) host=pi; compose_pkg=docker-compose ;;        # Debian 13: "docker-compose" is Compose v2
  noble)  host=ubuntu; compose_pkg=docker-compose-v2 ;; # Ubuntu 24.04: "docker-compose" is the old v1
  *)
    echo "✗ expected Raspberry Pi OS trixie or Ubuntu 24.04 (noble), this is $PRETTY_NAME"
    echo "  (bookworm has no Hailo-10H packages / Compose v2; other Ubuntu versions are untested)"
    exit 1 ;;
esac
sudo -v

echo "=== packages"
sudo apt-get update
sudo apt-get install -y docker.io "$compose_pkg" tmux git

if [ "$host" = ubuntu ]; then
  echo "=== USB serial boards (Ubuntu)"
  # brltty claims every CH340 (Nano, hand boards) as a braille display -> /dev/ttyUSB* vanishes right after plug-in
  if dpkg -s brltty >/dev/null 2>&1; then
    sudo apt-get remove -y brltty
    echo "✓ brltty removed"
  else
    echo "✓ brltty not installed"
  fi
  # ModemManager probes new /dev/ttyACM* (the Teensys) with modem commands for several seconds after plug-in
  if systemctl list-unit-files ModemManager.service >/dev/null 2>&1 && \
     [ "$(systemctl is-enabled ModemManager 2>/dev/null)" != masked ]; then
    sudo systemctl disable --now ModemManager 2>/dev/null || true
    sudo systemctl mask ModemManager
    echo "✓ ModemManager stopped and masked"
  else
    echo "✓ ModemManager not active"
  fi
fi

echo "=== groups"
for g in docker dialout; do
  if id -nG "$USER" | grep -qw "$g"; then
    echo "✓ $USER is in the $g group"
  else
    sudo usermod -aG "$g" "$USER"
    echo "✓ added $USER to the $g group — takes effect at the next login (log out / new SSH session / reboot)"
  fi
done

echo "=== arm alias"
if grep -q "alias arm=" ~/.bashrc; then
  echo "✓ already in ~/.bashrc"
else
  echo "alias arm='bash ~/Humanoi/scripts/arm.sh'" >> ~/.bashrc
  echo "✓ added to ~/.bashrc (new terminals)"
fi

echo "=== camera udev rules (Orbbec Astra Pro)"
if sudo docker image inspect humanoi-ros:jazzy >/dev/null 2>&1; then
  f=$(sudo docker run --rm --entrypoint find humanoi-ros:jazzy /opt/astra_ws/src -name 56-orbbec-usb.rules | head -1)
  if [ -n "$f" ]; then
    sudo docker run --rm --entrypoint cat humanoi-ros:jazzy "$f" | sudo tee /etc/udev/rules.d/56-orbbec-usb.rules >/dev/null
    sudo udevadm control --reload-rules && sudo udevadm trigger
    echo "✓ /etc/udev/rules.d/56-orbbec-usb.rules"
  else
    echo "- no 56-orbbec-usb.rules in the image — skipped (the container is privileged, the camera still opens)"
  fi
else
  echo "- image humanoi-ros:jazzy not built yet — run this script again after: cd ~/Humanoi && docker compose build"
fi

echo "done"
