#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
sudo apt-get install -y python3-venv linuxptp tcpdump tmux
python3 -m venv .venv
.venv/bin/pip install -r requirements.lock.txt
printf '%s\n' 'SUBSYSTEM=="usb", ATTR{idVendor}=="2bc5", ATTR{idProduct}=="0807", MODE="0660", GROUP="video"' | sudo tee /etc/udev/rules.d/99-build-bench-orbbec.rules >/dev/null
sudo usermod -aG video "$(id -un)"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=2bc5 --attr-match=idProduct=0807
echo 'Setup complete. If video group was newly added, log out and back in.'
