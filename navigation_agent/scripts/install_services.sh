#!/bin/bash
# Install the dognav-* systemd USER services (no sudo): unit files -> ~/.config/systemd/user,
# settings -> ~/.config/dognav/dognav.env (kept if it already exists).
#   scripts/install_services.sh            install / update the unit files
#   scripts/install_services.sh --enable   also start them at login / boot
# Starting at boot without anyone logged in additionally needs, once:  sudo loginctl enable-linger $USER
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p ~/.config/systemd/user ~/.config/dognav ~/.local/state/dognav
cp "$HERE"/systemd/dognav-llm.service "$HERE"/systemd/dognav-nav.service "$HERE"/systemd/dognav-agent.service \
   ~/.config/systemd/user/
[ -f ~/.config/dognav/dognav.env ] || cp "$HERE/systemd/dognav.env" ~/.config/dognav/dognav.env
systemctl --user daemon-reload
if [ "${1:-}" = "--enable" ]; then
  systemctl --user enable dognav-llm.service dognav-nav.service dognav-agent.service
fi
echo "installed. settings: ~/.config/dognav/dognav.env"
echo "start:  systemctl --user start dognav-llm dognav-nav dognav-agent"
echo "status: systemctl --user status 'dognav-*'    logs: ~/.local/state/dognav/{llm,nav,agent}.log"
echo "linger (start at boot without login): $(loginctl show-user "$USER" -p Linger)"
