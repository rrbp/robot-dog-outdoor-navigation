#!/bin/bash
# One-time setup on the compute box (needs sudo):
#   sudo bash ~/outdoor_navigation/navigation_agent/scripts/install_docker.sh
# Installs Docker (Ubuntu docker.io) and the NVIDIA container runtime from the JetPack apt repo,
# registers the "nvidia" runtime with Docker, and lets user zhaolab run docker without sudo.
set -e
apt-get update
apt-get install -y docker.io nvidia-container-toolkit
nvidia-ctk runtime configure --runtime=docker
systemctl enable --now docker
systemctl restart docker
usermod -aG docker zhaolab
echo "---- docker runtimes:"
docker info 2>/dev/null | grep -iE "runtimes|default runtime"
echo "Done. Open a new SSH session so the docker group applies."
