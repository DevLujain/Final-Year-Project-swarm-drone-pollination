#!/usr/bin/env bash
# install_nvidia_toolkit.sh - lets Docker containers use the NVIDIA GPU (free, from NVIDIA).
# Needed so Gazebo can render the cameras and ToF sensors inside the container.
# Run once:  bash install_nvidia_toolkit.sh     (asks for your password)
# It restarts Docker, so do not run it while a simulation is running.
set -e
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor --yes -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list > /dev/null
sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
echo; echo "test: the line below should show your RTX 4060 Ti"
docker run --rm --gpus all ubuntu:24.04 nvidia-smi --query-gpu=name,driver_version --format=csv
