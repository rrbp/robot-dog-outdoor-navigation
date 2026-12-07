#!/usr/bin/env bash
# 系统依赖使用 Jazzy 的 ARM64 二进制包；不升级驱动或系统发行版。
set -e
apt-get install --no-download -y --no-install-recommends \
  build-essential cmake pkg-config libeigen3-dev libpcl-dev libopencv-dev \
  libboost-all-dev libpcap-dev libyaml-cpp-dev libfmt-dev libomp-dev libssl-dev \
  python3-venv python3-pip python3-colcon-common-extensions \
  python3-numpy python3-scipy python3-opencv python3-yaml python3-pil \
  ros-jazzy-ros-base ros-jazzy-rtabmap-ros ros-jazzy-rviz2 \
  ros-jazzy-grid-map ros-jazzy-interactive-markers \
  ros-jazzy-cv-bridge ros-jazzy-image-geometry ros-jazzy-message-filters \
  ros-jazzy-image-transport-plugins ros-jazzy-tf-transformations \
  ros-jazzy-sophus ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-rosbag2-py \
  ros-jazzy-rosbag2-storage-default-plugins
