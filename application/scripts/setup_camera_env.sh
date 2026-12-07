#!/usr/bin/env bash
# One-time offline setup; this script does not open the camera or start ROS nodes.
set -eo pipefail
cd /home/zhaolab/outdoor_navigation
/usr/bin/python3 -m venv .venv_camera
.venv_camera/bin/python -m pip install --no-index \
  --find-links assets/runtime_camera -r application/config/camera_requirements.txt
.venv_camera/bin/python -m pip check
source /opt/ros/jazzy/setup.bash
.venv_camera/bin/python - <<'PY'
import sys
import cv2, numpy, yaml, rclpy, pyorbbecsdk
from sensor_msgs.msg import Image, CameraInfo
from pyorbbecsdk import AlignFilter, OBStreamType
print('Camera Python:', sys.executable)
print('SDK:', pyorbbecsdk.__version__, 'NumPy:', numpy.__version__, 'OpenCV:', cv2.__version__)
print('ROS:', rclpy.__file__)
PY
