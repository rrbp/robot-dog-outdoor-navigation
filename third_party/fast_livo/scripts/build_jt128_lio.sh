#!/usr/bin/env bash
# Run from this upstream repository inside outdoor_navigation/third_party.
set -e
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")/../../.."
export CMAKE_BUILD_PARALLEL_LEVEL=4
colcon build --base-paths third_party/fast_livo third_party/rpg_vikit/vikit_common third_party/rpg_vikit/vikit_ros --packages-select vikit_common vikit_ros fast_livo --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF > logs/lio_build.log 2>&1
