#!/bin/bash
# MBOT_ID=101 (the sim's fleet id: namespace mbot_101), MBOT_EXPLORE=true|false, MBOT_LASER_RANGE=<m> (empty: 3 m, theirs), MBOT_MAP_RESOLUTION=<m> (empty: 0.01, theirs),
#   MBOT_EXPLORER=bruteforce|wavefront
set -e
source /opt/ros/jazzy/setup.bash
source /opt/mbot_ws/install/setup.bash
exec ros2 launch /opt/mbot_stack/mbot_stack.launch.py namespace:=mbot_${MBOT_ID:-101} explore:=${MBOT_EXPLORE:-true} laser_range:=${MBOT_LASER_RANGE:-} map_resolution:=${MBOT_MAP_RESOLUTION:-} explorer:=${MBOT_EXPLORER:-bruteforce} "$@"
