#!/bin/bash
set -e

# ROS 2
source /opt/ros/jazzy/setup.bash

# Workspace overlay
source /home/armbot/armbot_mani_ws/install/setup.bash

# Python virtual environment
source /home/armbot/armbot_mani_ws/venv/bin/activate

# ROS configuration
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Run the command supplied by Docker (tail -f /dev/null from run.sh)
exec "$@"
