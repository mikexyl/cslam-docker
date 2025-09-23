#!/bin/bash

# setup ros environment
source "/opt/ros/$ROS_DISTRO/setup.bash"

/opt/nvidia/nvidia_entrypoint.sh "$@"
