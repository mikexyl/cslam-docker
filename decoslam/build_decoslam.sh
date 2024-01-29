#!/bin/bash
source /opt/ros/${ROS_DISTRO}/setup.bash
mkdir -p /decoslam_ws/src/decoSLAM/build
cd /decoslam_ws/src/decoSLAM/build
cmake ..
make -j$(nproc)
