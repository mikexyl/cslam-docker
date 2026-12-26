# SB-SLAM base image for MAES.
#
# sb-slam-ros2 is built from the SB-SLAM workspace's own Dockerfile
# (src/sb_slam_ros2/docker/Dockerfile; see build-sb-slam in ../Makefile).
# This layer only pins NumPy. The image has apt's NumPy 1.21, so
# Dockerfile.agent's `pip3 install pandas matplotlib scipy ...` would pull
# NumPy 2.x, and ROS 2 Humble's Python message modules (compiled against
# NumPy 1.x) would then fail to import. 1.24 satisfies pandas and matplotlib,
# and apt's SciPy 1.8 (which wants < 1.25), so pip keeps it.
ARG SB_SLAM_IMAGE=sb-slam-ros2
FROM ${SB_SLAM_IMAGE}

RUN pip3 install --no-cache-dir "numpy>=1.23,<1.25"
