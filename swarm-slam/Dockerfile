FROM cuda-ros-base:humble

RUN apt update && apt install -y --no-install-recommends \
    sudo git python3-vcstool wget software-properties-common libeigen3-dev libmetis-dev libboost-all-dev libtbb-dev clang g++-12 \
    && rm -rf /var/lib/apt/lists/*

# build gtsam from source (version 4.1.1 as recommended in docs)
RUN cd /tmp && \
    git clone --recurse-submodules https://github.com/borglab/gtsam.git && \
    cd gtsam && git checkout 4.1.1 && \
    mkdir build && cd build && \
    cmake -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_USE_SYSTEM_METIS=ON -DCMAKE_BUILD_TYPE=Release \
    -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DCMAKE_CXX_COMPILER=g++-12 -DCMAKE_C_COMPILER=gcc-12 .. && \
    make -j8 install && \
    cd /tmp && rm -rf gtsam

RUN apt update && apt install -y --no-install-recommends \
    python3-pip python3-dev python3-setuptools \
    && rm -rf /var/lib/apt/lists/*

RUN apt update && apt install python3-rosdep python3-colcon-common-extensions \
    python3-vcstool build-essential -y && \
    rm -rf /var/lib/apt/lists/*

RUN apt update && apt install -y --no-install-recommends \
    ros-${ROS_DISTRO}-rtabmap-ros ros-${ROS_DISTRO}-perception-pcl ros-${ROS_DISTRO}-image-proc && \
    rm -rf /var/lib/apt/lists/*

# Install dependencies
RUN apt update && apt install -y \
    curl \
    git \
    build-essential \
    clang \
    && rm -rf /var/lib/apt/lists/*

# Install Rust and Cargo for Zenoh DDS Bridge
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y
ENV PATH="/root/.cargo/bin:${PATH}"

# Clone and build zenoh-plugin-dds (recommended for real robot deployment).
# Pinned to the commit the current image was built with (v1.7.2-22, 2026-02-06), so a
# rebuild doesn't silently pick up a newer zenoh; the repo's rust-toolchain.toml and
# `cargo install --locked` pin the compiler and dependencies.
ARG ZENOH_DDS_COMMIT=77273799d2df0d9246e6af47dc741209f785941c
RUN git clone https://github.com/eclipse-zenoh/zenoh-plugin-dds.git && \
    git -C zenoh-plugin-dds checkout ${ZENOH_DDS_COMMIT}

RUN cd zenoh-plugin-dds && \
    cargo install --locked --path zenoh-bridge-dds

# Clone Swarm-SLAM packages, pinned to the commits the current image was built with
# (2026-02-11), so a rebuild benchmarks the same Swarm-SLAM.
ARG CSLAM_COMMIT=fccf88765167431d293a1245c19411fd874f937d
ARG CSLAM_EXPERIMENTS_COMMIT=0b5fc6c9354f75ed99971aa6c6e04b6a91141689
ARG CSLAM_INTERFACES_COMMIT=0e6bb91411796db593c8ce680f382a1f242ab7d9
RUN mkdir -p /ros2_ws/src && \
    cd /ros2_ws && \
    wget https://raw.githubusercontent.com/MISTLab/Swarm-SLAM/main/cslam.repos && \
    vcs import src < cslam.repos && \
    git -C src/cslam checkout ${CSLAM_COMMIT} && \
    git -C src/cslam_experiments checkout ${CSLAM_EXPERIMENTS_COMMIT} && \
    git -C src/cslam_interfaces checkout ${CSLAM_INTERFACES_COMMIT}

# Install python packages from local requirements.txt with pinned versions
COPY swarm-slam/requirements.txt /tmp/requirements.txt
RUN pip3 install --upgrade pip && \
    pip3 install --ignore-installed blinker && \
    pip3 install -r /tmp/requirements.txt

# apply patch to cslam
# RUN cd /ros2_ws/src/cslam
    # git apply /ros_log_str.patch && \
    # git apply /rclpy_param_types.patch

WORKDIR /ros2_ws/

# use bash
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/$ROS_DISTRO/setup.bash && \
    colcon build

# install runtime dependencies
RUN apt update && apt install -y --no-install-recommends \
    ros-$ROS_DISTRO-compressed-image-transport ros-$ROS_DISTRO-compressed-depth-image-transport && \ 
    rm -rf /var/lib/apt/lists/*

# download pretrained models
RUN mkdir -p /root/.cache/torch/hub/checkpoints/ && \
    wget https://download.pytorch.org/models/resnet18-f37072fd.pth -q -O /root/.cache/torch/hub/checkpoints/resnet18-f37072fd.pth && \
    wget https://download.pytorch.org/models/resnet50-19c8e357.pth -q -O /root/.cache/torch/hub/checkpoints/resnet50-19c8e357.pth && \
    wget https://download.pytorch.org/models/resnet101-5d3b4d8f.pth -q -O /root/.cache/torch/hub/checkpoints/resnet101-5d3b4d8f.pth && \
    wget https://download.pytorch.org/models/resnet152-b121ed2d.pth -q -O /root/.cache/torch/hub/checkpoints/resnet152-b121ed2d.pth

ARG CSLAM_VISUALIZATION_COMMIT=7f43b3235c68a0ea5aefc0747efecf22aae5f656
RUN git clone https://github.com/lajoiepy/cslam_visualization.git src/cslam_visualization \
    && git -C src/cslam_visualization checkout ${CSLAM_VISUALIZATION_COMMIT} \
    && source /opt/ros/$ROS_DISTRO/setup.bash \
    && colcon build --packages-select cslam_visualization

COPY swarm-slam/launch /ros2_ws/src/cslam_experiments/launch

COPY swarm-slam/config/graco_ground_stereo.yaml /ros2_ws/src/cslam_experiments/config/
COPY swarm-slam/config/graco_aerial_stereo.yaml /ros2_ws/src/cslam_experiments/config/
COPY swarm-slam/config/campus_realsense_high_recall.yaml /ros2_ws/src/cslam_experiments/config/
COPY swarm-slam/config/campus_realsense_balanced.yaml /ros2_ws/src/cslam_experiments/config/

COPY swarm-slam/resnet18_64.pth /ros2_ws/src/cslam/models/

# COPY swarm-slam/cslam_vis_ros_parameter.patch /cslam_vis_ros_parameter.patch
# COPY swarm-slam/rclpy_param_types.patch /rclpy_param_types.patch

# RUN cd /ros2_ws/src/cslam_visualization && \
#     git apply /cslam_vis_ros_parameter.patch && \
#     cd /ros2_ws/src/cslam && \
#     git apply /rclpy_param_types.patch

# Enable logging in all yaml config files
# If enable_pose_timestamps_recording doesn't exist, add it after log_folder line
RUN find /ros2_ws/src/cslam_experiments/config -name "*.yaml" | while read f; do \
    sed -i \
        -e 's/enable_logs: false/enable_logs: true/' \
        -e 's|log_folder: "results"|log_folder: "/results/"|' \
        -e 's/enable_pose_timestamps_recording: false/enable_pose_timestamps_recording: true/' "$f"; \
    if ! grep -q "enable_pose_timestamps_recording" "$f"; then \
        indent=$(grep "log_folder:" "$f" | sed 's/\(^[[:space:]]*\).*/\1/'); \
        sed -i "/log_folder:/a\\${indent}enable_pose_timestamps_recording: true" "$f"; \
    fi; \
done

RUN apt update && apt install -y --no-install-recommends \
    ros-$ROS_DISTRO-rviz2 ros-$ROS_DISTRO-rqt xterm \
    ros-$ROS_DISTRO-rqt-common-plugins && \
    rm -rf /var/lib/apt/lists/*

# build again to install launch files
RUN source /opt/ros/$ROS_DISTRO/setup.bash && \
    colcon build

COPY ./ros_entrypoint.sh /
ENTRYPOINT [ "/ros_entrypoint.sh" ]
CMD [ "/usr/bin/bash" ]
