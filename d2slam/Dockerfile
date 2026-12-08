# syntax=docker/dockerfile:1.7
# D2SLAM image for MAES (tag: d2slam_mod).
#
# Base: HKUST's prebuilt dependency image (hkustswarm/d2slam:x86, pulled by
# `make build-d2slam`), or the same tag compiled from the submodule with
# `make build-d2slam-base`. The prebuilt image ships the dependencies and
# swarm_msgs / sync_bag_player / vision_opencv only -- no D2SLAM source -- so
# D2SLAM itself is copied in from the d2slam/D2SLAM submodule and built here.
#
# The submodule is pinned to 33165ff (2024-06-18): it matches the base image's
# dependencies (incl. swarm_msgs b0a5122) and still runs SuperPoint/NetVLAD
# through ONNX Runtime. From d598d14 (2024-07) on, D2SLAM builds SuperPoint as
# a TensorRT engine, and the base image's TensorRT 8.4 cannot target newer GPUs
# such as Blackwell (RTX 50xx); later commits also need a newer swarm_msgs.
ARG D2SLAM_BASE=hkustswarm/d2slam:x86
FROM ${D2SLAM_BASE}

SHELL ["/bin/bash", "-c"]
# Dockerfile.agent and the MAES entrypoint rely on ROS_DISTRO; the base image doesn't set it.
ENV ROS_DISTRO=noetic

# spdlog is required by D2SLAM but missing from the prebuilt base image.
RUN if [ ! -d /usr/local/include/spdlog ]; then \
      cd /tmp && \
      wget -q https://github.com/gabime/spdlog/archive/refs/tags/v1.12.0.tar.gz && \
      tar -xzf v1.12.0.tar.gz && \
      cmake -S spdlog-1.12.0 -B spdlog-1.12.0/build -DSPDLOG_BUILD_EXAMPLE=OFF && \
      make -C spdlog-1.12.0/build -j"$(nproc)" install && \
      rm -rf /tmp/spdlog-1.12.0 /tmp/v1.12.0.tar.gz; \
    fi

# The base image's OpenCV 4.6 CUDA modules hold SASS for sm_35..sm_86 and no PTX,
# so on newer GPUs (e.g. Blackwell RTX 50xx, sm_120) every cv::cuda kernel fails
# with "invalid device symbol". D2SLAM always runs cv::cuda LK optical flow for
# stereo left/right matching (lr_match_use_lk is hard-coded on), so rebuild
# OpenCV from the base image's own build tree, unchanged except for the CUDA
# targets: PTX lets the driver JIT the kernels for any newer GPU. Add your GPUs'
# compute capabilities to OPENCV_CUDA_ARCH_BIN to skip the JIT (and to support
# GPUs older than sm_86).
ARG OPENCV_CUDA_ARCH_BIN=8.6
ARG OPENCV_CUDA_ARCH_PTX=8.6
RUN cd /workspace/opencv-4.6.0/build && \
    cmake -DCUDA_ARCH_BIN="${OPENCV_CUDA_ARCH_BIN}" -DCUDA_ARCH_PTX="${OPENCV_CUDA_ARCH_PTX}" . >/dev/null && \
    make -j"$(nproc)" >/dev/null && make install >/dev/null && ldconfig && \
    cd / && rm -rf /workspace/opencv-4.6.0/build
# The base image disables the CUDA JIT cache. Re-enable it, and load kernels
# lazily (CUDA >= 11.7) so only kernels that are actually used get JIT-compiled.
ENV CUDA_CACHE_DISABLE=0 \
    CUDA_CACHE_MAXSIZE=4294967296 \
    CUDA_MODULE_LOADING=LAZY

COPY d2slam/D2SLAM /root/swarm_ws/src/D2SLAM

# At 33165ff the ONNX models are not tracked in git; take them from upstream
# 4c33871, where they were added (pinned by checksum).
ARG D2SLAM_MODELS_URL=https://raw.githubusercontent.com/HKUST-Aerial-Robotics/D2SLAM/4c33871083e4ae97b97973eb5bd88dc6735359d7/models
ADD --checksum=sha256:ed33a644be5d4df3eaf09f3718e7e13604db13b6fadc341759bd26a926358003 \
    ${D2SLAM_MODELS_URL}/superpoint_series/superpoint_v1_dyn_size.onnx /root/swarm_ws/src/D2SLAM/models/
ADD --checksum=sha256:f0487199f784d1cc854dff88512fea15c9a13e1a4343fee1a41f149b92dd87bd \
    ${D2SLAM_MODELS_URL}/netvlad_series/mobilenetvlad_dyn_size.onnx /root/swarm_ws/src/D2SLAM/models/

# Multi-robot crash fix. Several LCM messages are built as uninitialised locals
# and then filled field by field, leaving other fields as stack garbage. Most
# importantly, swarm_msgs' generate_null_img_desc() (the placeholder for a
# stereo view that was not received from a remote robot) leaves
# header.image_desc_size_int8 unset, and VisualImageDesc's constructor then
# reads that many bytes from an empty vector: d2vins segfaults in
# LoopNet::scanRecvPackets() seconds after the robots start exchanging
# keyframes. toLCM() also leaves header.is_lazy_frame unset, which the
# receiver uses to size the frame's image array. Value-initialise them ({}).
# Unfixed upstream (swarm_msgs D2SLAM branch and eb060be have the same code).
RUN files="/root/swarm_ws/src/swarm_msgs/swarm_msgs/include/swarm_msgs/swarm_lcm_converter.hpp \
      /root/swarm_ws/src/D2SLAM/d2common/include/d2common/d2frontend_types.h \
      /root/swarm_ws/src/D2SLAM/d2frontend/src/loop_net.cpp" && \
    sed -E -i 's/^(\s*)(ImageDescriptor_t|ImageArrayDescriptor_t) (\w+);/\1\2 \3{};/' $files && \
    n=$(grep -hcE '^\s*(ImageDescriptor_t|ImageArrayDescriptor_t) \w+\{\};' $files | awk '{s+=$1} END {print s}') && \
    if [ "$n" != 5 ]; then echo "expected 5 value-initialised LCM locals, found $n" >&2; exit 1; fi

# d2pgo memory leak fix. D2PGO::solve_single() (pgo_mode 0) allocates a new
# CeresSolver, holding a ceres::Problem with every robot's whole pose graph, on
# each solve (1 Hz wall-clock timer) and never frees the previous one.
# SolverWrapper has no destructor; only reset() frees the problem (which owns the
# cost functions) and the ResidualInfo objects. With 6 robots at full frame rate
# this grew each d2pgo_node by GBs and ran a 62 GB host out of memory. Free the
# previous solver before creating the next, and in the rotation-init branch.
RUN f=/root/swarm_ws/src/D2SLAM/d2pgo/src/d2pgo.cpp && \
    [ "$(grep -c '^  solver = new CeresSolver(&state, config.ceres_options);$' $f)" = 1 ] && \
    [ "$(grep -c '^    delete solver;$' $f)" = 1 ] && \
    sed -i 's/^    delete solver;$/    solver->reset();\n&/' $f && \
    sed -i 's/^  solver = new CeresSolver(&state, config.ceres_options);$/  if (solver != nullptr) {\n    solver->reset();\n    delete solver;\n  }\n&/' $f && \
    [ "$(grep -c 'solver->reset();' $f)" = 3 ] || { echo "d2pgo leak patch did not apply" >&2; exit 1; }

# Crash fix for configs with LK optical flow off (e.g. D2SLAM's own GRACO_single_gnd.yaml).
# At 33165ff the left-right stereo match always uses LK (D2FeatureTrackerConfig::lr_match_use_lk
# defaults to true and is not read from the config), but the per-keyframe LK state it needs is
# only built when LK tracking is on, so the first stereo frame throws std::out_of_range (map::at)
# in D2FeatureTracker::trackLK. Use LK for the stereo match only when LK tracking is on;
# otherwise the match falls back to SuperPoint descriptors. Configs with LK on are unchanged.
RUN f=/root/swarm_ws/src/D2SLAM/d2frontend/src/d2frontend_params.cpp && \
    l='  ftconfig->enable_lk_optical_flow = (int)fsSettings["enable_lk_optical_flow"];' && \
    [ "$(grep -cxF "$l" $f)" = 1 ] && \
    sed -i 's/^  ftconfig->enable_lk_optical_flow = (int)fsSettings\["enable_lk_optical_flow"\];$/&\n  ftconfig->lr_match_use_lk = ftconfig->lr_match_use_lk \&\& ftconfig->enable_lk_optical_flow;/' $f && \
    [ "$(grep -c 'ftconfig->lr_match_use_lk = ftconfig->lr_match_use_lk && ftconfig->enable_lk_optical_flow;' $f)" = 1 ] || \
    { echo "LK stereo-match patch did not apply" >&2; exit 1; }

WORKDIR /root/swarm_ws
RUN source /opt/ros/noetic/setup.bash && \
    catkin config -DCMAKE_BUILD_TYPE=Release \
      --cmake-args -DONNXRUNTIME_LIB_DIR=/usr/local/lib \
      -DONNXRUNTIME_INC_DIR=/usr/local/include -DUSE_CUDA=On && \
    catkin build -j12 --no-status --summarize

# MAES launch files and RealSense D455 configs. roslaunch reads them from the
# source tree, so they are copied after the build and editing them needs no rebuild.
COPY d2slam/d2vins/launch /root/swarm_ws/src/D2SLAM/d2vins/launch
COPY d2slam/config/ /root/swarm_ws/src/D2SLAM/config

# D2SLAM's own GRACO configs turn on NetVLAD PCA, but its PCA matrix (models/netvlad_pca.csv)
# has never been published in the D2SLAM repo (only d2frontend/pca.ipynb, which builds it
# from training images), so d2vins aborts at startup on an empty matrix. Run without it, as
# the campus config does: loop detection then uses the raw 4096-d NetVLAD descriptor.
# Fails the build if the line is not there exactly once.
RUN for f in /root/swarm_ws/src/D2SLAM/config/GRACO/GRACO_single.yaml \
             /root/swarm_ws/src/D2SLAM/config/GRACO/GRACO_single_gnd.yaml \
             /root/swarm_ws/src/D2SLAM/config/GRACO/GRACO_multi.yaml; do \
      [ "$(grep -c '^enable_pca_netvlad: 1$' $f)" = 1 ] && \
      sed -i 's/^enable_pca_netvlad: 1$/enable_pca_netvlad: 0/' $f || \
      { echo "netvlad PCA patch did not apply to $f" >&2; exit 1; }; \
    done

# The ROS apt key baked into the base image expired (EXPKEYSIG F42ED6FBAB17C654),
# which makes apt skip ROS packages in Dockerfile.agent. Re-import the current key.
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - && \
    apt-get update -o Dir::Etc::sourcelist=sources.list.d/ros-latest.list \
      -o Dir::Etc::sourceparts=- -o APT::Get::List-Cleanup=0
