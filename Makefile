.PHONY: build-swarm-slam build-kimera-multi kimera-multi-vocab build-decoslam build-d2slam pull-d2slam-base build-d2slam-base

build-swarm-slam:
	@docker buildx build -t swarm-slam -f swarm-slam/Dockerfile .

# Put swarm-slam/launch into the existing images without rebuilding them (Dockerfile.launch).
SWARM_IMAGES ?= swarm-slam agent-swarm-slam
.PHONY: update-swarm-slam-launch
update-swarm-slam-launch:
	@for i in $(SWARM_IMAGES); do \
		docker build -t $$i -f swarm-slam/Dockerfile.launch --build-arg BASE_IMAGE=$$i . || exit 1; \
	done

# D2SLAM base image. By default use HKUST's prebuilt image (pulled only if missing);
# `make build-d2slam-base` compiles the same tag from the D2SLAM submodule instead.
D2SLAM_BASE ?= hkustswarm/d2slam:x86

pull-d2slam-base:
	@docker image inspect $(D2SLAM_BASE) >/dev/null 2>&1 || docker pull $(D2SLAM_BASE)

build-d2slam-base:
	@cd d2slam/D2SLAM/docker && make amd64

build-d2slam: pull-d2slam-base
	@docker build -t d2slam_mod -f d2slam/Dockerfile --build-arg D2SLAM_BASE=$(D2SLAM_BASE) .

# Kimera-Multi's ORB vocabulary. Upstream's Google Drive link is dead (404), so vocab.zip is copied
# out of an image that already has it (kimera-multi-deploy, or kimera-multi once built) and then
# checked against the original file's hash. It is gitignored (32 MB).
KIMERA_VOCAB := kimera-multi/copy/vocab.zip
KIMERA_VOCAB_SHA256 := 689a4740a93efbe09311b112fb2f547005733e548060a4545ff7a52ea3409fa7
VOCAB_IMAGE ?= kimera-multi-deploy

kimera-multi-vocab:
	@if [ ! -f $(KIMERA_VOCAB) ]; then \
		cid=$$(docker create $(VOCAB_IMAGE)) || exit 1; \
		docker cp $$cid:/root/catkin_ws/src/kimera_multi_lcd/vocab.zip $(KIMERA_VOCAB); rc=$$?; \
		docker rm $$cid >/dev/null; exit $$rc; \
	fi
	@echo "$(KIMERA_VOCAB_SHA256)  $(KIMERA_VOCAB)" | sha256sum -c --quiet

build-kimera-multi: kimera-multi-vocab
	@docker build -t kimera-multi -f kimera-multi/Dockerfile kimera-multi

# SB-SLAM. sb-slam-ros2 is built from the SB-SLAM workspace's own Dockerfile, from the sources in
# SB_SLAM_WS/src, for this machine's GPU (compute capability from nvidia-smi, e.g. 12.0 for an
# RTX 5080; 8.9 if nvidia-smi is missing). sb-slam adds the MAES fixes in sb-slam/Dockerfile.
# vilib goes through FindCUDA, which in the image's CMake 3.22 only parses single-digit majors, so
# GPUs from 10.0 on give it compute_90 PTX, which the driver compiles for them when it loads.
.PHONY: build-sb-slam-base build-sb-slam
SB_SLAM_WS ?= $(HOME)/workspaces/maes_ws/sb_slam_ros2_ws
SB_SLAM_GPU_CC ?= $(or $(shell nvidia-smi --query-gpu=compute_cap --format=csv,noheader 2>/dev/null | head -n1),8.9)
SB_SLAM_VILIB_CC ?= $(if $(filter 1%,$(word 1,$(subst ., ,$(SB_SLAM_GPU_CC)))),9.0+PTX,$(SB_SLAM_GPU_CC))
SB_SLAM_BUILD_ARGS ?=

build-sb-slam-base:
	@docker build -t sb-slam-ros2 -f $(SB_SLAM_WS)/src/sb_slam_ros2/docker/Dockerfile \
		--build-arg CUDA_ARCHITECTURES=$(subst .,,$(SB_SLAM_GPU_CC)) \
		--build-arg VILIB_CUDA_ARCHITECTURES=$(SB_SLAM_VILIB_CC) \
		$(SB_SLAM_BUILD_ARGS) --progress=plain \
		$(SB_SLAM_WS)

build-sb-slam: build-sb-slam-base
	@docker build -t sb-slam -f sb-slam/Dockerfile sb-slam

build-decoslam:
	@docker build -t decoslam -f decoslam/Dockerfile .

build-isaac-vslam:
	@docker build --no-cache -t isaac-vslam -f isaac-vslam/Dockerfile .

build-ros-ros2-bridge:
	@docker build -t ros-ros2-bridge -f tools/Dockerfile.ros-ros2-bridge .

run-swarm-slam:
	@docker run -it --rm \
		--name swarm-slam \
		--cap-add=NET_ADMIN \
		-u root \
		--mount type=bind,source=/datasets,target=/datasets \
		--mount type=bind,source=/data2,target=/data2 \
		--gpus all \
		-e DISPLAY=:0 \
		-e QT_X11_NO_MITSHM=1 \
		-e QT_QPA_PLATFORM="xcb" \
		-v /tmp/.X11-unix:/tmp/.X11-unix \
		-e QT_QPA_PLATFORM="xcb" \
		-e NVIDIA_VISIBLE_DEVICES=all \
		-e NVIDIA_DRIVER_CAPABILITIES=all \
		-e LIBGL_ALWAYS_SOFTWARE=1 \
		-e __GLX_VENDOR_LIBRARY_NAME=mesa \
		swarm-slam bash
	
run-kimera-multi:
	@docker run -it --rm \
		--name kimera-multi \
		--cap-add=NET_ADMIN \
		-u root \
		--mount type=bind,source=/datasets,target=/datasets \
		kimera-multi bash
	
run-d2slam:
	@docker run -it --rm \
		--name d2slam \
		--cap-add=NET_ADMIN \
		-u root \
		d2slam_mod bash

run-decoslam:
	@docker run -it --rm \
		--name decoslam \
		--cap-add=NET_ADMIN \
		-u root \
		--gpus all \
		--mount type=bind,source=/home/mikexyl/workspaces/datasets,target=/datasets \
		decoslam bash
	
run-isaac-vslam:
	@docker run -it --rm \
		--name isaac-vslam \
		--cap-add=NET_ADMIN \
		--privileged \
		-u root \
		--gpus all \
		--mount type=bind,source=/home/mikexyl/workspaces/datasets,target=/datasets \
		-v /dev:/dev \
		--device-cgroup-rule "c 81:* rmw" \
		--device-cgroup-rule "c 189:* rmw" \
		-e DISPLAY=${DISPLAY} \
		-e QT_X11_NO_MITSHM=1 \
		-e QT_QPA_PLATFORM="xcb" \
		-v /tmp/.X11-unix:/tmp/.X11-unix \
		isaac-vslam bash
	
run-ros-ros2-bridge:
	@docker run -it --rm \
		--name ros-ros2-bridge \
		-u root \
		--gpus all \
		--mount type=bind,source=/home/mikexyl/workspaces/datasets,target=/datasets \
		--env ROS_DOMAIN_ID=99 \
		ros-ros2-bridge bash

IMAGE=swarm-slam
test-realsense:
	docker run -it --rm \
    -v /dev:/dev \
    --device-cgroup-rule "c 81:* rmw" \
    --device-cgroup-rule "c 189:* rmw" \
	$(IMAGE) rs-enumerate-devices --compact
