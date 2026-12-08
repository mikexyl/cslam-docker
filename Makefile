.PHONY: build-swarm-slam build-kimera-multi build-decoslam build-d2slam pull-d2slam-base build-d2slam-base

build-swarm-slam:
	@docker buildx build -t swarm-slam -f swarm-slam/Dockerfile .

# D2SLAM base image. By default use HKUST's prebuilt image (pulled only if missing);
# `make build-d2slam-base` compiles the same tag from the D2SLAM submodule instead.
D2SLAM_BASE ?= hkustswarm/d2slam:x86

pull-d2slam-base:
	@docker image inspect $(D2SLAM_BASE) >/dev/null 2>&1 || docker pull $(D2SLAM_BASE)

build-d2slam-base:
	@cd d2slam/D2SLAM/docker && make amd64

build-d2slam: pull-d2slam-base
	@docker build -t d2slam_mod -f d2slam/Dockerfile --build-arg D2SLAM_BASE=$(D2SLAM_BASE) .

build-kimera-multi:
	@echo $(shell cat /home/mikexyl/.ssh/id_ed25519.base64)
	@docker build -t kimera-multi -f kimera-multi/Dockerfile \
		--build-arg SSH_PRIVATE_KEY_BASE64="$(shell cat /home/mikexyl/.ssh/id_ed25519.base64)" \
		.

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
