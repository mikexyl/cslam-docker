#!/bin/bash
# Start this robot's rmw_zenoh router and connect it to the other robots' routers. For systems
# whose robots talk over rmw_zenoh_cpp (SB-SLAM). Run inside the robot's container as one of
# its launch commands, next to the system's own launch.
#
#   zenoh_router_mesh.sh <peer container>...
#
# Every robot runs one router (rmw_zenohd, listening on tcp/7447), and its ROS nodes connect
# only to that router. The routers connect to each other, so inter-robot data goes router to
# router, as unicast TCP between containers; capture_peer_tx.sh records it. Only topics that
# another robot subscribes to cross. A robot's own images and IMU stay inside its container.
#
# Peers are container names resolved through Docker's DNS on the MAES network. Names that
# don't resolve (robots skipped because the dataset has fewer records) and this container
# itself are left out. Routers keep retrying peers that aren't up yet.
#
# All robots must share one ROS_DOMAIN_ID (the system config sets 0), because rmw_zenoh puts
# the domain id into every key expression. MAES gives each container ROS_DOMAIN_ID=<robot id>.
set -u
self_ip=$(hostname -i | awk '{print $1}')
endpoints=""
for peer in "$@"; do
    ip=$(getent hosts "$peer" | awk '{print $1; exit}')
    if [ -z "$ip" ] || [ "$ip" = "$self_ip" ]; then
        continue
    fi
    endpoints="${endpoints:+$endpoints,}\"tcp/$ip:7447\""
done
echo "zenoh_router_mesh: robot ${ROBOT_ID:-?} ($self_ip) connects to [$endpoints]"
# Only this process (the router) gets the override. Sessions read ZENOH_CONFIG_OVERRIDE too,
# and they must keep connecting to the local router only.
export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[$endpoints]"
exec ros2 run rmw_zenoh_cpp rmw_zenohd
