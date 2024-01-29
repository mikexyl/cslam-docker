FROM d2slam:pc

COPY d2slam/d2vins/launch /root/swarm_ws/src/D2SLAM/d2vins/launch
COPY d2slam/config/ /root/swarm_ws/src/D2SLAM/config

RUN cd /root/swarm_ws && \
    catkin build d2vins