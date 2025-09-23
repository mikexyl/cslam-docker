FROM isaac_ros_dev-x86_64

RUN rm /etc/apt/sources.list.d/kitware.list
RUN apt-get update && apt-get install -y ros-humble-isaac-ros-visual-slam ros-humble-realsense2-camera \
  && rm -rf /var/lib/apt/lists/*


COPY ./isaac-vslam/entrypoint.sh /entrypoint.sh

RUN chmod +x /entrypoint.sh

ENTRYPOINT [ "/entrypoint.sh" ]
CMD [ "bash" ]
