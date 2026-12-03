FROM ghcr.io/osrf/vrx-builder@sha256:6f8913e17bb922f4213e7f4852bc277977ed2db4a2e22df9ffb01a12cf55c09f
SHELL ["/bin/bash", "-c"]
WORKDIR /opt/ibo
COPY ros2/asv_interfaces src/asv_interfaces
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install --packages-select asv_interfaces
COPY baseline.py ros2/controller.py ros2/relay.py ./
ENV ROS_LOG_DIR=/tmp/ros/log
ENV RCUTILS_LOGGING_USE_STDOUT=0
ENTRYPOINT ["/bin/bash","-c","source /opt/ibo/install/setup.bash && exec python3 -u /opt/ibo/relay.py python3 /opt/ibo/controller.py"]
