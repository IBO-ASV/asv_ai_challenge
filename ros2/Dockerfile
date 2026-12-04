FROM ghcr.io/osrf/vrx-builder@sha256:6f8913e17bb922f4213e7f4852bc277977ed2db4a2e22df9ffb01a12cf55c09f
SHELL ["/bin/bash", "-c"]
WORKDIR /opt/ibo
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-fastcdr ros-jazzy-fastrtps ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-rmw-fastrtps-shared-cpp ros-jazzy-rosidl-typesupport-fastrtps-c \
    ros-jazzy-rosidl-typesupport-fastrtps-cpp \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    && rm -rf /var/lib/apt/lists/*
COPY ros2/asv_interfaces src/asv_interfaces
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install --packages-select asv_interfaces
COPY baseline.py ros2/controller.py ros2/velocity_controller.py ros2/njord_adapter.py ros2/relay.py ros2/nav2_controller.py ros2/nav2_geometry.py ros2/nav2_minimal.launch.py ros2/nav2_simple.xml ros2/nav2_overrides*.yaml ./
ARG ASV_ROS_POLICY=/opt/ibo/controller.py
ARG ASV_NAV2_OVERRIDES=/opt/ibo/nav2_overrides.yaml
ENV ROS_LOG_DIR=/tmp/ros/log
ENV RCUTILS_LOGGING_USE_STDOUT=0
ENV ASV_ROS_POLICY=${ASV_ROS_POLICY}
ENV ASV_NAV2_OVERRIDES=${ASV_NAV2_OVERRIDES}
ENTRYPOINT ["/bin/bash","-c","source /opt/ibo/install/setup.bash && exec python3 -u /opt/ibo/relay.py python3 \"$ASV_ROS_POLICY\""]
