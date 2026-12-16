# The MBot stack: the University of Michigan MBot's own navigation (mbot-project/mbot_ros2_ws: slam_toolbox mapping,
# nav2 with the MBot team's parameters, their frontier explorers), one container per robot in its namespace mbot_NNN,
# as ARC NEXUS's MBots publish and read their topics. ROS 2 Jazzy, as the real MBot runs.
#
#   docker build -t mbot-stack .
#
# The MBot team's packages (mbot_description, mbot_navigation) are fetched at the pinned commit below, not copied
# into this repository.
FROM ros:jazzy-ros-base

# Only the nav2 pieces the MBot's navigation runs (the navigation2 metapackage adds rviz and Qt: 4.45 GB)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-nav2-common ros-jazzy-nav2-msgs ros-jazzy-nav2-costmap-2d ros-jazzy-nav2-controller \
      ros-jazzy-nav2-planner ros-jazzy-nav2-behaviors ros-jazzy-nav2-bt-navigator ros-jazzy-nav2-behavior-tree \
      ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-theta-star-planner ros-jazzy-nav2-graceful-controller \
      ros-jazzy-slam-toolbox ros-jazzy-robot-state-publisher ros-jazzy-xacro python3-scipy \
    && rm -rf /var/lib/apt/lists/*

ARG MBOT_ROS2_WS_COMMIT=44a95a76b9109a37876288f1c68a875d5b157947
ADD https://github.com/mbot-project/mbot_ros2_ws/archive/${MBOT_ROS2_WS_COMMIT}.tar.gz /tmp/mbot_ros2_ws.tar.gz
WORKDIR /opt/mbot_ws
COPY patch_explorer.py /tmp/patch_explorer.py
RUN mkdir -p src && tar -xzf /tmp/mbot_ros2_ws.tar.gz -C /tmp \
    && cp -r /tmp/mbot_ros2_ws-${MBOT_ROS2_WS_COMMIT}/mbot_description /tmp/mbot_ros2_ws-${MBOT_ROS2_WS_COMMIT}/mbot_navigation src/ \
    && rm -rf /tmp/mbot_ros2_ws* \
    && python3 /tmp/patch_explorer.py src/mbot_navigation/scripts \
    && . /opt/ros/jazzy/setup.sh && colcon build --packages-select mbot_description mbot_navigation \
    && rm -rf build log

COPY mbot_stack.launch.py building_explorer.py fastdds.xml /opt/mbot_stack/
COPY entrypoint.sh /entrypoint.sh
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# UDP only: Fast DDS prefers shared memory between processes on one host, which does not reach across containers (nor
# the simulator's own Fast DDS through a shared /dev/shm): robots' stacks, the simulator and the fleet tools talk UDP.
ENV FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/opt/mbot_stack/fastdds.xml
ENTRYPOINT ["/entrypoint.sh"]
